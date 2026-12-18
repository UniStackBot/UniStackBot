#include "rt_tune/rt_tune.hpp"
#include "ulog/ulog.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <exception>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <controller_manager/controller_manager.hpp>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <rclcpp/rclcpp.hpp>
#include <sched.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>

namespace
{
namespace tuning = unistackbot_common::rt_tune;
constexpr std::int64_t kNanosecondsPerSecond = 1'000'000'000;
volatile sig_atomic_t g_stop_signal = 0;
volatile sig_atomic_t g_signal_write_fd = -1;

void handleSignal(int signal)
{
	const int saved_errno = errno;
	g_stop_signal = signal;
	const char byte = 1;
	(void)::write(g_signal_write_fd, &byte, sizeof(byte));
	errno = saved_errno;
}

class StopPipe
{
public:
	~StopPipe()
	{
		for (const int fd : descriptors_)
		{
			if (fd >= 0)
			{
				(void)::close(fd);
			}
		}
	}

	[[nodiscard]] bool open()
	{
		sigemptyset(&signals_);
		sigaddset(&signals_, SIGINT);
		sigaddset(&signals_, SIGTERM);
		// 后台线程继承屏蔽字。仅主线程在 ppoll 中暂时解除屏蔽，避免关闭管道时仍有处理器写入。
		if (pthread_sigmask(SIG_BLOCK, &signals_, &wait_mask_) != 0 || ::pipe2(descriptors_, O_NONBLOCK | O_CLOEXEC) != 0)
		{
			return false;
		}
		sigdelset(&wait_mask_, SIGINT);
		sigdelset(&wait_mask_, SIGTERM);
		g_signal_write_fd = descriptors_[1];
		struct sigaction action{};
		action.sa_handler = handleSignal;
		action.sa_mask = signals_;
		return sigaction(SIGINT, &action, nullptr) == 0 && sigaction(SIGTERM, &action, nullptr) == 0;
	}

	void notify() const
	{
		const char byte = 1;
		ssize_t result;
		do
		{
			result = ::write(descriptors_[1], &byte, sizeof(byte));
		} while (result < 0 && errno == EINTR);
	}

	[[nodiscard]] bool wait() const
	{
		pollfd descriptor{descriptors_[0], POLLIN, 0};
		int result;
		do
		{
			result = ppoll(&descriptor, 1, nullptr, &wait_mask_);
		} while (result < 0 && errno == EINTR && g_stop_signal == 0);
		return g_stop_signal != 0 || (result > 0 && (descriptor.revents & POLLIN));
	}

private:
	int descriptors_[2]{-1, -1};
	sigset_t signals_{};
	sigset_t wait_mask_{};
};

[[nodiscard]] bool readThreadSpec(const rclcpp::Node & node, tuning::ThreadSpec & spec, bool & lock_memory)
{
	const auto read = [&node](const std::string & name, auto fallback)
	{
		node.get_parameter_or("cm_thread." + name, fallback, fallback);
		return fallback;
	};
	const std::string policy = read("policy", std::string("fifo"));
	if (policy == "other")
	{
		spec.policy = tuning::SchedPolicy::kOther;
	}
	else if (policy == "fifo")
	{
		spec.policy = tuning::SchedPolicy::kFifo;
	}
	else if (policy == "rr")
	{
		spec.policy = tuning::SchedPolicy::kRr;
	}
	else
	{
		return false;
	}
	const bool regular = spec.policy == tuning::SchedPolicy::kOther;
	const std::int64_t priority = read("priority", node.has_parameter("cm_thread.policy") ? std::int64_t{0} : std::int64_t{50});
	const std::int64_t nice = read("nice", std::int64_t{0});
	const std::int64_t cpu = read("cpu", std::int64_t{-1});
	if ((regular && priority != 0) || (!regular && (priority < 1 || priority > 99 || nice != 0)) || nice < -20 || nice > 19 || cpu < -1 || cpu >= CPU_SETSIZE)
	{
		return false;
	}
	bool used[CPU_SETSIZE]{};
	if (cpu >= 0)
	{
		used[cpu] = true;
	}
	const auto read_cores = [&](const char * key, std::vector<int> & destination)
	{
		for (const std::int64_t core : read(key, std::vector<std::int64_t>{}))
		{
			if (core < 0 || core >= CPU_SETSIZE || used[core])
			{
				return false;
			}
			used[core] = true;
			destination.push_back(static_cast<int>(core));
		}
		return true;
	};
	spec.priority = static_cast<int>(priority);
	spec.nice_val = static_cast<int>(nice);
	spec.cpu = static_cast<int>(cpu);
	spec.name = "cm_rt";
	lock_memory = read("lock_memory", false);
	return read_cores("cpus", spec.cpus) && (cpu < 0 || spec.cpus.empty()) && read_cores("excluded_cpus", spec.excluded_cpus);
}

[[nodiscard]] std::int64_t monotonicNow()
{
	timespec now{};
	(void)::clock_gettime(CLOCK_MONOTONIC, &now);
	return now.tv_sec * kNanosecondsPerSecond + now.tv_nsec;
}

void runLoop(controller_manager::ControllerManager & manager, const tuning::ThreadSpec & spec, std::int64_t period_ns, const std::atomic<bool> & running)
{
	(void)tuning::apply(spec);
	std::int64_t previous_tick = monotonicNow() - period_ns;
	std::int64_t next_tick = previous_tick + period_ns;
	unsigned long long ticks = 0;
	unsigned long long overruns = 0;
	while (running.load(std::memory_order_acquire))
	{
		const std::int64_t tick = monotonicNow();
		const rclcpp::Time stamp = manager.now();
		const rclcpp::Duration elapsed = rclcpp::Duration::from_nanoseconds(ticks ? std::max<std::int64_t>(1, tick - previous_tick) : period_ns);
		previous_tick = tick;
		manager.read(stamp, elapsed);
		manager.update(stamp, elapsed);
		manager.write(stamp, elapsed);
		++ticks;
		next_tick += period_ns;
		const std::int64_t now = monotonicNow();
		if (now > next_tick + period_ns)
		{
			next_tick = now + period_ns;
			++overruns;
		}
		const timespec deadline{next_tick / kNanosecondsPerSecond, next_tick % kNanosecondsPerSecond};
		while (running.load(std::memory_order_acquire) && clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &deadline, nullptr) == EINTR)
		{
			// 保持原来的绝对截止时间。
		}
	}
	ULOG_INFO("unistackbot_control_node: rt loop exited (ticks=%llu overruns=%llu)", ticks, overruns);
}

[[nodiscard]] int runHost(const StopPipe & stop)
{
	auto executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
	auto manager = std::make_shared<controller_manager::ControllerManager>(executor, "controller_manager");
	executor->add_node(manager);
	const unsigned int rate = manager->get_update_rate();
	tuning::ThreadSpec spec;
	bool lock_memory = false;
	if (!rate || rate > kNanosecondsPerSecond || !readThreadSpec(*manager, spec, lock_memory))
	{
		ULOG_ERROR("unistackbot_control_node: invalid update_rate or cm_thread parameters");
		rclcpp::shutdown();
		return 1;
	}
	if (lock_memory)
	{
		const int error = tuning::lock_memory();
		if (error)
		{
			ULOG_WARN("unistackbot_control_node: mlockall failed (errno=%d)", error);
		}
	}

	std::atomic<bool> running{true};
	std::atomic<bool> failed{false};
	std::atomic<bool> executor_exited{false};
	const auto report_failure = [&](const char * source, const std::exception & error)
	{
		failed.store(true, std::memory_order_release);
		ULOG_ERROR("unistackbot_control_node: %s failed: %s", source, error.what());
		stop.notify();
	};
	std::thread control;
	std::thread callbacks;
	try
	{
		control = std::thread(
			[&]()
			{
				try
				{
					runLoop(*manager, spec, kNanosecondsPerSecond / rate, running);
				}
				catch (const std::exception & error)
				{
					report_failure("RT loop", error);
				}
			});
		callbacks = std::thread(
			[&]()
			{
				sched_param normal{};
				const int error = pthread_setschedparam(pthread_self(), SCHED_OTHER, &normal);
				if (error)
				{
					ULOG_ERROR("unistackbot_control_node: cannot set executor SCHED_OTHER (errno=%d)", error);
					failed.store(true, std::memory_order_release);
				}
				try
				{
					if (!error)
					{
						executor->spin();
					}
				}
				catch (const std::exception & error)
				{
					report_failure("executor", error);
				}
				executor_exited.store(true, std::memory_order_release);
				stop.notify();
			});
		// cancel() 不能先于 spin() 将 spinning 置位。首次启动与早停机必须遵守同一屏障。
		while (!executor->is_spinning() && !executor_exited.load(std::memory_order_acquire))
		{
			std::this_thread::yield();
		}
		if (!stop.wait() || !g_stop_signal)
		{
			failed.store(true, std::memory_order_release);
		}
	}
	catch (const std::exception & error)
	{
		report_failure("startup", error);
	}

	ULOG_INFO("unistackbot_control_node: signal %d received, draining executor", static_cast<int>(g_stop_signal));
	if (callbacks.joinable())
	{
		// Humble 的 load/switch 回调可能正等待下一拍交接控制器列表。
		// 先停收并排空回调；此时不能停止控制循环，否则在途回调可能永远等不到交接。
		executor->cancel();
		callbacks.join();
	}
	running.store(false, std::memory_order_release);
	if (control.joinable())
	{
		control.join();
	}
	// Humble 的 pre-shutdown 会释放接口，必须排在更新线程和服务回调退出之后。
	rclcpp::shutdown();
	return failed.load(std::memory_order_acquire) ? 1 : 0;
}
} // namespace

int main(int argc, char ** argv)
{
	unistackbot_common::ULogSession log_session;
	StopPipe stop;
	const bool signals_ready = stop.open();
	log_session.startConsole();
	if (!signals_ready)
	{
		ULOG_ERROR("unistackbot_control_node: cannot install signal handling");
		return 1;
	}
	int result = 1;
	try
	{
		rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
		result = runHost(stop);
	}
	catch (const std::exception & error)
	{
		ULOG_ERROR("unistackbot_control_node: %s", error.what());
		if (rclcpp::ok())
		{
			rclcpp::shutdown();
		}
	}
	unistackbot_common::ulog_flush();
	return result;
}
