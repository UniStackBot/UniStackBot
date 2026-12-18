#include "unistackbot_algorithm/control/algorithm.hpp"
#include "unistackbot_contract/plugin_export.hpp"

#include <atomic>
#include <chrono>
#include <cstring>
#include <thread>

namespace host_test
{
using namespace unistackbot_algorithm;
// Test barriers belong only to the asynchronous probe.
std::atomic<bool> stall_step{false};
std::atomic<bool> in_step{false};
std::atomic<bool> stall_resume{false};
std::atomic<bool> in_resume{false};
std::atomic<unsigned> streamed{0};
class Probe final : public ControlAlgorithm
{
	bool gains_ = false;
	double targets_[6]{};
	bool automatic_ = false;
	bool short_ttl_ = false;
	bool no_budget_ = false;
	bool mixed_ = false;
	bool stopping_ = false;
	bool watchdog_ = false;

public:
	ConfigureResult configure(const AlgorithmConfig & config) override
	{
		ConfigureResult result{};
		gains_ = std::strncmp(config.private_config_path, "gains", 5) == 0;
		mixed_ = config.command_resources.count == 4;
		no_budget_ = std::strcmp(config.private_config_path, "disabled") == 0;
		automatic_ = std::strcmp(config.private_config_path, "auto_ttl") == 0;
		short_ttl_ = automatic_ || std::strcmp(config.private_config_path, "short_ttl") == 0 || std::strcmp(config.private_config_path, "no_timeout") == 0;
		watchdog_ = std::strcmp(config.private_config_path, "watchdog") == 0;
		result.capabilities.rt_safe = std::strcmp(config.private_config_path, "unsafe") != 0;
		const auto masks = config.command_channel_masks;
		if (config.abi_version != kAlgorithmAbiVersion || !masks.data || masks.count != config.command_resources.count)
		{
			result.code = Status::kInvalid;
		}
		else if (gains_)
		{
			if (!mixed_ || masks[0] != 55 || masks[1] != 50 || masks[2] != 52 || masks[3] != 1)
			{
				result.code = Status::kInvalid;
			}
		}
		else if (mixed_)
		{
			if (masks[0] != 1 || masks[1] != 2 || masks[2] != 4 || masks[3] != 1)
			{
				result.code = Status::kInvalid;
			}
		}
		else if (
			masks.count != 1 || masks[0] != 7 || config.observation_bindings.count != 3 || std::strcmp(config.observation_bindings[0].interface_name, "position") ||
			std::strcmp(config.observation_bindings[1].interface_name, "angular_velocity.z") || std::strcmp(config.observation_bindings[2].interface_name, "angular_velocity.x"))
		{
			result.code = Status::kInvalid;
		}
		return result;
	}
	ActivateResult activate(const ObservationView & obs) override
	{
		ActivateResult result{};
		stopping_ = false;
		for (std::size_t i = 0; i < obs.fields.count; ++i)
		{
			const auto & f = obs.fields[i];
			if (f.receive_stamp.ns != f.stamp_ns || f.receive_stamp.domain != obs.clock_domain || f.receive_stamp.valid != f.valid || f.sample_stamp.valid || f.sample_stamp.ns)
			{
				result.code = Status::kInvalid;
			}
		}
		if (!obs.anchor_valid || (!mixed_ && (obs.fields[1].value != 7 || !obs.fields[1].stamp_ns)))
		{
			result.code = Status::kInvalid;
		}
		return result;
	}
	Admission submit(const AlgorithmCommand & cmd, const ObservationView &) override
	{
		if (cmd.type == CommandType::kResume && stall_resume.load())
		{
			in_resume.store(true);
			while (stall_resume.load())
			{
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			}
			in_resume.store(false);
		}
		if (cmd.type == CommandType::kJointServo)
		{
			++streamed;
		}
		if (gains_ && cmd.type == CommandType::kDirectReference && cmd.direct_refs.count == 5)
		{
			for (std::size_t i = 0; i < 5; ++i)
			{
				const auto & r = cmd.direct_refs[i];
				targets_[r.channel] = r.value;
			}
		}
		stopping_ = cmd.type == CommandType::kStop;
		return {AdmissionKind::kAccepted, AdmissionReason::kNone, 0, false};
	}
	StepResult step(const CycleInput & in, CycleOutput & out) override
	{
		if (stall_step.load())
		{
			in_step.store(true);
			while (stall_step.load())
			{
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			}
			in_step.store(false);
		}
		if (short_ttl_)
		{
			out.valid_for_ns = 4000000;
			// Simulate a worker descheduled just after generating a reference.
			out.generated_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count() - (automatic_ ? 5000000 : 0);
		}
		if (in.observation.anchor_valid)
		{
			if (!in.observation.freshest_sample_id)
			{
				return StepResult::kFault;
			}
			if (!mixed_ && in.observation.fields[0].stamp_ns == 18014398509481985ULL && (in.observation.freshest_sample_id != 18014398759481985ULL || in.observation.max_source_skew_ns != 250000000))
			{
				return StepResult::kFault;
			}
		}
		out.reference_sequence = in.observation.snapshot_id;
		if (no_budget_ && in.step_deadline_ns)
		{
			return StepResult::kFault;
		}
		if (!(in.actual_dt_s > 0) || (watchdog_ && !in.step_deadline_ns))
		{
			return StepResult::kFault;
		}
		if (watchdog_ && in.observation.fields[0].value == .5)
		{
			const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(3);
			while (std::chrono::steady_clock::now() < until)
			{
			}
		}
		if (gains_)
		{
			out.refs.count = 0;
			for (std::uint8_t c : {0, 1, 2, 4, 5})
			{
				out.refs[out.refs.count++] = {0, c, 0, targets_[c], false};
			}
			for (std::size_t j = 1; j <= 2; ++j)
			{
				out.refs[out.refs.count++] = {j, 4, 0, 1., false};
				out.refs[out.refs.count++] = {j, 5, 0, .1, false};
			}
			if (in.observation.fields[0].value == .75)
			{
				out.refs[3].value = -1;
			}
			return StepResult::kNewReference;
		}
		if (mixed_)
		{
			out.refs[0] = {0, 0, 0, 7, false};
			out.refs[1] = {1, 1, 0, 8, false};
			out.refs[2] = {2, 2, 0, 9, false};
			out.refs[3] = {3, 0, 0, stopping_ ? 0.6 : 0.9, false};
			out.refs.count = 4;
			if (stopping_)
			{
				out.state = AlgorithmState::kHolding;
				out.output_class = OutputClass::kHolding;
			}
			return StepResult::kNewReference;
		}
		const auto & imu = in.observation.fields[1];
		if (!imu.valid)
		{
			// Deliberately emit an unclaimed channel after a valid prefix.
			out.refs[out.refs.count++] = {0, 0, 0, 999, false};
			out.refs[out.refs.count++] = {0, 3, 0, 999, false};
		}
		else
		{
			for (std::uint8_t c = 0; c < 3; ++c)
			{
				out.refs[out.refs.count++] = {0, c, 0, imu.value + c, false};
			}
		}
		return StepResult::kNewReference;
	}
	DeactivateResult deactivate(const DeactivateRequest &) override
	{
		return {Status::kOk, {}, true, true};
	}
};
}
UNISTACKBOT_EXPORT_ALGORITHM(host_test::Probe, "host_probe")
