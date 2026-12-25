#pragma once
#include "unistackbot_bus/master_factory.hpp"

#include <algorithm>
#include <memory>

namespace
{
using unistackbot_bus::MasterConfig;
using unistackbot_bus::NodeSnapshot;
using unistackbot_protocol::NodeCommand;
using NM = unistackbot_protocol::NodeMode;

// ── 捕获桩主站: publishCommand 留底, takeState 恰喂一次合格反馈 ──
class CaptureMaster final : public unistackbot_bus::MasterBase
{
public:
	unistackbot_statemachine::NeutralState bus_state{unistackbot_statemachine::NeutralState::kEnabled};
	[[nodiscard]] bool start(const MasterConfig & cfg) override
	{
		config = cfg;
		node_count_ = cfg.nodes.size();
		last_gpio_cmd.resize(cfg.gpios.size());
		for (std::size_t index = 0; index < cfg.gpios.size(); ++index)
		{
			last_gpio_cmd[index].values.resize(cfg.gpios[index].command_interfaces.size());
		}
		return true;
	}
	void stop() override
	{
	}
	[[nodiscard]] bool syncRead(std::vector<NodeSnapshot> & snapshots) override
	{
		++sync_reads;
		if (takeState(snapshots))
		{
			bus_state = unistackbot_statemachine::NeutralState::kEnabled;
			return true;
		}
		return false;
	}
	void syncWrite(const NodeCommand * commands, std::size_t count) override
	{
		last_cmd_.assign(commands, commands + count);
		++sync_writes;
	}
	void publishCommand(const NodeCommand * cmds, std::size_t n) override
	{
		last_cmd_.assign(cmds, cmds + n);
		++publish_count_;
	}
	[[nodiscard]] bool takeState(std::vector<NodeSnapshot> & out) override
	{
		if (!feed_once_ || out.size() != node_count_)
		{
			return false;
		}
		for (std::size_t i = 0; i < out.size(); ++i)
		{
			out[i].feedback.position = 0.40 + 0.01 * static_cast<double>(i); // 逐节点可分辨实测位
			out[i].feedback.speed = 0.0;
			out[i].feedback.tau = 0.0;
			out[i].state = unistackbot_statemachine::NeutralState::kEnabled;
			out[i].valid = true;
			out[i].stamp_ns = 18014398509481985ULL;
			out[i].sequence = 0x100000002ULL;
		}
		feed_once_ = false;
		return true;
	}
	std::vector<unistackbot_bus::SensorSnapshot> sensor_feed;
	bool sensor_pending = false;
	[[nodiscard]] bool takeSensors(std::vector<unistackbot_bus::SensorSnapshot> & out) override
	{
		if (!sensor_pending || out.size() != sensor_feed.size())
		{
			return false;
		}
		for (std::size_t k = 0; k < out.size(); ++k)
		{
			const auto & src = sensor_feed[k];
			if (src.values.size() != out[k].values.size())
			{
				return false;
			}
			std::copy(src.values.begin(), src.values.end(), out[k].values.begin());
			out[k].stamp_ns = src.stamp_ns;
			out[k].valid = src.valid;
		}
		sensor_pending = false;
		return true;
	}
	unistackbot_bus::BusHealthSnapshot bus_health{};
	std::vector<unistackbot_bus::GpioSnapshot> gpio_feed;
	bool gpio_pending = false;
	std::vector<unistackbot_bus::GpioCommand> last_gpio_cmd;
	std::size_t gpio_publish_count = 0;

	[[nodiscard]] unistackbot_bus::BusHealthSnapshot busHealth() const override
	{
		return bus_health;
	}
	[[nodiscard]] bool takeGpio(std::vector<unistackbot_bus::GpioSnapshot> & out) override
	{
		if (!gpio_pending || gpio_feed.size() != out.size())
		{
			return false;
		}
		for (std::size_t index = 0; index < out.size(); ++index)
		{
			auto & destination = out[index];
			const auto & source = gpio_feed[index];
			if (source.values.size() > destination.values.capacity())
			{
				return false;
			}
			// Shrink without reallocating to model a malformed driver snapshot in tests.
			destination.values.resize(source.values.size());
			std::copy(source.values.begin(), source.values.end(), destination.values.begin());
			destination.valid = source.valid;
			destination.stamp_ns = source.stamp_ns;
			destination.sequence = source.sequence;
		}
		gpio_pending = false;
		return true;
	}
	void publishGpio(const std::vector<unistackbot_bus::GpioCommand> & commands) override
	{
		for (std::size_t index = 0; index < commands.size(); ++index)
		{
			std::copy(commands[index].values.begin(), commands[index].values.end(), last_gpio_cmd[index].values.begin());
		}
		++gpio_publish_count;
	}
	void quickStop() override
	{
	}
	void enable(std::uint8_t id) override
	{
		enabled.push_back(id);
	}
	void disable(std::uint8_t id) override
	{
		disabled.push_back(id);
	}
	void clearFault() override
	{
	}
	[[nodiscard]] unistackbot_statemachine::NeutralState state() const override
	{
		return bus_state;
	}
	[[nodiscard]] unistackbot_bus::ParamStatus readParameter(std::uint8_t, std::uint32_t, std::uint64_t &, int) override
	{
		return unistackbot_bus::ParamStatus::kUnsupported;
	}
	[[nodiscard]] unistackbot_bus::ParamStatus writeParameter(std::uint8_t, std::uint32_t, std::uint64_t, int) override
	{
		return unistackbot_bus::ParamStatus::kUnsupported;
	}

	MasterConfig config;
	std::vector<std::uint8_t> enabled;
	std::vector<std::uint8_t> disabled;
	std::size_t node_count_ = 0;
	std::size_t publish_count_ = 0;
	std::size_t sync_reads = 0;
	std::size_t sync_writes = 0;
	std::vector<NodeCommand> last_cmd_;

private:
	bool feed_once_ = true;
};

CaptureMaster * g_cap = nullptr;
std::unique_ptr<unistackbot_bus::MasterBase> makeCapture()
{
	auto p = std::make_unique<CaptureMaster>();
	g_cap = p.get();
	return p;
}

} // namespace
