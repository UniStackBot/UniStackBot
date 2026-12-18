#include "unistackbot_sim_control/sim_control_hardware.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

using namespace hardware_interface;
int main()
{
	HardwareInfo info{};
	info.hardware_parameters = {{"cmd_delay_cycles", "2"}, {"state_delay_cycles", "1"}};
	for (const std::string name : {"arm", "wheel", "locked", "passive"})
	{
		ComponentInfo joint{};
		joint.name = name;
		joint.parameters = {{"min", "-1"}, {"max", "1"}, {"max_velocity", "2"}};
		for (const std::string channel : {"position", "velocity", "effort"})
		{
			InterfaceInfo iface{};
			iface.name = channel;
			if (channel == "position")
			{
				iface.initial_value = "0.25";
			}
			joint.state_interfaces.push_back(iface);
			if ((name == "arm" && channel != "velocity") || (name == "wheel" && channel == "velocity") || name == "locked")
			{
				joint.command_interfaces.push_back(iface);
			}
		}
		if (name == "locked")
		{
			joint.parameters["motion"] = "false";
		}
		info.joints.push_back(joint);
	}
	auto & arm = info.joints.front();
	for (const auto * name : {"stiffness", "damping"})
	{
		InterfaceInfo iface{};
		iface.name = name;
		arm.command_interfaces.push_back(iface);
		arm.state_interfaces.push_back(iface);
	}
	arm.parameters["kp"] = "20";
	arm.parameters["kd"] = "2";
	auto reject = [&]
	{
		unistackbot_sim_control::SimControlHardware bad;
		assert(bad.on_init(info) == CallbackReturn::ERROR);
	};
	reject();
	arm.parameters["max_kp"] = "30";
	reject();
	arm.parameters["max_kd"] = "3";
	unistackbot_sim_control::SimControlHardware hw;
	assert(hw.on_init(info) == CallbackReturn::SUCCESS);
	auto commands = hw.export_command_interfaces();
	auto states = hw.export_state_interfaces();
	assert(commands.size() == 8 && states.size() == 26);
	assert(hw.on_activate(rclcpp_lifecycle::State{}) == CallbackReturn::SUCCESS);
	assert(commands[2].get_value() == 20 && commands[3].get_value() == 2);
	for (auto & cmd : commands)
	{
		cmd.set_value(cmd.get_interface_name() == "position" ? .75 : 1.);
	}
	auto value = [&](const char * key)
	{
		for (auto & state : states)
		{
			if (state.get_name() == key)
			{
				return state.get_value();
			}
		}
		std::abort();
	};
	auto tick = [&]
	{
		auto dt = rclcpp::Duration::from_seconds(.1);
		assert(hw.write(rclcpp::Time(0), dt) == return_type::OK);
		assert(hw.read(rclcpp::Time(0), dt) == return_type::OK);
	};
	for (int i = 0; i < 3; ++i)
	{
		tick();
		assert(value("arm/position") == .25 && value("arm/effort") == 0);
		assert(value("arm/stiffness") == 20 && value("arm/damping") == 2);
		assert(value("wheel/position") == .25);
	}
	tick();
	assert(std::abs(value("arm/position") - .45) < 1e-9 && value("arm/effort") == 1.);
	assert(std::abs(value("wheel/position") - .35) < 1e-9);
	for (int i = 0; i < 20; ++i)
	{
		tick();
	}
	assert(value("arm/position") == .75 && value("wheel/position") == 1.);
	assert(value("locked/position") == .25 && value("locked/effort") == 0.);
	assert(value("passive/position") == .25 && value("locked/feedback_valid") == 1.);
	std::uint64_t ns{};
	assert(unistackbot_common::decodeUint64(value("locked/feedback_stamp_hi"), value("locked/feedback_stamp_lo"), ns) && ns > 0);
	assert(value("arm/stiffness") == 1 && value("arm/damping") == 1);
	for (double bad : {-1., 31., std::numeric_limits<double>::quiet_NaN()})
	{
		commands[2].set_value(bad);
		for (int i = 0; i < 4; ++i)
		{
			tick();
		}
		assert(value("arm/stiffness") == 20 && value("arm/damping") == 2);
	}
	assert(hw.on_deactivate(rclcpp_lifecycle::State{}) == CallbackReturn::SUCCESS);
	assert(hw.on_shutdown(rclcpp_lifecycle::State{}) == CallbackReturn::SUCCESS);
	std::puts("PASS two command cycles + one state cycle, position+effort, velocity integration/limits, motion gate and passive axis");
}
