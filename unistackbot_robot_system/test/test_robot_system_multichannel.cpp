#include "capture_master.hpp"
#include "unistackbot_protocol/dm_motor_core.hpp"
#include "unistackbot_protocol/unitree_im_core.hpp"
#include "unistackbot_robot_system/robot_system.hpp"
#include "unistackbot_udp_board/board_assembly.hpp"

#include <cassert>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <thread>

#include <fcntl.h>
#include "hardware_interface/component_parser.hpp"
#include <linux/can.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

namespace
{
using namespace unistackbot_bus;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using unistackbot_robot_system::RobotSystem;
using unistackbot_udp_board::configureUdpBoard;

hardware_interface::HardwareInfo mixedRobot(const std::string & sensors = "")
{
	const auto robots = hardware_interface::parse_control_resources_from_urdf(std::string(R"(
<robot name="mixed"><ros2_control name="system" type="system">
  <hardware>
    <plugin>unistackbot_robot_system/RobotSystem</plugin>
    <param name="bus">capture</param><param name="endpoint">vcan0</param>
    <param name="allow_legacy_motion_params">true</param><param name="wait_ready_s">0.1</param>
    <param name="protocol">segment</param><param name="statemachine">default</param>
    <param name="baudrate">115200</param><param name="thread_priority">70</param>
    <param name="cpu_affinity">-1</param><param name="stale_cycles">25</param>
  </hardware>
  <joint name="arm"><command_interface name="position"/><param name="motion">true</param>
    <param name="max_velocity">3</param><param name="node_id">0x21</param>
    <param name="protocol">dm</param><param name="statemachine">dm_safety</param>
    <param name="ratio">1.5</param><param name="can_send_id">0x123</param>
    <param name="can_recv_id">456</param></joint>
  <joint name="wheel"><command_interface name="velocity"/><param name="motion">true</param></joint>
  <joint name="torque"><command_interface name="effort"/><param name="motion">true</param></joint>
  <joint name="mixed"><command_interface name="effort"/><command_interface name="position"/>
    <command_interface name="velocity"/><param name="motion">true</param>
    <param name="kp">12</param><param name="kd">0.5</param></joint>
  <joint name="hold"><command_interface name="position"/><param name="motion">false</param>
    <param name="disabled_policy">hold_position</param></joint>
  <joint name="stop"><command_interface name="velocity"/><param name="motion">false</param>
    <param name="disabled_policy">stop</param></joint>
  <joint name="passive"><state_interface name="position"/></joint>
)") + sensors + "</ros2_control></robot>");
	assert(robots.size() == 1);
	return robots.front();
}

void reject(const hardware_interface::HardwareInfo & info)
{
	RobotSystem robot;
	g_cap = nullptr;
	assert(robot.on_init(info) == CallbackReturn::ERROR);
	assert(!g_cap); // refused before master creation
}

void checkExternalDriven()
{
	auto info = mixedRobot();
	info.hardware_parameters["execution_mode"] = "external_driven";
	info.hardware_parameters["io_budget_us"] = "1";
	info.hardware_parameters.erase("thread_priority");
	info.hardware_parameters.erase("cpu_affinity");
	RobotSystem robot;
	assert(robot.on_init(info) == CallbackReturn::SUCCESS);
	g_cap->bus_state = unistackbot_statemachine::NeutralState::kUnknown;
	const rclcpp_lifecycle::State state;
	const rclcpp::Time now(0);
	const auto period = rclcpp::Duration::from_seconds(.002);
	assert(robot.on_configure(state) == CallbackReturn::SUCCESS);
	assert(robot.read(now, period) == return_type::OK && g_cap->sync_reads == 0);
	assert(robot.on_activate(state) == CallbackReturn::SUCCESS);
	assert(g_cap->sync_reads == 1 && g_cap->sync_writes == 1 && !g_cap->enabled.empty());
	auto outputs = robot.export_command_interfaces();
	assert(robot.read(now, period) == return_type::OK);
	assert(outputs.front().get_value() == .40); // Activation feedback can seed the first CM cycle.
	assert(robot.write(now, period) == return_type::OK);
	assert(g_cap->sync_writes == 2 && g_cap->publish_count_ == 0);
	assert(robot.on_deactivate(state) == CallbackReturn::SUCCESS);
	assert(g_cap->sync_writes == 3 && g_cap->disabled.size() == g_cap->enabled.size());
	for (const auto & command : g_cap->last_cmd_)
	{
		assert(command.mode == NM::kStop);
	}
	assert(robot.write(now, period) == return_type::OK && g_cap->sync_writes == 3);

	info.hardware_parameters["bus"] = "serial";
	RobotSystem serial;
	assert(serial.on_init(info) == CallbackReturn::ERROR);
	std::cout << "PASS external-driven activation, read/write and bounded deactivate flush\n";
}

void checkGains()
{
	auto info = mixedRobot();
	auto & joint = info.joints[3];
	for (const auto * name : {"stiffness", "damping"})
	{
		hardware_interface::InterfaceInfo iface{};
		iface.name = name;
		joint.command_interfaces.push_back(iface);
	}
	reject(info);
	joint.parameters["max_kp"] = "40";
	reject(info);
	joint.parameters["max_kd"] = "0.1";
	reject(info);
	joint.parameters["max_kd"] = "4";
	RobotSystem robot;
	assert(robot.on_init(info) == CallbackReturn::SUCCESS && g_cap->config.nodes[3].dynamic_gains);
	rclcpp_lifecycle::State state;
	assert(robot.on_configure(state) == CallbackReturn::SUCCESS);
	assert(robot.on_activate(state) == CallbackReturn::SUCCESS);
	auto cmd = robot.export_command_interfaces();
	assert(cmd.size() == 8 && cmd[6].get_name() == "mixed/stiffness" && cmd[7].get_name() == "mixed/damping");
	assert(cmd[6].get_value() == 12 && cmd[7].get_value() == .5);
	const rclcpp::Time now(0);
	const auto dt = rclcpp::Duration::from_seconds(.002);
	assert(robot.read(now, dt) == return_type::OK);
	auto write = [&](double kp, double kd)
	{
		cmd[4].set_value(1);
		cmd[6].set_value(kp);
		cmd[7].set_value(kd);
		assert(robot.write(now, dt) == return_type::OK);
		return g_cap->last_cmd_[3];
	};
	const auto valid = write(20, 2);
	assert(valid.position == 1 && valid.kp == 20 && valid.kd == 2);
	for (double bad : {-1., 41., std::numeric_limits<double>::quiet_NaN()})
	{
		for (auto f : {write(bad, 2), write(20, bad)})
		{
			assert(f.kp == 12 && f.kd == .5 && f.mode == NM::kRun);
			assert(f.position == .40 + .03 && !f.speed && !f.tau);
		}
	}
	assert(robot.on_deactivate(state) == CallbackReturn::SUCCESS);
}

void checkChannels()
{
	auto info = mixedRobot();
	info.hardware_parameters["command_timeout_s"] = "0.125";
	info.hardware_parameters["timing_mode"] = "phase_lock";
	for (const auto & key : {"disabled_policy", "can_send_id", "node_id", "kp"})
	{
		auto bad = info;
		bad.joints[0].parameters[key] = std::string(key) == "node_id" ? "256" : "bogus";
		reject(bad);
	}
	auto invalid = info;
	invalid.joints[0].command_interfaces.front().name = "bogus";
	reject(invalid);
	invalid = info;
	invalid.hardware_parameters.erase("allow_legacy_motion_params");
	reject(invalid);

	RobotSystem robot;
	assert(robot.on_init(info) == CallbackReturn::SUCCESS);
	const auto & cfg = g_cap->config;
	assert(cfg.command_timeout_s == 0.125 && cfg.timing_mode == unistackbot_bus::TimingMode::kPhaseLock);
	assert(cfg.nodes.size() == 7 && cfg.endpoint == "vcan0" && cfg.baudrate == 115200);
	assert(cfg.cpu_affinity == -1 && cfg.thread_priority == 70 && cfg.stale_cycles == 25);
	assert(cfg.protocol == "segment" && cfg.statemachine == "default");
	const auto & arm = cfg.nodes.front();
	assert(arm.name == "arm" && arm.id == 33 && cfg.nodes[1].id == 1);
	assert(arm.protocol == "dm" && arm.statemachine == "dm_safety" && arm.ratio == 1.5);
	assert(arm.can_send_id == 0x123 && arm.can_recv_id == 456);
	assert(cfg.bus_params == info.hardware_parameters && arm.params == info.joints[0].parameters);
	rclcpp_lifecycle::State state;
	assert(robot.on_configure(state) == CallbackReturn::SUCCESS);
	assert(robot.on_activate(state) == CallbackReturn::SUCCESS);
	assert(g_cap->enabled.size() == 7 && g_cap->enabled.front() == 33);
	auto cmd = robot.export_command_interfaces();
	const std::vector<std::string> names{"arm/position", "wheel/velocity", "torque/effort", "mixed/effort", "mixed/position", "mixed/velocity"};
	assert(cmd.size() == names.size());
	for (std::size_t i = 0; i < cmd.size(); ++i)
	{
		assert(cmd[i].get_name() == names[i]);
		cmd[i].set_value(9);
	}
	auto observations = robot.export_state_interfaces();
	assert(observations.size() == 42);
	const rclcpp::Time now(0);
	const auto dt = rclcpp::Duration::from_seconds(.002);
	assert(robot.write(now, dt) == return_type::OK);
	const auto & frame = g_cap->last_cmd_;
	assert(frame.size() == 7 && frame[4].mode == NM::kStop);
	assert(robot.read(now, dt) == return_type::OK);
	const auto pos = [](int i)
	{
		return .40 + .01 * i;
	};
	assert(cmd[0].get_value() == pos(0) && cmd[4].get_value() == pos(3));
	for (int i : {1, 2, 3, 5})
	{
		assert(cmd[i].get_value() == 0);
	}
	for (std::size_t i = 0; i < cmd.size(); ++i)
	{
		cmd[i].set_value(i + 1);
	}
	assert(robot.write(now, dt) == return_type::OK);
	for (int i = 0; i < 5; ++i)
	{
		assert(frame[i].mode == NM::kRun);
	}
	assert(frame[0].position == 1 && frame[0].speed == 3 && frame[0].tau == 0);
	assert(frame[1].position == pos(1) && frame[1].speed == 2 && frame[1].tau == 0);
	assert(frame[2].position == pos(2) && frame[2].speed == 0 && frame[2].tau == 3);
	assert(frame[3].position == 5 && frame[3].speed == 6 && frame[3].tau == 4);
	assert(frame[3].kp == 12 && frame[3].kd == .5);
	assert(frame[4].position == pos(4) && frame[4].speed == 0 && frame[4].tau == 0);
	for (int i : {5, 6})
	{
		assert(frame[i].mode == NM::kStop && frame[i].position == 0 && frame[i].speed == 0 && frame[i].tau == 0);
	}
	assert(robot.on_deactivate(state) == CallbackReturn::SUCCESS);
	assert(g_cap->disabled == g_cap->enabled);
	assert(robot.on_configure(state) == CallbackReturn::SUCCESS);
	for (const auto & c : cmd)
	{
		assert(c.get_value() == 0);
	}
	for (const auto & s : observations)
	{
		assert(s.get_value() == 0);
	}
	std::cout << "PASS channels, first feedback, gates, generic CAN parameters and node IDs\n";
}

void checkBusState()
{
	using unistackbot_statemachine::NeutralState;
	auto info = mixedRobot();
	{
		auto large = info;
		for (int i = 7; i < 26; ++i)
		{
			large.joints.push_back(info.joints.back());
			large.joints.back().name = "passive" + std::to_string(i);
		}
		RobotSystem defaults;
		assert(defaults.on_init(large) == CallbackReturn::SUCCESS);
		assert(defaults.export_state_interfaces().size() == 26 * 6);
	}
	info.hardware_parameters["export_bus_state"] = "invalid";
	reject(info);
	info.hardware_parameters["export_bus_state"] = "true";
	RobotSystem robot;
	assert(robot.on_init(info) == CallbackReturn::SUCCESS);
	const auto observations = robot.export_state_interfaces();
	assert(observations.size() == 52 && observations[42].get_name() == "system/bus_state");
	assert(observations[42].get_value() == 0);
	for (auto state : {NeutralState::kEnabled, NeutralState::kUnknown, NeutralState::kFault})
	{
		g_cap->bus_state = state;
		assert(robot.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.002)) == return_type::OK);
		assert(observations[42].get_value() == static_cast<double>(state));
	}
	const rclcpp::Time now(0);
	const auto dt = rclcpp::Duration::from_seconds(.002);
	constexpr auto kErrorCount = 0x10000000AULL;
	g_cap->bus_health = {BusFaultSeverity::kFatal, BusErrorCategory::kLinkDown, 0xF1234567u, kErrorCount, 100, true};
	assert(robot.read(now, dt) == return_type::OK);
	assert(observations[46].get_value() == 3 && observations[47].get_value() == 1 && observations[48].get_value() == 0xF1234567u);
	std::uint64_t error_count = 0;
	assert(unistackbot_common::decodeUint64(observations[49].get_value(), observations[50].get_value(), error_count) && error_count == kErrorCount);
	assert(observations[51].get_value() == 1);
	rclcpp_lifecycle::State lifecycle;
	assert(robot.on_deactivate(lifecycle) == CallbackReturn::SUCCESS);
	assert(robot.on_configure(lifecycle) == CallbackReturn::SUCCESS);
	for (std::size_t index = 42; index < observations.size(); ++index)
	{
		assert(observations[index].get_value() == 0);
	}
	RobotSystem other;
	info.name = "right_bus";
	assert(other.on_init(info) == CallbackReturn::SUCCESS);
	assert(other.export_state_interfaces()[42].get_name() == "right_bus/bus_state" && observations[42].get_name() == "system/bus_state");
	info.name.clear();
	RobotSystem unnamed;
	assert(unnamed.on_init(info) == CallbackReturn::SUCCESS);
	assert(unnamed.export_state_interfaces()[42].get_name() == "capture/bus_state");
	std::cout << "PASS independent bus identities, health fields, lossless counts and lifecycle reset\n";
}

// Use the production factories and transports. CAN runs only in a private vcan namespace.
void checkBusAnchor(bool serial)
{
	const int fd = serial ? posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK) : socket(PF_CAN, SOCK_RAW, CAN_RAW);
	assert(fd >= 0);
	auto info = mixedRobot();
	info.joints.resize(1);
	auto & params = info.hardware_parameters;
	params["bus"] = serial ? "serial" : "canfd";
	params["thread_priority"] = "0";
	params["baudrate"] = "6000000";
	params["protocol"] = params["statemachine"] = serial ? "unitree_im" : "dm4310";
	auto & joint = info.joints[0].parameters;
	joint = {{"node_id", "1"}, {"motion", "true"}, {"max_velocity", "3"}};
	if (serial)
	{
		assert(!grantpt(fd) && !unlockpt(fd) && ptsname(fd));
		params["endpoint"] = ptsname(fd);
		joint["ratio"] = "12.666666666666666";
	}
	else
	{
		sockaddr_can addr{};
		addr.can_family = AF_CAN;
		addr.can_ifindex = if_nametoindex("vcan0");
		assert(addr.can_ifindex && !bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)));
		joint["ratio"] = "1";
		joint["can_send_id"] = "1";
		joint["can_recv_id"] = "17";
	}
	RobotSystem robot;
	assert(robot.on_init(info) == CallbackReturn::SUCCESS);
	rclcpp_lifecycle::State state;
	assert(robot.on_configure(state) == CallbackReturn::SUCCESS);
	auto obs = robot.export_state_interfaces();
	auto cmd = robot.export_command_interfaces();
	auto read = [&]
	{
		assert(robot.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.002)) == return_type::OK);
	};
	read();
	assert(!obs[3].get_value() && !obs[4].get_value());
	for (int attempt = 0; attempt < 100 && !obs[3].get_value(); ++attempt)
	{
		if (serial)
		{
			std::uint8_t packet[26] = {0xfc, 0xee, 1};
			packet[11] = 64;
			const auto crc = unistackbot_protocol::unitree_im::crc32(packet + 2, 20);
			std::memcpy(packet + 22, &crc, 4);
			assert(write(fd, packet, sizeof packet) == sizeof packet);
		}
		else
		{
			using namespace unistackbot_protocol::dm_motor;
			can_frame frame{};
			frame.can_id = 17;
			frame.can_dlc = 8;
			unistackbot_protocol::NodeFeedback feedback{};
			feedback.position = .25;
			assert(packFeedback(frame.data, 8, feedback, 1., DmMotorType::kDm4310) == 8);
			assert(write(fd, &frame, sizeof frame) == sizeof frame);
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
		read();
	}
	assert(obs[3].get_value() == 1 && obs[4].get_value() > 0 && obs[0].get_value() > .1);
	assert(cmd.front().get_value() == obs[0].get_value());
	close(fd);
	std::cout << "PASS measured position anchor " << params["bus"] << "\n";
}

void checkSensors()
{
	auto info = mixedRobot(R"(
  <sensor name="imu_chassis">
    <param name="source">frame_1</param>
    <state_interface name="angular_velocity.x"/>
    <state_interface name="feedback_valid"/>
    <state_interface name="angular_velocity.y"/>
    <state_interface name="angular_velocity.z"/>
    <state_interface name="linear_acceleration.z"/>
    <state_interface name="feedback_stamp_hi"/>
  </sensor>
  <sensor name="ft_wrist"><state_interface name="force.z"/></sensor>)");
	for (const auto & bad_name : {"arm", "imu_chassis", ""})
	{
		auto bad = info;
		bad.sensors[1].name = bad_name;
		reject(bad);
	}
	auto bad = info;
	bad.sensors[0].state_interfaces[2].name = "angular_velocity.x";
	reject(bad);
	bad = info;
	bad.sensors[1].state_interfaces[0].name = "feedback_valid";
	reject(bad);

	info.hardware_parameters["export_bus_state"] = "true";
	info.hardware_parameters["feedback_timeout_s"] = "0";
	reject(info);
	info.hardware_parameters["feedback_timeout_s"] = "0.04";
	RobotSystem robot;
	assert(robot.on_init(info) == CallbackReturn::SUCCESS);
	const auto & specs = g_cap->config.sensors;
	assert(specs.size() == 2 && specs[0].name == "imu_chassis" && specs[1].name == "ft_wrist");
	assert(specs[0].params.at("source") == "frame_1" && specs[0].state_interfaces.size() == 4);
	rclcpp_lifecycle::State state;
	assert(robot.on_configure(state) == CallbackReturn::SUCCESS);
	const auto obs = robot.export_state_interfaces();
	const std::vector<std::string> tail{
		"system/bus_state",
		"system/bus_clock_domain",
		"system/bus_feedback_seq_hi",
		"system/bus_feedback_seq_lo",
		"system/bus_health_severity",
		"system/bus_health_category",
		"system/bus_health_raw_code",
		"system/bus_health_error_count_hi",
		"system/bus_health_error_count_lo",
		"system/bus_stop_latched",
		"imu_chassis/angular_velocity.x",
		"imu_chassis/angular_velocity.y",
		"imu_chassis/angular_velocity.z",
		"imu_chassis/linear_acceleration.z",
		"imu_chassis/feedback_valid",
		"imu_chassis/feedback_stamp_hi",
		"imu_chassis/feedback_stamp_lo",
		"ft_wrist/force.z",
		"ft_wrist/feedback_valid",
		"ft_wrist/feedback_stamp_hi",
		"ft_wrist/feedback_stamp_lo"};
	assert(obs.size() == 42 + tail.size());
	std::size_t index = 0;
	for (const auto & joint : info.joints)
	{
		for (const auto * name : {"position", "velocity", "effort", "feedback_valid", "feedback_stamp_hi", "feedback_stamp_lo"})
		{
			assert(obs[index++].get_name() == joint.name + "/" + name);
		}
	}
	for (const auto & name : tail)
	{
		assert(obs[index++].get_name() == name);
	}
	auto read = [&]
	{
		assert(robot.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.002)) == return_type::OK);
	};
	read();
	std::uint64_t ns{};
	assert(unistackbot_common::decodeUint64(obs[4].get_value(), obs[5].get_value(), ns) && ns == 18014398509481985ULL);
	assert(obs[43].get_value() == 0 && obs[44].get_value() == 1 && obs[45].get_value() == 2);
	for (std::size_t i = 52; i < obs.size(); ++i)
	{
		assert(obs[i].get_value() == 0);
	}
	g_cap->sensor_feed = {{{1, 2, 3, 4}, true, 1000000000}, {{5}, true, 2000000000}};
	g_cap->sensor_pending = true;
	read();
	const double expected[] = {1, 2, 3, 4, 1, 0, 1000000000, 5, 1, 0, 2000000000};
	for (std::size_t i = 0; i < 11; ++i)
	{
		assert(obs[52 + i].get_value() == expected[i]);
	}
	g_cap->sensor_feed = {{{9, 9, 9, 9}, false, 4000000000}, {{6}, true, 4000000000}};
	g_cap->sensor_pending = true;
	read();
	read(); // no new frame
	assert(obs[56].get_value() == 0 && obs[58].get_value() == 1000000000);
	for (std::size_t i = 0; i < 4; ++i)
	{
		assert(obs[52 + i].get_value() == expected[i]);
	}
	assert(obs[59].get_value() == 6 && obs[60].get_value() == 1 && obs[62].get_value() == 4000000000);
	g_cap->sensor_feed[0].valid = true;
	g_cap->sensor_pending = true;
	read();
	assert(obs[3].get_value() == 1);
	const auto stamp = obs[4].get_value();
	std::this_thread::sleep_for(std::chrono::milliseconds(65));
	read();
	assert(obs[3].get_value() == 0 && obs[4].get_value() == stamp && obs[0].get_value() == .40);
	assert(obs[42].get_value() == static_cast<double>(unistackbot_statemachine::NeutralState::kUnknown));
	g_cap->bus_state = unistackbot_statemachine::NeutralState::kFault;
	read();
	assert(obs[42].get_value() == static_cast<double>(unistackbot_statemachine::NeutralState::kFault));
	assert(obs[56].get_value() == 0 && obs[60].get_value() == 0 && obs[58].get_value() == 4000000000);
	g_cap->sensor_pending = true;
	read();
	assert(obs[52].get_value() == 9 && obs[56].get_value() == 1 && obs[58].get_value() == 4000000000);
	assert(robot.on_configure(state) == CallbackReturn::SUCCESS);
	for (std::size_t i = 52; i < obs.size(); ++i)
	{
		assert(obs[i].get_value() == 0);
	}
	std::cout << "PASS sensor order, independent IMU/FT frames, stale retention, recovery and reset\n";
}

void checkGpio()
{
	auto info = mixedRobot(R"(
  <sensor name="monitor"><state_interface name="signal"/></sensor>
  <gpio name="switches">
    <param name="source">panel</param>
    <state_interface name="feedback_valid"/>
    <state_interface name="input"/>
    <state_interface name="feedback_stamp_hi"/>
    <state_interface name="feedback_stamp_lo"/>
  </gpio>
  <gpio name="valve"><command_interface name="open"/></gpio>
  <gpio name="motor_io">
    <state_interface name="ready"/>
    <command_interface name="enable"/>
    <command_interface name="level"/>
  </gpio>)");
	info.hardware_parameters["export_bus_state"] = "true";
	info.hardware_parameters["feedback_timeout_s"] = "0.04";
	for (const char * name : {"", "arm", "monitor", "switches", "system"})
	{
		auto bad = info;
		bad.gpios[1].name = name;
		reject(bad);
	}
	for (const char * name : {"", "enable", "feedback_valid", "feedback_stamp_hi", "feedback_stamp_lo"})
	{
		auto bad = info;
		bad.gpios[2].command_interfaces[1].name = name;
		reject(bad);
	}
	auto bad = info;
	bad.gpios[0].state_interfaces[1].name.clear();
	reject(bad);
	bad = info;
	bad.gpios[0].state_interfaces.push_back(bad.gpios[0].state_interfaces[1]);
	reject(bad);
	bad = info;
	bad.gpios[0].state_interfaces[1].name = "feedback_valid";
	reject(bad);
	bad = info;
	bad.sensors[0].name = info.name;
	reject(bad);

	RobotSystem robot;
	assert(robot.on_init(info) == CallbackReturn::SUCCESS);
	assert(g_cap->config.gpios.size() == 3 && g_cap->config.gpios[0].params.at("source") == "panel");
	assert(g_cap->config.gpios[0].state_interfaces == std::vector<std::string>{"input"});
	const rclcpp_lifecycle::State lifecycle;
	assert(robot.on_configure(lifecycle) == CallbackReturn::SUCCESS);
	auto states = robot.export_state_interfaces();
	auto commands = robot.export_command_interfaces();
	const char * state_names[] = {"switches/input", "switches/feedback_valid", "switches/feedback_stamp_hi", "switches/feedback_stamp_lo",
								"motor_io/ready", "motor_io/feedback_valid", "motor_io/feedback_stamp_hi", "motor_io/feedback_stamp_lo"};
	const char * command_names[] = {"valve/open", "motor_io/enable", "motor_io/level"};
	constexpr std::size_t kGpioStateOffset = 56;
	constexpr std::size_t kGpioCommandOffset = 6;
	assert(states.size() == kGpioStateOffset + 8 && states[kGpioStateOffset - 1].get_name() == "monitor/feedback_stamp_lo");
	assert(commands.size() == kGpioCommandOffset + 3 && commands[kGpioCommandOffset - 1].get_name() == "mixed/velocity");
	for (std::size_t index = 0; index < 8; ++index)
	{
		assert(states[kGpioStateOffset + index].get_name() == state_names[index]);
	}
	for (std::size_t index = 0; index < 3; ++index)
	{
		assert(commands[kGpioCommandOffset + index].get_name() == command_names[index]);
	}
	const auto field = [&](std::size_t index)
	{
		return states[kGpioStateOffset + index].get_value();
	};
	const rclcpp::Time now(0);
	const auto dt = rclcpp::Duration::from_seconds(.002);
	auto read = [&]
	{
		assert(robot.read(now, dt) == return_type::OK);
	};
	auto write = [&]
	{
		assert(robot.write(now, dt) == return_type::OK);
	};
	constexpr std::uint64_t kSampleStamp = 0x200000007ULL;
	g_cap->gpio_feed = {{{1}, true, kSampleStamp, 1}, {{}, false, 0, 0}, {{9}, true, 15, 3}};
	g_cap->gpio_pending = true;
	read();
	std::uint64_t stamp = 0;
	assert(field(0) == 1 && field(1) == 1 && unistackbot_common::decodeUint64(field(2), field(3), stamp) && stamp == kSampleStamp);
	assert(field(4) == 9 && field(5) == 1 && field(7) == 15);
	g_cap->gpio_feed[0] = {{0}, false, 99, 2};
	g_cap->gpio_feed[2] = {{}, true, 123, 4};
	g_cap->gpio_pending = true;
	read();
	assert(field(0) == 1 && field(1) == 0 && field(3) == 7);
	assert(field(4) == 9 && field(5) == 0 && field(7) == 15);
	g_cap->gpio_feed[0] = {{2}, true, 21, 5};
	g_cap->gpio_feed[2] = {{8}, true, 22, 6};
	g_cap->gpio_pending = true;
	read();
	assert(field(0) == 2 && field(1) == 1 && field(4) == 8 && field(5) == 1);
	std::this_thread::sleep_for(std::chrono::milliseconds(65));
	read();
	assert(field(0) == 2 && field(1) == 0 && field(3) == 21);
	assert(field(4) == 8 && field(5) == 0 && field(7) == 22);
	commands[kGpioCommandOffset].set_value(0.25);
	commands[kGpioCommandOffset + 1].set_value(1);
	commands[kGpioCommandOffset + 2].set_value(0.75);
	write();
	assert(g_cap->gpio_publish_count == 1 && g_cap->last_gpio_cmd[0].values.empty() && g_cap->last_gpio_cmd[1].values[0] == 0.25);
	assert(g_cap->last_gpio_cmd[2].values[0] == 1 && g_cap->last_gpio_cmd[2].values[1] == 0.75);
	commands[kGpioCommandOffset].set_value(std::numeric_limits<double>::quiet_NaN());
	commands[kGpioCommandOffset + 1].set_value(std::numeric_limits<double>::infinity());
	commands[kGpioCommandOffset + 2].set_value(0.5);
	write();
	assert(g_cap->gpio_publish_count == 2 && g_cap->last_gpio_cmd[1].values[0] == 0.25);
	assert(g_cap->last_gpio_cmd[2].values[0] == 1 && g_cap->last_gpio_cmd[2].values[1] == 0.5);
	assert(robot.on_deactivate(lifecycle) == CallbackReturn::SUCCESS);
	assert(robot.on_configure(lifecycle) == CallbackReturn::SUCCESS);
	for (std::size_t index = 0; index < 8; ++index)
	{
		assert(field(index) == 0);
	}
	for (std::size_t index = kGpioCommandOffset; index < commands.size(); ++index)
	{
		assert(commands[index].get_value() == 0);
		commands[index].set_value(std::numeric_limits<double>::quiet_NaN());
	}
	write();
	assert(g_cap->last_gpio_cmd[1].values[0] == 0 && g_cap->last_gpio_cmd[2].values[0] == 0 && g_cap->last_gpio_cmd[2].values[1] == 0);
	std::cout << "PASS GPIO declaration checks, order, round trip, hold, staleness and reset\n";
}

void checkInventory()
{
	char dir[] = "/tmp/robot-system-XXXXXX";
	assert(mkdtemp(dir));
	const std::filesystem::path tmp(dir);
	const auto layout = tmp / "layout.yaml";
	std::ofstream file(layout);
	file << "joints:\n";
	for (int i = 0; i < 26; ++i)
	{
		file << "  - {name: j" << i << ", kind: " << (i < 24 ? "arm_head" : "wheel_drive") << ", bus: " << i / 8 << ", motor: " << i % 8 << "}\n";
	}
	file.close();
	RawBusSpec raw;
	raw.bus = "udp";
	raw.bus_params = {{"board_layout_file", layout.string()}, {"board_ctrl_words", "0x04,4,0,0"}, {"board_feedback_timeout_s", "0.25"}};
	for (int i = 14; i > 0; --i)
	{
		raw.joints.push_back({"j" + std::to_string(i), {}});
	}
	ResolvedBusTopology out;
	std::string error;
	assert(configureUdpBoard(raw, out, error));
	assert(out.config.nodes.size() == 26 && out.logical_to_physical.size() == 14);
	const auto * board = unistackbot_udp_board::findUdpBoardConfig(out.config);
	assert(board && board->ctrl_words[0] == 4 && board->feedback_timeout_s == .25 && out.config.feedback_timeout_s == .25);
	assert(out.disabled_policy[0] == DisabledHoldPolicy::kHoldPosition);
	assert(out.disabled_policy[25] == DisabledHoldPolicy::kStop);
	for (int i = 0; i < 14; ++i)
	{
		assert(out.logical_to_physical[i] == 14u - i);
	}
	raw.joints[0].params = {{"slot_motor", "6"}, {"disabled_policy", "stop"}};
	assert(configureUdpBoard(raw, out, error) && out.disabled_policy[14] == DisabledHoldPolicy::kStop);
	raw.joints[0].params["slot_motor"] = "5";
	assert(!configureUdpBoard(raw, out, error));
	raw.bus_params.clear();
	raw.joints = {{"axis", {{"slot_kind", "bogus"}}}};
	assert(!configureUdpBoard(raw, out, error));

	auto info = mixedRobot();
	info.joints.resize(1);
	info.joints[0].name = "j14";
	auto & params = info.hardware_parameters;
	params["bus"] = "capture_udp";
	params["board_layout_file"] = layout.string();
	params["motion_profile_file"] = (tmp / "profile.yaml").string();
	params["topology_file"] = (tmp / "topology.yaml").string();
	std::ofstream(params["motion_profile_file"]) << "motion_allow: {groups: [allowed]}\n";
	std::ofstream(params["topology_file"]) << "groups: {allowed: {joints: [j0]}}\n";
	reject(info); // physical-only joint cannot be authorized
	std::ofstream(params["topology_file"]) << "groups: {allowed: {joints: [j14]}}\n";
	info.joints[0].parameters["motion"] = "false";
	RobotSystem robot;
	assert(robot.on_init(info) == CallbackReturn::SUCCESS);
	auto cmd = robot.export_command_interfaces();
	assert(cmd.size() == 1 && cmd.front().get_name() == "j14/position");
	const rclcpp::Time now(0);
	const auto dt = rclcpp::Duration::from_seconds(.002);
	assert(robot.read(now, dt) == return_type::OK);
	cmd.front().set_value(.75);
	assert(robot.write(now, dt) == return_type::OK);
	assert(g_cap->last_cmd_[14].position == .75 && g_cap->last_cmd_[0].position == .40);
	assert(g_cap->last_cmd_[25].mode == NM::kStop);
	std::filesystem::remove_all(tmp);
	std::cout << "PASS UDP 26/14, mapping, reconciliation, profile authority and hidden nodes\n";
}
} // namespace

int main()
{
	RobotSystem::registerKnownBuses();
	assert(findBusConfigurator("udp") == &configureUdpBoard);
	assert(!findBusConfigurator("canfd") && !findBusConfigurator("serial"));
	assert(registerMaster("capture", &makeCapture));
	assert(registerMaster("capture_udp", &makeCapture));
	assert(registerBusConfigurator("capture_udp", &configureUdpBoard));
	checkChannels();
	checkExternalDriven();
	checkGains();
	checkBusState();
	checkSensors();
	checkGpio();
	checkBusAnchor(true);
	if (std::getenv("UNISTACKBOT_TEST_VCAN"))
	{
		checkBusAnchor(false);
	}
	checkInventory();
}
