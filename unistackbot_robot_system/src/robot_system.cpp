#include "ulog/ulog.hpp"
#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_canfd/canfd_master.hpp"
#include "unistackbot_robot_system/robot_system.hpp"
#include "unistackbot_serial/serial_master.hpp"
#include "unistackbot_statemachine/neutral_state.hpp"
#include "unistackbot_udp_board/udp_master.hpp"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <thread>
#include <unordered_set>

#include "pluginlib/class_list_macros.hpp"
#include <yaml-cpp/yaml.h>

namespace unistackbot_robot_system
{

// Keep one writer reference for this hardware component.
RobotSystem::GainLog::GainLog()
{
	unistackbot_common::ulog_init_console();
}
RobotSystem::GainLog::~GainLog()
{
	unistackbot_common::ulog_shutdown();
}

void RobotSystem::registerKnownBuses()
{
	// 组合根注册表 (加总线 = 加一行; 各包自注册幂等)
	static const bool done = []()
	{
		(void)unistackbot_udp_board::UdpMaster::registerToMasterFactory();
		(void)unistackbot_serial::registerToMasterFactory();
		(void)unistackbot_canfd::registerToMasterFactory();
		return true;
	}();
	(void)done;
}

namespace
{
bool isPeripheralHealthInterface(const std::string & name)
{
	return name == "feedback_valid" || name == "feedback_stamp_hi" || name == "feedback_stamp_lo";
}

bool readNumber(const std::unordered_map<std::string, std::string> & params, const char * key, double & value)
{
	const auto it = params.find(key);
	if (it == params.end())
	{
		return true;
	}
	const auto & text = it->second;
	const auto end = text.data() + text.size();
	const auto result = std::from_chars(text.data(), end, value);
	if (result.ec == std::errc{} && result.ptr == end && std::isfinite(value))
	{
		return true;
	}
	ULOG_ERROR("invalid %s=%s", key, text.c_str());
	return false;
}
} // namespace

hardware_interface::CallbackReturn RobotSystem::on_init(const hardware_interface::HardwareInfo & info)
{
	if (!gain_log_)
	{
		gain_log_ = std::make_unique<GainLog>();
	}
	if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS)
	{
		return hardware_interface::CallbackReturn::ERROR;
	}
	const auto & params = info_.hardware_parameters;
	auto it = params.find("bus");
	if (it == params.end() || it->second.empty())
	{
		ULOG_ERROR("robot_system: 缺 <param name=\"bus\"> (总线名 = createMaster 工厂 key)");
		return hardware_interface::CallbackReturn::ERROR;
	}
	bus_name_ = it->second;
	bus_resource_ = !info_.name.empty() ? info_.name : bus_name_;
	const auto & bus = bus_name_;
	const auto flag = params.find("export_bus_state");
	if (flag != params.end() && flag->second != "true" && flag->second != "false")
	{
		ULOG_ERROR("export_bus_state must be true or false");
		return hardware_interface::CallbackReturn::ERROR;
	}
	export_bus_state_ = flag != params.end() && flag->second == "true";
	it = params.find("endpoint");
	if (it == params.end() || it->second.empty())
	{
		ULOG_ERROR("robot_system: 缺 <param name=\"endpoint\"> (格式由总线解释)");
		return hardware_interface::CallbackReturn::ERROR;
	}
	using namespace unistackbot_bus;
	using hardware_interface::CallbackReturn;
	RawBusSpec raw;
	raw.bus = bus;
	raw.endpoint = params.at("endpoint");
	raw.bus_params = params;
	wait_ready_s_ = 0;
	if (!readNumber(params, "rate_hz", raw.rate_hz) || raw.rate_hz <= 0 || !readNumber(params, "wait_ready_s", wait_ready_s_) || wait_ready_s_ < 0)
	{
		return CallbackReturn::ERROR;
	}
	if (params.count("protocol"))
	{
		raw.protocol = params.at("protocol");
	}
	if (params.count("statemachine"))
	{
		raw.statemachine = params.at("statemachine");
	}
	for (const auto & joint : info_.joints)
	{
		raw.joints.push_back({joint.name, joint.parameters});
		for (const auto & ci : joint.command_interfaces)
		{
			if (ci.name == "stiffness" || ci.name == "damping")
			{
				raw.joints.back().params["dynamic_gains"] = "true";
			}
		}
	}

	std::unordered_set<std::string> names;
	for (const auto & joint : raw.joints)
	{
		names.insert(joint.name);
	}
	for (const auto & sensor : info_.sensors)
	{
		if (sensor.name.empty() || !names.insert(sensor.name).second || (export_bus_state_ && sensor.name == bus_resource_))
		{
			ULOG_ERROR("robot_system: empty or conflicting sensor name '%s'", sensor.name.c_str());
			return CallbackReturn::ERROR;
		}
		RawSensorSpec spec{sensor.name, {}, sensor.parameters};
		for (const auto & iface : sensor.state_interfaces)
		{
			const auto & name = iface.name;
			if (isPeripheralHealthInterface(name))
			{
				continue;
			}
			auto & channels = spec.state_interfaces;
			if (name.empty() || std::find(channels.begin(), channels.end(), name) != channels.end())
			{
				ULOG_ERROR("robot_system: invalid sensor interface %s/%s", sensor.name.c_str(), name.c_str());
				return CallbackReturn::ERROR;
			}
			channels.push_back(name);
		}
		if (spec.state_interfaces.empty())
		{
			ULOG_ERROR("robot_system: sensor '%s' has no data interfaces", sensor.name.c_str());
			return CallbackReturn::ERROR;
		}
		raw.sensors.push_back(std::move(spec));
	}

	for (const auto & gpio : info_.gpios)
	{
		if (gpio.name.empty() || !names.insert(gpio.name).second || (export_bus_state_ && gpio.name == bus_resource_))
		{
			ULOG_ERROR("robot_system: empty or conflicting GPIO name '%s'", gpio.name.c_str());
			return CallbackReturn::ERROR;
		}
		RawGpioSpec spec{gpio.name, {}, {}, gpio.parameters};
		for (const auto & iface : gpio.state_interfaces)
		{
			if (isPeripheralHealthInterface(iface.name))
			{
				continue;
			}
			auto & channels = spec.state_interfaces;
			if (iface.name.empty() || std::find(channels.begin(), channels.end(), iface.name) != channels.end())
			{
				ULOG_ERROR("robot_system: invalid GPIO state interface %s/%s", gpio.name.c_str(), iface.name.c_str());
				return CallbackReturn::ERROR;
			}
			channels.push_back(iface.name);
		}
		for (const auto & iface : gpio.command_interfaces)
		{
			auto & channels = spec.command_interfaces;
			if (iface.name.empty() || isPeripheralHealthInterface(iface.name) || std::find(channels.begin(), channels.end(), iface.name) != channels.end())
			{
				ULOG_ERROR("robot_system: invalid GPIO command interface %s/%s", gpio.name.c_str(), iface.name.c_str());
				return CallbackReturn::ERROR;
			}
			channels.push_back(iface.name);
		}
		if (spec.state_interfaces.empty() && spec.command_interfaces.empty())
		{
			ULOG_ERROR("robot_system: GPIO '%s' has no data interfaces", gpio.name.c_str());
			return CallbackReturn::ERROR;
		}
		raw.gpios.push_back(std::move(spec));
	}

	registerKnownBuses();
	auto configure = findBusConfigurator(bus);
	if (!configure)
	{
		configure = defaultConfigureBus;
	}
	ResolvedBusTopology topology;
	std::string error;
	if (!configure(raw, topology, error))
	{
		ULOG_ERROR("robot_system: %s configuration failed: %s", bus.c_str(), error.c_str());
		return CallbackReturn::ERROR;
	}
	const auto & cfg = topology.config;
	double timeout = cfg.feedback_timeout_s > 0.0 ? 1.5 * std::max(0.5, cfg.feedback_timeout_s) : std::max(0.2, 2.0 * cfg.stale_cycles / cfg.rate_hz);
	if (!readNumber(params, "feedback_timeout_s", timeout) || !(timeout > 0 && timeout * 1e9 < 0x1p64))
	{
		return CallbackReturn::ERROR;
	}
	feedback_timeout_ns_ = std::max<std::uint64_t>(1, static_cast<std::uint64_t>(timeout * 1e9));
	const std::size_t n = cfg.nodes.size();
	last_valid_ns_.assign(n, 0);
	if (!n || topology.physical_names.size() != n || topology.disabled_policy.size() != n || topology.logical_to_physical.size() != raw.joints.size())
	{
		ULOG_ERROR("robot_system: invalid topology dimensions");
		return CallbackReturn::ERROR;
	}
	joint_names_ = std::move(topology.physical_names);
	logical_phys_ = std::move(topology.logical_to_physical);
	disabled_policy_ = std::move(topology.disabled_policy);
	node_ids_.clear();
	for (const auto & node : cfg.nodes)
	{
		node_ids_.push_back(node.id);
	}

	// 权限仅授予逻辑关节，物理库存不能扩大允许集。
	std::vector<std::string> profile_allow;
	std::string profile_name;
	bool profile_authoritative = false;
	const std::string topology_path = (it = params.find("topology_file")) != params.end() ? it->second : "";
	if ((it = params.find("motion_profile_file")) != params.end() && !it->second.empty())
	{
		const std::string pf = it->second;
		try
		{
			const YAML::Node prof = YAML::LoadFile(pf);
			profile_name = prof["profile"] ? prof["profile"].as<std::string>() : "";
			// D2-R2: profile 以**组名**引用 topology 定义的组 (schema profile/1)
			if (!prof["motion_allow"] || !prof["motion_allow"]["groups"])
			{
				ULOG_ERROR("robot_system: profile '%s' 缺 motion_allow.groups——拒启", pf.c_str());
				return hardware_interface::CallbackReturn::ERROR;
			}
			// topology_file 必填 (组定义权威): 缺文件/缺组 = 拒启 (反向校验, 总线启动前)
			if (topology_path.empty())
			{
				ULOG_ERROR("robot_system: 缺 topology_file (profile 组名引用的组定义权威)——拒启");
				return hardware_interface::CallbackReturn::ERROR;
			}
			const YAML::Node topo = YAML::LoadFile(topology_path);
			if (!topo["groups"])
			{
				ULOG_ERROR("robot_system: topology '%s' 缺 groups——拒启", topology_path.c_str());
				return hardware_interface::CallbackReturn::ERROR;
			}
			std::map<std::string, std::vector<std::string>> groups;
			for (const auto & g : topo["groups"])
			{
				std::vector<std::string> js;
				for (const auto & jn : g.second["joints"])
				{
					js.push_back(jn.as<std::string>());
				}
				groups[g.first.as<std::string>()] = js;
			}
			// 展开 profile 引用的组 → 允许集; 未知组名 = 拒启 (反向校验 ①)
			for (const auto & gn : prof["motion_allow"]["groups"])
			{
				const std::string name = gn.as<std::string>();
				const auto itg = groups.find(name);
				if (itg == groups.end())
				{
					ULOG_ERROR("robot_system: profile 引用未知组 '%s' (topology 未定义)——拒启", name.c_str());
					return hardware_interface::CallbackReturn::ERROR;
				}
				for (const auto & jn : itg->second)
				{
					profile_allow.push_back(jn);
				}
			}
			if (profile_allow.empty())
			{
				ULOG_ERROR("robot_system: profile '%s' 允许集为空——拒启", pf.c_str());
				return hardware_interface::CallbackReturn::ERROR;
			}
			profile_authoritative = true;
		}
		catch (const YAML::Exception & e)
		{
			ULOG_ERROR("robot_system: profile/topology '%s' 解析失败 (%s)——拒启", pf.c_str(), e.what());
			return hardware_interface::CallbackReturn::ERROR;
		}
	}

	if (!profile_authoritative)
	{
		if (!params.count("allow_legacy_motion_params") || params.at("allow_legacy_motion_params") != "true")
		{
			ULOG_ERROR("robot_system: 缺 motion_profile_file 且未显式启用 allow_legacy_motion_params");
			return CallbackReturn::ERROR;
		}
		ULOG_WARN("robot_system: 旧 URDF 权限源 (allow_legacy_motion_params=true)");
	}

	logical_names_.clear();
	std::vector<bool> mapped(n, false);
	motion_.assign(n, false);
	anchor_ok_.assign(n, false);
	seeded_.assign(n, false);
	has_cmd_pos_.assign(n, false);
	has_cmd_vel_.assign(n, false);
	has_cmd_eff_.assign(n, false);
	cruise_.assign(n, 0.0);
	has_cmd_kp_.assign(n, false);
	has_cmd_kd_.assign(n, false);
	default_kp_.resize(n);
	default_kd_.resize(n);
	max_kp_.resize(n);
	max_kd_.resize(n);
	for (std::size_t i = 0; i < n; ++i)
	{
		default_kp_[i] = cfg.nodes[i].default_kp;
		default_kd_[i] = cfg.nodes[i].default_kd;
		max_kp_[i] = cfg.nodes[i].max_kp;
		max_kd_[i] = cfg.nodes[i].max_kd;
	}
	std::size_t motion_count = 0;
	for (std::size_t i = 0; i < raw.joints.size(); ++i)
	{
		const auto & joint = raw.joints[i];
		const auto p = logical_phys_[i];
		if (p >= n || mapped[p] || std::find(logical_names_.begin(), logical_names_.end(), joint.name) != logical_names_.end())
		{
			ULOG_ERROR("robot_system: invalid mapping for %s", joint.name.c_str());
			return CallbackReturn::ERROR;
		}
		mapped[p] = true;
		logical_names_.push_back(joint.name);
		for (const auto & channel : info_.joints[i].command_interfaces)
		{
			const auto & name = channel.name;
			if (name == "position" && !has_cmd_pos_[p])
			{
				has_cmd_pos_[p] = true;
			}
			else if (name == "velocity" && !has_cmd_vel_[p])
			{
				has_cmd_vel_[p] = true;
			}
			else if (name == "stiffness" && !has_cmd_kp_[p])
			{
				has_cmd_kp_[p] = true;
			}
			else if (name == "damping" && !has_cmd_kd_[p])
			{
				has_cmd_kd_[p] = true;
			}
			else if (name == "effort" && !has_cmd_eff_[p])
			{
				has_cmd_eff_[p] = true;
			}
			else
			{
				ULOG_ERROR("robot_system: unknown or duplicate command %s/%s", joint.name.c_str(), name.c_str());
				return CallbackReturn::ERROR;
			}
		}
		if (!readNumber(joint.params, "max_velocity", cruise_[p]))
		{
			return CallbackReturn::ERROR;
		}
		if (!parseDisabledPolicy(joint, disabled_policy_[p], error))
		{
			ULOG_ERROR("%s", error.c_str());
			return CallbackReturn::ERROR;
		}
		const bool allowed =
			profile_authoritative ? std::find(profile_allow.begin(), profile_allow.end(), joint.name) != profile_allow.end() : joint.params.count("motion") && joint.params.at("motion") == "true";
		motion_[p] = allowed && !info_.joints[i].command_interfaces.empty();
		if (motion_[p] && ((has_cmd_kp_[p] && !(max_kp_[p] > 0)) || (has_cmd_kd_[p] && !(max_kd_[p] > 0))))
		{
			ULOG_ERROR("%s: dynamic gains require positive limits", joint.name.c_str());
			return CallbackReturn::ERROR;
		}
		if (motion_[p])
		{
			++motion_count;
		}
	}
	for (const auto & name : profile_allow)
	{
		if (std::find(logical_names_.begin(), logical_names_.end(), name) == logical_names_.end())
		{
			ULOG_ERROR("robot_system: 允许集关节 '%s' 不在 URDF ros2_control 声明中", name.c_str());
			return CallbackReturn::ERROR;
		}
	}
	cmd_pos_.assign(n, 0.0);
	cmd_vel_.assign(n, 0.0);
	cmd_eff_.assign(n, 0.0);
	cmd_kp_ = default_kp_;
	cmd_kd_ = default_kd_;
	state_pos_.assign(n, 0.0);
	state_vel_.assign(n, 0.0);
	state_eff_.assign(n, 0.0);
	cmd_tx_.assign(n, unistackbot_protocol::NodeCommand{});
	snap_.assign(n, NodeSnapshot{});
	sensors_ = std::move(raw.sensors);
	sensor_last_valid_ns_.assign(sensors_.size(), 0);
	sensor_snap_.assign(sensors_.size(), SensorSnapshot{});
	sensor_values_.resize(sensors_.size());
	sensor_valid_.assign(sensors_.size(), 0.0);
	sensor_stamp_.assign(sensors_.size(), {});
	for (std::size_t k = 0; k < sensors_.size(); ++k)
	{
		const std::size_t width = sensors_[k].state_interfaces.size();
		sensor_snap_[k].values.assign(width, 0.0);
		sensor_values_[k].assign(width, 0.0);
	}
	gpios_ = std::move(raw.gpios);
	gpio_snap_.assign(gpios_.size(), GpioSnapshot{});
	gpio_cmd_.assign(gpios_.size(), GpioCommand{});
	gpio_state_values_.resize(gpios_.size());
	gpio_cmd_values_.resize(gpios_.size());
	gpio_last_finite_cmd_.resize(gpios_.size());
	gpio_valid_.assign(gpios_.size(), 0.0);
	gpio_stamp_.assign(gpios_.size(), {});
	gpio_last_valid_ns_.assign(gpios_.size(), 0);
	for (std::size_t index = 0; index < gpios_.size(); ++index)
	{
		const auto read_width = gpios_[index].state_interfaces.size();
		const auto write_width = gpios_[index].command_interfaces.size();
		gpio_snap_[index].values.assign(read_width, 0.0);
		gpio_state_values_[index].assign(read_width, 0.0);
		gpio_cmd_[index].values.assign(write_width, 0.0);
		gpio_cmd_values_[index].assign(write_width, 0.0);
		gpio_last_finite_cmd_[index].assign(write_width, 0.0);
	}

	valid_.assign(n, 0.0);
	stamp_.assign(n, {});
	master_ = unistackbot_bus::createMaster(bus);
	if (!master_)
	{
		ULOG_ERROR("robot_system: createMaster('%s') 失败 (未注册的总线名)", bus.c_str());
		return hardware_interface::CallbackReturn::ERROR;
	}
	external_driven_ = cfg.execution_mode == unistackbot_bus::MasterExecutionMode::kExternalDriven;
	io_budget_ns_ = cfg.io_budget_ns;
	if (external_driven_)
	{
		stop_tx_.assign(n, {});
	}
	if (!master_->start(cfg))
	{
		ULOG_ERROR("robot_system: 总线 '%s' start 拒绝 (endpoint=%s, %zu 节点)", bus.c_str(), cfg.endpoint.c_str(), n);
		master_.reset();
		return hardware_interface::CallbackReturn::ERROR;
	}
	if (profile_authoritative)
	{
		// D2 装配证据行: 允许集逐名 (可追溯; 数量≠覆盖证明)
		ULOG_INFO("robot_system: profile '%s' 权威, 允许集 (%zu 轴)", profile_name.c_str(), motion_count);
		for (std::size_t i = 0; i < joint_names_.size(); ++i)
		{
			if (motion_[i])
			{
				ULOG_INFO("robot_system: 允许运动 %s", joint_names_[i].c_str());
			}
		}
	}
	ULOG_INFO("robot_system: 总线 '%s' 启动 (%zu 节点, 运动权限 %zu 轴, %s @%.0fHz)", bus.c_str(), n, motion_count, cfg.endpoint.c_str(), cfg.rate_hz);
	return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotSystem::on_configure(const rclcpp_lifecycle::State &)
{
	bus_state_value_ = 0.0;
	bus_sequence_ = 0;
	bus_seq_ = {};
	bus_health_severity_ = 0;
	bus_health_category_ = 0;
	bus_health_raw_code_ = 0;
	bus_health_error_count_ = {};
	bus_stop_latched_ = 0;
	gpio_cmd_errors_ = 0;
	std::fill(gpio_valid_.begin(), gpio_valid_.end(), 0.0);
	std::fill(gpio_stamp_.begin(), gpio_stamp_.end(), unistackbot_common::SplitUint64{});
	std::fill(gpio_last_valid_ns_.begin(), gpio_last_valid_ns_.end(), 0);
	for (std::size_t index = 0; index < gpios_.size(); ++index)
	{
		auto & sample = gpio_snap_[index];
		sample.valid = false;
		sample.stamp_ns = 0;
		sample.sequence = 0;
		for (auto * values : {&sample.values, &gpio_state_values_[index], &gpio_cmd_[index].values, &gpio_cmd_values_[index], &gpio_last_finite_cmd_[index]})
		{
			std::fill(values->begin(), values->end(), 0.0);
		}
	}
	std::fill(last_valid_ns_.begin(), last_valid_ns_.end(), 0);
	std::fill(sensor_last_valid_ns_.begin(), sensor_last_valid_ns_.end(), 0);
	for (auto & row : sensor_values_)
	{
		std::fill(row.begin(), row.end(), 0.0);
	}
	std::fill(sensor_valid_.begin(), sensor_valid_.end(), 0.0);
	std::fill(sensor_stamp_.begin(), sensor_stamp_.end(), unistackbot_common::SplitUint64{});
	std::fill(stamp_.begin(), stamp_.end(), unistackbot_common::SplitUint64{});
	// A批 R1: 重新 configure 清旧锚点/播种授权——首份有效快照重新播种前不发任何目标
	for (auto * values : {&cmd_pos_, &cmd_vel_, &cmd_eff_, &state_pos_, &state_vel_, &state_eff_, &valid_})
	{
		std::fill(values->begin(), values->end(), 0.0);
	}
	std::copy(default_kp_.begin(), default_kp_.end(), cmd_kp_.begin());
	std::copy(default_kd_.begin(), default_kd_.end(), cmd_kd_.begin());
	std::fill(anchor_ok_.begin(), anchor_ok_.end(), false);
	std::fill(seeded_.begin(), seeded_.end(), false);
	return hardware_interface::CallbackReturn::SUCCESS;
}

namespace
{
constexpr unsigned kExternalIoOpen = 1;
constexpr unsigned kExternalIoInFlight = 2;
static_assert(std::atomic<unsigned>::is_always_lock_free);

std::uint64_t monotonicNs()
{
	return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
}

// CM never waits for lifecycle I/O. Deactivate closes admission, then drains the one in-flight call.
class ExternalIoScope
{
public:
	explicit ExternalIoScope(std::atomic<unsigned> * state) : state_(state)
	{
		if (state_)
		{
			unsigned expected = kExternalIoOpen;
			admitted_ = state_->compare_exchange_strong(expected, kExternalIoOpen | kExternalIoInFlight, std::memory_order_acquire, std::memory_order_relaxed);
		}
	}

	~ExternalIoScope()
	{
		if (state_ && admitted_)
		{
			state_->fetch_and(~kExternalIoInFlight, std::memory_order_release);
		}
	}

	[[nodiscard]] bool admitted() const
	{
		return admitted_;
	}

private:
	std::atomic<unsigned> * state_;
	bool admitted_ = true;
};
} // namespace

hardware_interface::CallbackReturn RobotSystem::on_activate(const rclcpp_lifecycle::State &)
{
	activation_snapshot_pending_ = false;
	last_read_ns_ = io_max_ns_ = io_overruns_ = 0;
	// 激活 = 走总线接口 (2026-11-02 用户纠偏): 等就绪用 state() (总线状态机持有 kNeverSeen
	// → 首帧语义, 不自写探测循环), 使能走 enable() 意图 (协议语义住安全机)。
	// wait_ready_s > 0 时: 等 state() 离开 kUnknown (首帧已喂状态机) → 逐节点发使能意图。
	// 超时 = 板未上电/endpoint 不通, 拒激活 (诚实失败, 重试即活)。0 = 不等 (kinematic)。
	if (wait_ready_s_ > 0.0 && master_)
	{
		ULOG_INFO("robot_system: 等总线就绪 (上限 %.1fs)...", wait_ready_s_);
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait_ready_s_);
		while (std::chrono::steady_clock::now() < deadline)
		{
			if (external_driven_)
			{
				master_->syncWrite(stop_tx_);
				activation_snapshot_pending_ = master_->syncRead(snap_) || activation_snapshot_pending_;
			}
			if (master_->state() != unistackbot_statemachine::NeutralState::kUnknown)
			{
				break;
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(external_driven_ ? 2 : 5));
		}
		if (master_->state() == unistackbot_statemachine::NeutralState::kUnknown)
		{
			ULOG_ERROR("robot_system: %.1fs 内总线未就绪 (板未上电/endpoint 不通), 拒激活", wait_ready_s_);
			return hardware_interface::CallbackReturn::ERROR;
		}
		for (const auto id : node_ids_)
		{
			master_->enable(id); // 意图请求: 安全机守卫 (READY 才受), 泵下一拍发协议使能帧
		}
		ULOG_INFO("robot_system: 总线就绪, %zu 节点使能意图已发, 激活", joint_names_.size());
	}
	else
	{
		ULOG_INFO("robot_system: 激活");
	}
	if (external_driven_)
	{
		external_io_state_.store(kExternalIoOpen, std::memory_order_release);
	}
	return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
	if (external_driven_)
	{
		external_io_state_.fetch_and(~kExternalIoOpen, std::memory_order_acq_rel);
		while ((external_io_state_.load(std::memory_order_acquire) & kExternalIoInFlight) != 0)
		{
			std::this_thread::sleep_for(std::chrono::microseconds(50));
		}
	}
	if (gain_errors_)
	{
		ULOG_ERROR("rejected %llu invalid gain commands", static_cast<unsigned long long>(gain_errors_));
		gain_errors_ = 0;
	}
	if (gpio_cmd_errors_)
	{
		ULOG_ERROR("rejected %llu non-finite GPIO commands", static_cast<unsigned long long>(gpio_cmd_errors_));
		gpio_cmd_errors_ = 0;
	}
	// 断使能意图 (与 on_activate 的 enable 对称; MasterBase 契约: 泵经安全机守卫下一拍发协议
	// 断能帧)。语义警示: 断能 = 无保持力, 无刹车关节会掉——
	// ros2_control deactivate 本义即"停止控制", 这是正确的安全默认。
	if (master_)
	{
		const auto t = master_->timingStats();
		ULOG_INFO(
			"bus_timing bus=%s tx_cycles=%llu period_p99_us=%.3f jitter_max_us=%.3f "
			"cmd_wait_count=%llu cmd_wait_mean_us=%.3f cmd_wait_p99_us=%.3f cmd_wait_max_us=%.3f "
			"repeated_cmd_cycles=%llu skipped_cycles=%llu period_target_ns=%llu",
			bus_name_.c_str(), static_cast<unsigned long long>(t.tx_cycles), t.period_p99_ns / 1e3, t.jitter_max_ns / 1e3, static_cast<unsigned long long>(t.cmd_wait_count), t.cmd_wait_mean_ns / 1e3,
			t.cmd_wait_p99_ns / 1e3, t.cmd_wait_max_ns / 1e3, static_cast<unsigned long long>(t.repeated_cmd_cycles), static_cast<unsigned long long>(t.skipped_cycles),
			static_cast<unsigned long long>(t.period_target_ns));
		const auto health = master_->busHealth();
		ULOG_INFO(
			"bus_health bus=%s resource=%s severity=%u category=%u raw_code=%u error_count=%llu last_error_ns=%llu stop_latched=%u", bus_name_.c_str(), bus_resource_.c_str(),
			static_cast<unsigned>(health.severity), static_cast<unsigned>(health.category), static_cast<unsigned>(health.raw_code), static_cast<unsigned long long>(health.error_count),
			static_cast<unsigned long long>(health.last_error_ns), health.stop_latched ? 1u : 0u);
		for (const auto id : node_ids_)
		{
			master_->disable(id);
		}
		if (external_driven_)
		{
			master_->syncWrite(stop_tx_);
			ULOG_INFO(
				"bus_io_stats bus=%s mode=external_driven io_budget_us=%.1f io_max_us=%.1f io_overruns=%llu", bus_name_.c_str(), io_budget_ns_ / 1e3, io_max_ns_ / 1e3,
				static_cast<unsigned long long>(io_overruns_));
		}
	}
	ULOG_INFO("robot_system: 去激活 (%zu 节点断使能意图已发)", joint_names_.size());
	unistackbot_common::ulog_flush();
	return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RobotSystem::export_state_interfaces()
{
	// D3-B: 导出面 = 逻辑关节 (URDF 声明序); 缺省模式 logical_phys_ = 恒等, 与旧版一致。
	// 指针定址到物理槽位存储 (反馈随物理帧走, 逻辑装配只决定公开面)。
	std::vector<hardware_interface::StateInterface> interfaces;
	for (std::size_t i = 0; i < logical_names_.size(); ++i)
	{
		const std::size_t p = logical_phys_[i];
		interfaces.emplace_back(logical_names_[i], "position", &state_pos_[p]);
		interfaces.emplace_back(logical_names_[i], "velocity", &state_vel_[p]);
		interfaces.emplace_back(logical_names_[i], "effort", &state_eff_[p]);
		// D2 反馈健康接缝: valid 伴生状态接口 (1=最新合格反馈, 0=失鲜/未发布;
		// 数值旧值保留不冒充; JSB/EEB 消费为后续批)
		interfaces.emplace_back(logical_names_[i], "feedback_valid", &valid_[p]);
		interfaces.emplace_back(logical_names_[i], "feedback_stamp_hi", &stamp_[p].hi);
		interfaces.emplace_back(logical_names_[i], "feedback_stamp_lo", &stamp_[p].lo);
	}
	if (export_bus_state_)
	{
		interfaces.emplace_back(bus_resource_, "bus_state", &bus_state_value_);
		interfaces.emplace_back(bus_resource_, "bus_clock_domain", &bus_clock_domain_);
		interfaces.emplace_back(bus_resource_, "bus_feedback_seq_hi", &bus_seq_.hi);
		interfaces.emplace_back(bus_resource_, "bus_feedback_seq_lo", &bus_seq_.lo);
		interfaces.emplace_back(bus_resource_, "bus_health_severity", &bus_health_severity_);
		interfaces.emplace_back(bus_resource_, "bus_health_category", &bus_health_category_);
		interfaces.emplace_back(bus_resource_, "bus_health_raw_code", &bus_health_raw_code_);
		interfaces.emplace_back(bus_resource_, "bus_health_error_count_hi", &bus_health_error_count_.hi);
		interfaces.emplace_back(bus_resource_, "bus_health_error_count_lo", &bus_health_error_count_.lo);
		interfaces.emplace_back(bus_resource_, "bus_stop_latched", &bus_stop_latched_);
	}
	for (std::size_t k = 0; k < sensors_.size(); ++k)
	{
		const auto & sensor = sensors_[k];
		for (std::size_t m = 0; m < sensor.state_interfaces.size(); ++m)
		{
			interfaces.emplace_back(sensor.name, sensor.state_interfaces[m], &sensor_values_[k][m]);
		}
		interfaces.emplace_back(sensor.name, "feedback_valid", &sensor_valid_[k]);
		interfaces.emplace_back(sensor.name, "feedback_stamp_hi", &sensor_stamp_[k].hi);
		interfaces.emplace_back(sensor.name, "feedback_stamp_lo", &sensor_stamp_[k].lo);
	}
	for (std::size_t index = 0; index < gpios_.size(); ++index)
	{
		const auto & gpio = gpios_[index];
		if (gpio.state_interfaces.empty())
		{
			continue;
		}
		for (std::size_t channel = 0; channel < gpio.state_interfaces.size(); ++channel)
		{
			interfaces.emplace_back(gpio.name, gpio.state_interfaces[channel], &gpio_state_values_[index][channel]);
		}
		interfaces.emplace_back(gpio.name, "feedback_valid", &gpio_valid_[index]);
		interfaces.emplace_back(gpio.name, "feedback_stamp_hi", &gpio_stamp_[index].hi);
		interfaces.emplace_back(gpio.name, "feedback_stamp_lo", &gpio_stamp_[index].lo);
	}
	return interfaces;
}

std::vector<hardware_interface::CommandInterface> RobotSystem::export_command_interfaces()
{
	// 命令面 = 逻辑关节声明了 command_interface 且有运动权限 (state-only 轮系不导出;
	// motion 裁剪在 write() 门控——接口存在 ≠ 可运动)。
	// D3-B: 逻辑序遍历, 指针定址物理槽位; 缺省模式与旧版逐位一致。
	std::vector<hardware_interface::CommandInterface> interfaces;
	for (std::size_t i = 0; i < logical_names_.size() && i < info_.joints.size(); ++i)
	{
		const std::size_t physical_index = logical_phys_[i];
		if (!motion_[physical_index])
		{
			continue;
		}
		for (const auto & channel : info_.joints[i].command_interfaces)
		{
			double * value;
			if (channel.name == "position")
			{
				value = &cmd_pos_[physical_index];
			}
			else if (channel.name == "velocity")
			{
				value = &cmd_vel_[physical_index];
			}
			else if (channel.name == "stiffness")
			{
				value = &cmd_kp_[physical_index];
			}
			else if (channel.name == "damping")
			{
				value = &cmd_kd_[physical_index];
			}
			else
			{
				value = &cmd_eff_[physical_index];
			}
			interfaces.emplace_back(logical_names_[i], channel.name, value);
		}
	}
	for (std::size_t index = 0; index < gpios_.size(); ++index)
	{
		const auto & gpio = gpios_[index];
		for (std::size_t channel = 0; channel < gpio.command_interfaces.size(); ++channel)
		{
			interfaces.emplace_back(gpio.name, gpio.command_interfaces[channel], &gpio_cmd_values_[index][channel]);
		}
	}
	return interfaces;
}

hardware_interface::return_type RobotSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
	ExternalIoScope external_io(external_driven_ ? &external_io_state_ : nullptr);
	if (!external_io.admitted())
	{
		return hardware_interface::return_type::OK;
	}
	bool external_snapshot = false;
	if (external_driven_)
	{
		const auto start = monotonicNs();
		external_snapshot = master_->syncRead(snap_);
		last_read_ns_ = monotonicNs() - start;
		external_snapshot = external_snapshot || activation_snapshot_pending_;
		activation_snapshot_pending_ = false;
	}
	// The master may change state even when no new joint snapshot arrives.
	const std::uint64_t now = static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
	if (export_bus_state_ && master_)
	{
		bus_state_value_ = static_cast<double>(master_->state());
		const auto health = master_->busHealth();
		bus_health_severity_ = static_cast<double>(health.severity);
		bus_health_category_ = static_cast<double>(health.category);
		bus_health_raw_code_ = health.raw_code;
		bus_health_error_count_ = unistackbot_common::encodeUint64(health.error_count);
		bus_stop_latched_ = health.stop_latched ? 1.0 : 0.0;
	}
	// Sensor updates can arrive between joint snapshots.
	if (master_ && !sensors_.empty() && master_->takeSensors(sensor_snap_))
	{
		for (std::size_t k = 0; k < sensors_.size(); ++k)
		{
			if (k >= sensor_snap_.size() || !sensor_snap_[k].valid || sensor_snap_[k].values.size() != sensor_values_[k].size())
			{
				sensor_valid_[k] = 0.0;
				continue;
			}
			const auto & sample = sensor_snap_[k];
			std::copy(sample.values.begin(), sample.values.end(), sensor_values_[k].begin());
			sensor_stamp_[k] = unistackbot_common::encodeUint64(sample.stamp_ns);
			sensor_last_valid_ns_[k] = now;
			sensor_valid_[k] = 1.0;
		}
	}
	if (master_ && !gpios_.empty() && master_->takeGpio(gpio_snap_))
	{
		for (std::size_t index = 0; index < gpios_.size(); ++index)
		{
			auto & values = gpio_state_values_[index];
			if (values.empty())
			{
				continue;
			}
			if (index >= gpio_snap_.size() || !gpio_snap_[index].valid || gpio_snap_[index].values.size() != values.size())
			{
				gpio_valid_[index] = 0.0;
				continue;
			}
			const auto & sample = gpio_snap_[index];
			std::copy(sample.values.begin(), sample.values.end(), values.begin());
			gpio_stamp_[index] = unistackbot_common::encodeUint64(sample.stamp_ns);
			gpio_last_valid_ns_[index] = now;
			gpio_valid_[index] = 1.0;
		}
	}
	if (master_ && (external_driven_ ? external_snapshot : master_->takeState(snap_)))
	{
		for (std::size_t i = 0; i < joint_names_.size() && i < snap_.size(); ++i)
		{
			// 反馈新鲜度 (A批 R2): valid=false (从未见过合格反馈/失鲜撤销) 时不采——
			// 历史数值保留供诊断, 不冒充当前观测
			if (export_bus_state_ && snap_[i].sequence > bus_sequence_)
			{
				bus_sequence_ = snap_[i].sequence;
				bus_seq_ = unistackbot_common::encodeUint64(bus_sequence_);
			}
			if (!snap_[i].valid)
			{
				valid_[i] = 0.0; // D2 反馈健康接缝: 失鲜/未发布 → 伴生接口显式 0 (旧值不冒充)
				continue;
			}
			last_valid_ns_[i] = now;
			valid_[i] = 1.0;
			stamp_[i] = unistackbot_common::encodeUint64(snap_[i].stamp_ns);
			state_pos_[i] = snap_[i].feedback.position;
			state_vel_[i] = snap_[i].feedback.speed;
			state_eff_[i] = snap_[i].feedback.tau;
			anchor_ok_[i] = true;
			// A批 R1: 首份有效快照播种命令锚点 = 实测位——控制器接管前, write() 发的
			// 是"保持当前位"而非默认零目标 (非零初始姿态/腰高不回零; 重 configure 后重播)
			if (!seeded_[i])
			{
				if (has_cmd_pos_[i])
				{
					cmd_pos_[i] = state_pos_[i];
				}
				cmd_vel_[i] = 0.0;
				cmd_eff_[i] = 0.0;
				seeded_[i] = true;
			}
		}
	}
	// Independent of the pump's source clock, including cycles without a publication.
	bool any_fresh = false;
	bool timed_out = false;
	for (std::size_t i = 0; i < valid_.size(); ++i)
	{
		if (last_valid_ns_[i] && now - last_valid_ns_[i] >= feedback_timeout_ns_)
		{
			valid_[i] = 0;
			timed_out = true;
		}
		any_fresh |= valid_[i] > 0.5;
	}
	for (std::size_t k = 0; k < sensor_valid_.size(); ++k)
	{
		if (sensor_last_valid_ns_[k] && now - sensor_last_valid_ns_[k] >= feedback_timeout_ns_)
		{
			sensor_valid_[k] = 0;
		}
	}
	for (std::size_t index = 0; index < gpio_valid_.size(); ++index)
	{
		if (gpio_last_valid_ns_[index] && now - gpio_last_valid_ns_[index] >= feedback_timeout_ns_)
		{
			gpio_valid_[index] = 0.0;
		}
	}
	if (export_bus_state_ && timed_out && !any_fresh && bus_state_value_ != static_cast<double>(unistackbot_statemachine::NeutralState::kFault))
	{
		bus_state_value_ = static_cast<double>(unistackbot_statemachine::NeutralState::kUnknown);
	}
	return hardware_interface::return_type::OK;
}

hardware_interface::return_type RobotSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
	ExternalIoScope external_io(external_driven_ ? &external_io_state_ : nullptr);
	if (!external_io.admitted())
	{
		return hardware_interface::return_type::OK;
	}
	if (!master_)
	{
		return hardware_interface::return_type::ERROR;
	}
	for (std::size_t i = 0; i < cmd_tx_.size(); ++i)
	{
		auto & cmd = cmd_tx_[i];
		cmd = {}; // 默认 kStop，清除全部载荷。
		if (motion_[i])
		{
			cmd.mode = unistackbot_protocol::NodeMode::kRun;
			if (has_cmd_pos_[i])
			{
				cmd.position = cmd_pos_[i];
			}
			else
			{
				if (anchor_ok_[i])
				{
					cmd.position = state_pos_[i];
				}
				else
				{
					cmd.position = 0.0;
				}
			}
			cmd.speed = has_cmd_vel_[i] ? cmd_vel_[i] : cruise_[i];
			cmd.tau = has_cmd_eff_[i] ? cmd_eff_[i] : 0.0;
			cmd.kp = cmd_kp_[i];
			cmd.kd = cmd_kd_[i];
			if ((has_cmd_kp_[i] && !(cmd.kp >= 0 && cmd.kp <= max_kp_[i])) || (has_cmd_kd_[i] && !(cmd.kd >= 0 && cmd.kd <= max_kd_[i])))
			{
				cmd.position = anchor_ok_[i] ? state_pos_[i] : 0.0;
				cmd.speed = cmd.tau = 0;
				cmd.kp = default_kp_[i];
				cmd.kd = default_kd_[i];
				++gain_errors_;
				ULOG_ERROR_THROTTLE_MS(1000, "invalid gain on axis %zu: holding measured position", i);
			}
		}
		else if (disabled_policy_[i] == unistackbot_bus::DisabledHoldPolicy::kHoldPosition && anchor_ok_[i])
		{
			cmd.mode = unistackbot_protocol::NodeMode::kRun;
			cmd.position = state_pos_[i];
			cmd.kp = default_kp_[i];
			cmd.kd = default_kd_[i];
		}
	}
	if (external_driven_)
	{
		const auto start = monotonicNs();
		master_->syncWrite(cmd_tx_);
		const auto cycle_io_ns = last_read_ns_ + (monotonicNs() - start);
		io_max_ns_ = std::max(io_max_ns_, cycle_io_ns);
		if (io_budget_ns_ != 0 && cycle_io_ns > io_budget_ns_)
		{
			++io_overruns_;
			ULOG_WARN_THROTTLE_MS(1000, "bus=%s external_driven I/O budget exceeded: %.1f us > %.1f us", bus_name_.c_str(), cycle_io_ns / 1e3, io_budget_ns_ / 1e3);
		}
		last_read_ns_ = 0;
	}
	else
	{
		master_->publishCommand(cmd_tx_);
	}
	if (!gpios_.empty())
	{
		for (std::size_t index = 0; index < gpios_.size(); ++index)
		{
			const auto & values = gpio_cmd_values_[index];
			for (std::size_t channel = 0; channel < values.size(); ++channel)
			{
				auto & last_finite = gpio_last_finite_cmd_[index][channel];
				if (std::isfinite(values[channel]))
				{
					last_finite = values[channel];
				}
				else
				{
					++gpio_cmd_errors_;
					ULOG_ERROR_THROTTLE_MS(1000, "non-finite GPIO command on %s/%s: holding last finite value", gpios_[index].name.c_str(), gpios_[index].command_interfaces[channel].c_str());
				}
				gpio_cmd_[index].values[channel] = last_finite;
			}
		}
		master_->publishGpio(gpio_cmd_);
	}
	return hardware_interface::return_type::OK;
}

} // namespace unistackbot_robot_system

PLUGINLIB_EXPORT_CLASS(unistackbot_robot_system::RobotSystem, hardware_interface::SystemInterface)
