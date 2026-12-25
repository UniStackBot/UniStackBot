#ifndef UNISTACKBOT_ROBOT_SYSTEM__ROBOT_SYSTEM_HPP_
#define UNISTACKBOT_ROBOT_SYSTEM__ROBOT_SYSTEM_HPP_
/*
 * RobotSystem —— 通用总线 SystemInterface 适配器 (2026-11-02 组合根, 独立包 robot_system):
 * "全工程唯一碰 ROS 的总线路径" (master_base.hpp 契约) 的**单数**实现——一条代码服务
 * 所有 MasterBase 总线, 总线差异全部住配置与总线包。
 *
 * 组合根模式: bringup 知道所有部件——本类的 registerKnownBuses() 链接各总线包的
 * 工厂注册 (加总线 = 加一行); 总线包保持零 ROS 纯骨架, 不反向依赖 bringup。
 *
 * URDF <param> (机型侧声明, 适配器零机型知识):
 *   bus          (必填) 总线名 = createMaster 工厂 key (udp | serial | canfd | ...)
 *   endpoint     (必填) 总线端点, 格式由总线解释 (串口=路径 / CAN=接口名 / UDP=ip:port[:bind])
 *   rate_hz      总线拍频 (默认 500)
 *   protocol     段级协议名 (默认空 → 主站自行校验; 节点级可覆写)
 *   statemachine 段级状态机名 (同上)
 *   motion_profile_file + topology_file 控制运动权限，旧配方须显式选择回退。
 *   命令通道按逻辑关节声明序导出，存储与写入按物理节点序。
 *   disabled_policy 选择 stop 或 hold_position，未指定时采用装配器策略。
 */
#include "time_codec/stamp_codec.hpp"
#include "unistackbot_bus/master_base.hpp"

#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace unistackbot_robot_system
{

class RobotSystem : public hardware_interface::SystemInterface
{
public:
	RCLCPP_SHARED_PTR_DEFINITIONS(RobotSystem)

	[[nodiscard]] hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
	[[nodiscard]] hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
	[[nodiscard]] hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
	[[nodiscard]] hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

	[[nodiscard]] std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
	[[nodiscard]] std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

	[[nodiscard]] hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
	[[nodiscard]] hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

	// 组合根: 链接全部已知总线的工厂注册 (加总线 = 加一行; 本地节点 cpp 内实现)
	static void registerKnownBuses();

private:
	std::unique_ptr<unistackbot_bus::MasterBase> master_;
	std::vector<unistackbot_bus::NodeSnapshot> snap_;
	std::vector<unistackbot_bus::RawSensorSpec> sensors_;
	std::vector<unistackbot_bus::SensorSnapshot> sensor_snap_;
	std::vector<std::vector<double>> sensor_values_;
	std::vector<double> sensor_valid_;
	std::vector<unistackbot_common::SplitUint64> sensor_stamp_;
	std::vector<unistackbot_bus::RawGpioSpec> gpios_;
	std::vector<unistackbot_bus::GpioSnapshot> gpio_snap_;
	std::vector<unistackbot_bus::GpioCommand> gpio_cmd_;
	std::vector<std::vector<double>> gpio_state_values_;
	std::vector<std::vector<double>> gpio_cmd_values_;
	std::vector<std::vector<double>> gpio_last_finite_cmd_;
	std::vector<double> gpio_valid_;
	std::vector<unistackbot_common::SplitUint64> gpio_stamp_;
	std::vector<std::uint64_t> gpio_last_valid_ns_;
	std::uint64_t gpio_cmd_errors_{0};
	std::string bus_name_;
	std::string bus_resource_;
	bool export_bus_state_{false};
	double bus_state_value_{0.0};
	double bus_clock_domain_{0.0}; // ClockDomain::kMonotonic
	std::uint64_t bus_sequence_{0};
	unistackbot_common::SplitUint64 bus_seq_;
	double bus_health_severity_{0.0};
	double bus_health_category_{0.0};
	double bus_health_raw_code_{0.0};
	unistackbot_common::SplitUint64 bus_health_error_count_{};
	double bus_stop_latched_{0.0};
	double wait_ready_s_{0.0}; // >0: on_activate 等总线 state() 离开 kUnknown + 发使能意图; 0=不等
	std::vector<unistackbot_protocol::NodeCommand> cmd_tx_;
	std::vector<unistackbot_protocol::NodeCommand> stop_tx_;
	std::atomic<unsigned> external_io_state_{0};
	bool external_driven_ = false;
	bool activation_snapshot_pending_ = false;
	std::uint64_t io_budget_ns_ = 0;
	std::uint64_t last_read_ns_ = 0;
	std::uint64_t io_overruns_ = 0;
	std::uint64_t io_max_ns_ = 0;
	std::vector<double> cmd_pos_;
	std::vector<double> cmd_vel_;
	std::vector<double> cmd_eff_;
	std::vector<bool> has_cmd_pos_;
	std::vector<bool> has_cmd_vel_;
	std::vector<bool> has_cmd_eff_;
	std::vector<bool> has_cmd_kp_;
	std::vector<bool> has_cmd_kd_;
	std::vector<double> default_kp_;
	std::vector<double> default_kd_;
	std::vector<double> cmd_kp_;
	std::vector<double> cmd_kd_;
	std::vector<double> max_kp_;
	std::vector<double> max_kd_;
	struct GainLog
	{
		GainLog();
		~GainLog();
	};
	std::unique_ptr<GainLog> gain_log_;
	std::uint64_t gain_errors_{};
	std::vector<std::uint8_t> node_ids_;
	std::vector<double> state_pos_;
	std::vector<double> state_vel_;
	std::vector<double> state_eff_;
	std::vector<double> valid_;
	std::vector<std::uint64_t> last_valid_ns_;
	std::vector<std::uint64_t> sensor_last_valid_ns_;
	std::uint64_t feedback_timeout_ns_ = 0;
	std::vector<unistackbot_common::SplitUint64> stamp_;
	std::vector<std::string> joint_names_;
	std::vector<std::string> logical_names_;
	std::vector<std::size_t> logical_phys_;
	std::vector<bool> motion_;    // 运动权限 (URDF param; 缺省 false 安全缺省)
	std::vector<bool> anchor_ok_; // 已见首帧反馈 (实测位锚定可用; 禁"未知零值当目标")
	std::vector<bool> seeded_;    // A批 R1: 首份有效快照已播种命令锚点 (=实测位)
	std::vector<unistackbot_bus::DisabledHoldPolicy> disabled_policy_;
	std::vector<double> cruise_; // 无速度通道时使用 max_velocity
};

} // namespace unistackbot_robot_system
#endif // UNISTACKBOT_ROBOT_SYSTEM__ROBOT_SYSTEM_HPP_
