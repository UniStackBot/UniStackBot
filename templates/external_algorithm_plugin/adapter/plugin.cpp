#include <chrono>
#include <cstring>
#include <string>
#include <vector>
#include <pluginlib/class_list_macros.hpp>
#include <yaml-cpp/yaml.h>
#include "unistackbot_algorithm/control/algorithm.hpp"
#include "servo.hpp"

namespace example {
using namespace unistackbot_algorithm;

class Adapter final : public ControlAlgorithm {
  struct Axis {
    std::string name;
    size_t row;
    Servo servo;
  };
  std::vector<Axis> axes_;
  double period_{};
  bool holding_{true};
  uint64_t epoch_{}, sequence_{};

  bool valid(const ObservationView &obs) const {
    if (!obs.anchor_valid || !obs.fields.data) return false;
    for (const auto &axis : axes_) {
      if (axis.row >= obs.fields.count) return false;
      const auto &field = obs.fields[axis.row];
      if (!field.valid || !axis.servo.accepts(field.value)) return false;
    }
    return true;
  }

public:
  ConfigureResult configure(const AlgorithmConfig &cfg) override {
    ConfigureResult result{};
    result.code = Status::kInvalid;
    const auto names = cfg.command_resources;
    const auto masks = cfg.command_channel_masks;
    const auto rows = cfg.observation_bindings;
    if (cfg.abi_version != kAlgorithmAbiVersion || !names.count || !names.data ||
        !rows.data || !masks.data || masks.count != names.count ||
        !std::isfinite(cfg.dt_s) || cfg.dt_s <= 0) return result;
    axes_.clear();
    period_ = cfg.dt_s;
    try {
      const auto joints = YAML::LoadFile(cfg.private_config_path)["joints"];
      for (size_t i = 0; i < names.count; ++i) {
        if (masks[i] != kChannelMaskPosition) return result;
        size_t row = 0;
        while (row < rows.count && (rows[row].kind != FieldKind::kPosition ||
               std::strcmp(names[i], rows[row].resource))) ++row;
        if (row == rows.count) return result;
        const auto p = joints[std::string(names[i])];
        Servo servo{p["min"].as<double>(), p["max"].as<double>(), p["speed"].as<double>()};
        if (!std::isfinite(servo.upper - servo.lower) || servo.upper <= servo.lower ||
            !std::isfinite(servo.speed) || servo.speed <= 0) return result;
        axes_.push_back({names[i], row, servo});
      }
    } catch (const YAML::Exception &) { return result; }
    auto &caps = result.capabilities;
    caps.semantic_version = kAlgorithmAbiVersion;
    caps.rt_safe = caps.produces_reference_sequence = true;
    for (auto cmd : {CommandType::kJointServo, CommandType::kStop, CommandType::kResume})
      caps.supports[static_cast<size_t>(cmd)] = true;
    result.code = Status::kOk;
    return result;
  }

  ActivateResult activate(const ObservationView &obs) override {
    if (!valid(obs)) return {Status::kInvalid, {}, false};
    for (auto &axis : axes_) axis.servo.anchor(obs.fields[axis.row].value);
    holding_ = false;
    return {Status::kOk, {}, true};
  }

  Admission submit(const AlgorithmCommand &cmd, const ObservationView &obs) override {
    const Admission reject{AdmissionKind::kRejected, AdmissionReason::kInputInvalid, 0, false};
    if (cmd.type == CommandType::kStop) {
      if (valid(obs))
        for (auto &axis : axes_) axis.servo.anchor(obs.fields[axis.row].value);
      holding_ = true;
    } else if (cmd.type == CommandType::kResume) {
      if (activate(obs).code != Status::kOk) return reject;
    } else if (cmd.type == CommandType::kJointServo) {
      // Require one complete ordered target. Validate before changing any axis.
      if (holding_ || !valid(obs) || !cmd.joint_targets.data || !cmd.values.data ||
          cmd.joint_targets.count != axes_.size() || cmd.values.count != axes_.size()) return reject;
      for (size_t i = 0; i < axes_.size(); ++i)
        if (axes_[i].name != cmd.joint_targets[i] || !axes_[i].servo.accepts(cmd.values[i]))
          return reject;
      for (size_t i = 0; i < axes_.size(); ++i) axes_[i].servo.target = cmd.values[i];
    } else {
      return {AdmissionKind::kRejected, AdmissionReason::kUnsupportedCmd, 0, false};
    }
    ++epoch_;
    return {AdmissionKind::kAccepted, AdmissionReason::kNone, 0, false};
  }

  StepResult step(const CycleInput &in, CycleOutput &out) override {
    if (!out.refs.data || out.refs.capacity < axes_.size()) return StepResult::kFault;
    if (!valid(in.observation) || !std::isfinite(in.actual_dt_s) || in.actual_dt_s <= 0)
      holding_ = true;
    for (size_t i = 0; i < axes_.size(); ++i) {
      auto &servo = axes_[i].servo;
      if (!holding_) servo.advance(std::min(period_, in.actual_dt_s));
      out.refs[i] = {i, 0, 0, servo.position, false};
    }
    out.refs.count = axes_.size();
    out.state = holding_ ? AlgorithmState::kHolding : AlgorithmState::kRunning;
    out.output_class = holding_ ? OutputClass::kHolding : OutputClass::kNormal;
    out.brake_complete = holding_;
    out.stop_transaction_id_echo = in.stop_transaction_id;
    out.reference_sequence = ++sequence_;
    out.output_epoch = epoch_;
    out.used_snapshot_id = in.observation.snapshot_id;
    out.used_freshest_sample_id = in.observation.freshest_sample_id;
    out.generated_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    out.valid_for_ns = 50000000;
    return StepResult::kNewReference;
  }

  DeactivateResult deactivate(const DeactivateRequest &) override {
    holding_ = true;
    return {Status::kOk, {}, true, true};
  }
};
}
PLUGINLIB_EXPORT_CLASS(example::Adapter, unistackbot_algorithm::ControlAlgorithm)
