#include <unistackbot_contract/algorithm_base.hpp>
#include <yaml-cpp/yaml.h>
#include "servo.hpp"

static_assert(unistackbot_algorithm::kAlgorithmAbiVersion == 6);

namespace example {
using namespace unistackbot_algorithm;

class Adapter final : public AlgorithmBase {
  std::vector<Servo> axes;
  double period{};
  bool onInit(const InitContext &ctx, std::string &error) override {
    capabilities.supports[unsigned(CommandType::kBodyTwist)] = false;
    capabilities.supports[unsigned(CommandType::kDirectReference)] = false;
    axes.clear();
    period = ctx.dt_s;
    try {
      const auto joints = YAML::LoadFile(ctx.config_path)["joints"];
      for (const auto &name : ctx.resources) {
        const auto p = joints[name];
        Servo axis{p["min"].as<double>(), p["max"].as<double>(), p["speed"].as<double>()};
        if (ctx.channel_masks[axes.size()] != kChannelMaskPosition ||
            !std::isfinite(axis.upper - axis.lower) || axis.upper <= axis.lower ||
            !std::isfinite(axis.speed) || axis.speed <= 0) return false;
        axes.push_back(axis);
      }
    } catch (const YAML::Exception &e) { error = e.what(); return false; }
    return true;
  }
  bool onActivate(const StateView &state, std::string &) override {
    for (std::size_t i = 0; i < axes.size(); ++i)
      if (!axes[i].accepts(state.pos(i))) return false;
    return true;
  }
  Admission onCommand(const AlgorithmCommand &cmd, const StateView &) override {
    for (std::size_t j = 0; j < cmd.values.count; ++j)
      if (!axes[resourceIndex(cmd.joint_targets[j])].accepts(cmd.values[j]))
        return {AdmissionKind::kRejected, AdmissionReason::kJointLimit, 0, false};
    return {AdmissionKind::kAccepted, AdmissionReason::kNone, 0, false};
  }
  void onStep(const StateView &s, const TargetView &t, CommandWriter &out) override {
    for (std::size_t i = 0; i < s.size(); ++i) {
      axes[i].anchor(s.pos(i));
      axes[i].target = t.jointTarget(i);
      out.setPosition(i, axes[i].advance(std::min(period, s.dtS())));
    }
  }
};
}  // namespace example
UNISTACKBOT_EXPORT_ALGORITHM(example::Adapter, "example/rate_limited_servo")
