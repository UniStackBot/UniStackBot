#include <unistackbot_contract/plugin_export.hpp>
#include <cassert>
#include <cmath>
#include <cstring>
#include <memory>

using namespace unistackbot_algorithm;
extern "C" const AlgorithmPluginDescriptor *unistackbot_list_algorithm_plugins(std::size_t *);

int main(int argc, char **argv) {
  std::size_t count{};
  auto d = unistackbot_list_algorithm_plugins(&count);
  assert(argc == 2 && count == 1 && d->abi_version == kAlgorithmAbiVersion);
  assert(std::strcmp(d->name, "example/rate_limited_servo") == 0);
  std::unique_ptr<ControlAlgorithm, decltype(d->destroy)> servo(d->create(), d->destroy);

  ResourceName resources[] = {"joint1", "gripper"};
  std::uint8_t masks[] = {1, 1};
  ObservationBinding rows[2]{};
  std::strcpy(rows[0].resource, "gripper");
  std::strcpy(rows[1].resource, "joint1");
  AlgorithmConfig cfg{};
  cfg.abi_version = kAlgorithmAbiVersion;
  cfg.dt_s = .002;
  cfg.command_resources = {resources, 2};
  cfg.command_channel_masks = {masks, 2};
  cfg.observation_bindings = {rows, 2};
  assert(std::strlen(argv[1]) < sizeof(cfg.private_config_path));
  std::strcpy(cfg.private_config_path, argv[1]);
  auto configured = servo->configure(cfg);
  assert(configured.code == Status::kOk && configured.capabilities.rt_safe);

  CycleInput in{};
  in.actual_dt_s = .003;
  ObservationField samples[] = {{.02, true, true, 1, 1}, {.1, true, true, 1, 1}};
  auto &obs = in.observation;
  obs.fields = {samples, 2};
  obs.anchor_valid = true;
  assert(servo->activate(obs).module_initialized);
  ResourceName reversed[] = {"gripper", "joint1"};
  double targets[] = {.2, .3};
  AlgorithmCommand cmd{};
  cmd.type = CommandType::kJointServo;
  cmd.joint_targets = {reversed, 2};
  cmd.values = {targets, 2};
  cmd.speed_rate = 1.;
  assert(servo->submit(cmd, obs).reason == AdmissionReason::kJointLimit);
  CycleOutput out{};
  InterfaceReference refs[2]{};
  out.refs = {refs, 0, 2};
  assert(servo->step(in, out) == StepResult::kNewReference);
  assert(refs[0].value == .1 && refs[1].value == .02);
  targets[0] = .04;
  assert(servo->submit(cmd, obs).kind == AdmissionKind::kAccepted);
  assert(servo->step(in, out) == StepResult::kNewReference);
  assert(std::abs(refs[0].value - .101) < 1e-10);
  assert(std::abs(refs[1].value - .0202) < 1e-10);
  assert(servo->deactivate({}).threads_stopped);
}
