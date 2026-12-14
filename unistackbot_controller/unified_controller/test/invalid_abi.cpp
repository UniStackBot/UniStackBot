#include "unistackbot_contract/plugin_export.hpp"
#include <cstdlib>
using namespace unistackbot_algorithm;

extern "C" const AlgorithmPluginDescriptor *unistackbot_list_algorithm_plugins(std::size_t *n) {
  static const AlgorithmPluginDescriptor invalid{
    kAlgorithmAbiVersion + 1, "invalid",
    []() -> ControlAlgorithm * { std::abort(); }, [](ControlAlgorithm *) {}};
  *n = 1;
  return &invalid;
}
