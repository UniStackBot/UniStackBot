#include "joint_position_adapter.hpp"
#include "external_algorithm_adapter.hpp"
#include <unistackbot_contract/plugin_export.hpp>

UNISTACKBOT_EXPORT_ALGORITHMS(
    UNISTACKBOT_ALGORITHM_ENTRY(unistackbot_algorithm::JointPositionAdapter, "joint_position_adapter"),
    UNISTACKBOT_ALGORITHM_ENTRY(unistackbot_algorithm::ExternalAlgorithmAdapter, "external_algorithm_adapter"))
