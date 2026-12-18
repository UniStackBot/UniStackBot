#include "unistackbot_bus/master_factory.hpp"
#include "unistackbot_robot_system/robot_system.hpp"

#include <cstdio>

int main()
{
	unistackbot_robot_system::RobotSystem::registerKnownBuses();
	for (const auto name : {"serial", "canfd", "udp"})
	{
		if (!unistackbot_bus::createMaster(name))
		{
			return 1;
		}
		std::printf("registered: %s\n", name);
	}
	return unistackbot_bus::createMaster("unregistered_bus") ? 1 : 0;
}
