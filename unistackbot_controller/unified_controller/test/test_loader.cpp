#include "runtime/plugin_loader.hpp"

#include <stdexcept>
#include <string>

int main(int argc, char ** argv)
{
	if (argc != 3)
	{
		return 1;
	}
	using unistackbot_controller::loadAlgorithm;
	try
	{
		loadAlgorithm(argv[1]);
		return 2;
	}
	catch (const std::runtime_error & error)
	{
		if (std::string(error.what()).find("ABI mismatch") == std::string::npos)
		{
			return 3;
		}
	}
	auto single = loadAlgorithm(argv[2]);
	auto named = loadAlgorithm(std::string(argv[2]) + "::host_probe");
	return single && named && single != named ? 0 : 4;
}
