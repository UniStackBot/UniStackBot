#include "runtime/plugin_loader.hpp"
#include "unistackbot_contract/plugin_export.hpp"
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <string_view>
#include <dlfcn.h>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace unistackbot_controller {
namespace {
namespace fs = std::filesystem;
using namespace unistackbot_algorithm;
constexpr char symbol[] = "unistackbot_list_algorithm_plugins";

std::vector<fs::path> directories()
{
    std::vector<fs::path> dirs;
    auto add = [&](const fs::path &dir) {
        if (!dir.empty() && std::find(dirs.begin(), dirs.end(), dir) == dirs.end())
            dirs.push_back(dir);
    };
    auto paths = [&](const char *key, const char *suffix) {
        if (const char *value = std::getenv(key)) {
            std::istringstream stream(value);
            std::string path;
            while (std::getline(stream, path, ':'))
                if (!path.empty()) add(fs::path(path) / suffix);
        }
    };
    paths("UNISTACKBOT_PLUGIN_PATH", "");
    for (auto key : {"COLCON_PREFIX_PATH", "AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH"})
        paths(key, "lib/unistackbot_plugins");
    paths("LD_LIBRARY_PATH", "unistackbot_plugins");
    auto adjacent = [&](fs::path file) {
        auto dir = file.parent_path();
        add(dir / "unistackbot_plugins");
        add(dir.parent_path() / "unistackbot_plugins");
        add(dir.parent_path() / "lib/unistackbot_plugins");
    };
    Dl_info info{};
    if (dladdr(symbol, &info) && info.dli_fname) adjacent(fs::absolute(info.dli_fname));
    std::error_code ec;
    auto exe = fs::read_symlink("/proc/self/exe", ec);
    if (!ec) adjacent(exe);
    paths("LD_LIBRARY_PATH", "");
    return dirs;
}

// Avoid executing constructors in unrelated system libraries during discovery.
// Only use trusted search paths. The actual export is always checked via dlsym.
bool candidate(const fs::path &file)
{
    std::ifstream stream(file, std::ios::binary);
    char block[16384 + sizeof(symbol)];
    std::size_t carry = 0;
    while (stream) {
        stream.read(block + carry, 16384);
        auto n = carry + stream.gcount();
        if (std::string_view(block, n).find(symbol) != std::string_view::npos) return true;
        carry = std::min(n, sizeof(symbol) - 2);
        std::memmove(block, block + n - carry, carry);
    }
    return false;
}

void *resident(const fs::path &file)
{
    // No lock around dlopen: constructors may themselves request another library.
    static std::mutex guard;
    static std::unordered_map<std::string, void *> handles;
    auto key = fs::canonical(file).string();
    {
        std::lock_guard<std::mutex> lock(guard);
        auto it = handles.find(key);
        if (it != handles.end()) return it->second;
    }
    void *handle = dlopen(key.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!handle) throw std::runtime_error(dlerror());
    std::lock_guard<std::mutex> lock(guard);
    auto entry = handles.emplace(key, handle);
    if (!entry.second) dlclose(handle);  // Drop only the duplicate reference.
    return entry.first->second;
}

std::shared_ptr<ControlAlgorithm> openPlugin(const fs::path &file, const std::string &name)
{
    auto list = reinterpret_cast<ListAlgorithmPlugins>(dlsym(resident(file), symbol));
    if (!list) return {};
    std::size_t count = 0;
    auto entries = list(&count);
    if (!entries || !count || (name.empty() && count != 1))
        throw std::runtime_error(file.string() + ": expected one export, use path.so::name");
    const AlgorithmPluginDescriptor *found = nullptr;
    for (std::size_t i = 0; i < count; ++i) {
        const auto &d = entries[i];
        if (!d.name || !*d.name) throw std::runtime_error("invalid plugin name");
        if (!name.empty() && name != d.name) continue;
        if (found) throw std::runtime_error("duplicate plugin name: " + name);
        found = &d;
    }
    if (!found) return {};
    if (found->abi_version != kAlgorithmAbiVersion)
        throw std::runtime_error(file.string() + ": ABI mismatch for " + found->name +
            ", expected " + std::to_string(kAlgorithmAbiVersion) + ", got " +
            std::to_string(found->abi_version));
    if (!found->create || !found->destroy) throw std::runtime_error("invalid factory: " + name);
    auto *instance = found->create();
    if (!instance) throw std::runtime_error("null factory result: " + name);
    return {instance, found->destroy};
}
}  // namespace

std::shared_ptr<unistackbot_algorithm::ControlAlgorithm> loadAlgorithm(const std::string &spec)
{
    if (spec.empty()) throw std::invalid_argument("empty algorithm");
    if (fs::path(spec).is_absolute()) {
        auto sep = spec.find("::");
        auto name = sep == spec.npos ? "" : spec.substr(sep + 2);
        if (auto instance = openPlugin(spec.substr(0, sep), name)) return instance;
    } else {
        for (const auto &dir : directories()) {
            std::error_code ec;
            std::vector<fs::path> files;
            for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
                if (it->path().extension() == ".so" && it->is_regular_file(ec))
                    files.push_back(it->path());
            }
            std::sort(files.begin(), files.end());
            for (const auto &file : files)
                if (candidate(file))
                    if (auto instance = openPlugin(file, spec)) return instance;
        }
    }
    throw std::runtime_error("algorithm not found: " + spec + " (check UNISTACKBOT_PLUGIN_PATH)");
}

bool configurePlugin(AlgorithmRuntime & runtime, const std::string & plugin_name,
	const unistackbot_algorithm::AlgorithmConfig & config, std::string & why, RuntimeCapacityConfig capacity)
{
	if (runtime.configured())
	{
		why = "runtime 已 configure (重复配置拒)";
		return false;
	}
	try
	{
		return runtime.configureOwned(plugin_name, loadAlgorithm(plugin_name), config, why, capacity);
	}
	catch (const std::exception & e)
	{
		why = "插件创建失败 '" + plugin_name + "': " + e.what();
		return false;
	}
}
}
