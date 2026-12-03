// Process-local registry backing the FTC controller -> FTC goal-checker link.
// See include/ftc_local_planner/completion_state.h for why the link exists.
//
// This lives in the SAME library as both plugin classes on purpose: pluginlib dlopens the library once
// per ClassLoader, and dlopen of the same path returns the same handle, so the controller and the checker
// see one copy of these statics. Splitting either plugin into a second library would give each its own
// copy of the map and the checker would silently never see the controller.

#include "ftc_local_planner/completion_state.h"

#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace ftc_local_planner
{

std::mutex & CompletionRegistry::mutex()
{
    static std::mutex m;
    return m;
}

std::unordered_map<std::string, std::weak_ptr<CompletionState>> & CompletionRegistry::states()
{
    static std::unordered_map<std::string, std::weak_ptr<CompletionState>> s;
    return s;
}

std::shared_ptr<CompletionState> CompletionRegistry::acquire(const std::string & name)
{
    auto state = std::make_shared<CompletionState>();
    std::lock_guard<std::mutex> lock(mutex());
    states()[name] = state;
    return state;
}

void CompletionRegistry::release(const std::string & name)
{
    std::lock_guard<std::mutex> lock(mutex());
    states().erase(name);
}

std::shared_ptr<CompletionState> CompletionRegistry::find(const std::string & name)
{
    std::lock_guard<std::mutex> lock(mutex());
    auto it = states().find(name);
    if (it == states().end()) {
        return nullptr;
    }
    return it->second.lock();
}

std::vector<std::string> CompletionRegistry::names()
{
    std::vector<std::string> out;
    std::lock_guard<std::mutex> lock(mutex());
    for (auto & kv : states()) {
        if (!kv.second.expired()) {
            out.push_back(kv.first);
        }
    }
    return out;
}

}  // namespace ftc_local_planner
