#include "depthai_ros_driver/detail/abi_state.hpp"

#include <mutex>
#include <unordered_map>

namespace depthai_ros_driver::detail {
namespace {
struct States {
    std::mutex mutex;
    std::unordered_map<const void*, std::shared_ptr<void>> values;
};

States& states() {
    // ROS/component objects may be destroyed during static teardown. Keep the
    // registry itself available then; each object's state is explicitly erased.
    static auto* store = new States;
    return *store;
}
}  // namespace

std::shared_ptr<void> getAbiState(const void* owner, std::shared_ptr<void> (*create)()) {
    auto& store = states();
    std::lock_guard<std::mutex> lock(store.mutex);
    auto found = store.values.find(owner);
    if(found != store.values.end()) return found->second;
    return store.values.emplace(owner, create()).first->second;
}

void eraseAbiState(const void* owner) {
    std::shared_ptr<void> removed;
    {
        auto& store = states();
        std::lock_guard<std::mutex> lock(store.mutex);
        auto found = store.values.find(owner);
        if(found == store.values.end()) return;
        removed = std::move(found->second);
        store.values.erase(found);
    }
    // Destruction can release pipeline nodes/callbacks; never do it under the
    // registry lock, since another object's destructor may need the registry.
}
}  // namespace depthai_ros_driver::detail
