#pragma once

#include <memory>

namespace depthai_ros_driver::detail {

// State added after 3.4.0 lives outside exported objects: legacy clients allocate
// those objects using the release headers' sizeof and member offsets.
std::shared_ptr<void> getAbiState(const void* owner, std::shared_ptr<void> (*create)());
void eraseAbiState(const void* owner);

template <class State>
std::shared_ptr<State> abiState(const void* owner) {
    return std::static_pointer_cast<State>(getAbiState(owner, []() -> std::shared_ptr<void> { return std::make_shared<State>(); }));
}

}  // namespace depthai_ros_driver::detail
