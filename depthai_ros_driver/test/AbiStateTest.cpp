#include <gtest/gtest.h>

#include <array>
#include <stdexcept>
#include <thread>

#include "depthai_ros_driver/dai_nodes/base_node.hpp"
#include "depthai_ros_driver/detail/abi_state.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {
struct State {
    int value = 42;
};

class Probe : public depthai_ros_driver::dai_nodes::BaseNode {
   public:
    using BaseNode::BaseNode;
    void setupQueues(std::shared_ptr<dai::Device>) override {}
    void setNames() override {}
    void setInOut(std::shared_ptr<dai::Pipeline>) override {}
    void closeQueues() override {}
};
}  // namespace

TEST(AbiState, ConcurrentLookupsShareOneStateAndErasureAllowsAddressReuse) {
    int owner;
    std::array<std::shared_ptr<State>, 8> states;
    std::array<std::thread, 8> workers;
    for(std::size_t i = 0; i < workers.size(); ++i) {
        workers[i] = std::thread([&, i]() { states[i] = depthai_ros_driver::detail::abiState<State>(&owner); });
    }
    for(auto& worker : workers) worker.join();
    for(const auto& state : states) EXPECT_EQ(state, states[0]);
    auto previous = states[0];
    previous->value = 99;
    depthai_ros_driver::detail::eraseAbiState(&owner);
    auto replacement = depthai_ros_driver::detail::abiState<State>(&owner);
    EXPECT_NE(previous, replacement);
    EXPECT_EQ(replacement->value, 42);
    // References already held by callbacks remain alive after erasure.
    EXPECT_EQ(previous->value, 99);
    depthai_ros_driver::detail::eraseAbiState(&owner);
}

TEST(AbiState, FailedStateConstructionDoesNotLeaveAnEntry) {
    int owner;
    struct Failure {
        Failure() {
            throw std::runtime_error("construction failed");
        }
    };
    EXPECT_THROW(depthai_ros_driver::detail::abiState<Failure>(&owner), std::runtime_error);
    EXPECT_EQ(depthai_ros_driver::detail::abiState<State>(&owner)->value, 42);
    depthai_ros_driver::detail::eraseAbiState(&owner);
}

TEST(AbiState, BaseDestructorReleasesDerivedExtensionState) {
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);
    {
        auto node = std::make_shared<rclcpp::Node>("abi_state_test", rclcpp::NodeOptions().context(context));
        std::weak_ptr<State> state;
        {
            Probe probe("probe", node, nullptr, "", false);
            state = depthai_ros_driver::detail::abiState<State>(&probe);
            ASSERT_FALSE(state.expired());
        }
        EXPECT_TRUE(state.expired());
    }
    context->shutdown("test complete");
}

TEST(AbiState, StateDestructionCanReenterRegistry) {
    int owner, nestedOwner;
    struct ReentrantState {
        const void* nestedOwner = nullptr;
        ~ReentrantState() {
            depthai_ros_driver::detail::abiState<State>(nestedOwner);
            depthai_ros_driver::detail::eraseAbiState(nestedOwner);
        }
    };
    depthai_ros_driver::detail::abiState<ReentrantState>(&owner)->nestedOwner = &nestedOwner;
    depthai_ros_driver::detail::eraseAbiState(&owner);
}
