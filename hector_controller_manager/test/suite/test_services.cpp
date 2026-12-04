// Copyright 2026 Team Hector
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// The request services of a controller manager with the suite's plugins, called through DDS like
// a spawner calls them, and its e-stop topics.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "../runtime/log_capture.hpp"
#include "controller_manager_msgs/msg/controller_manager_activity.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "services_rig.hpp"
#include "std_msgs/msg/string.hpp"

namespace hector_controller_manager
{
namespace
{
using namespace testing::services;
using testing::eventually;

// An unload waits until the executor dropped the controller's node, which needs an executor thread
// that no request callback holds. Two unloads arrive together, so whichever runs second is in
// flight while the first one waits, and a slow on_shutdown gives the second one time to arrive.
TEST_P(Services, two_unloads_at_once_answer_in_time)
{
  const auto & controllers = cm_test_suite::rig::controllers();
  for (uint16_t index : {0, 1})
  {
    auto load = send(load_, controllers.at(index).name);
    ASSERT_TRUE(answered(load));
    cm_test_suite::faults().arm(
      {cm_test_suite::TargetKind::Controller, index}, cm_test_suite::Hook::Shutdown,
      cm_test_suite::Fault::Delay);
  }
  const testing::LogCapture log;
  auto first = send(unload_, controllers.at(0).name);
  auto second = send(unload_, controllers.at(1).name);
  EXPECT_TRUE(answered(first));
  EXPECT_TRUE(answered(second));
  // A removal barrier that found no free executor thread gave up
  EXPECT_FALSE(log.contains("its plugin is abandoned")) << log.text();
}

// The parameter reaches the planner, so FORCE_AUTO does not take the arm from the protected arm_vel
TEST_P(Services, force_auto_leaves_a_protected_controller_running)
{
  for (const std::string name : {"arm_vel", "arm_pos"})
  {
    auto load = send(load_, name);
    ASSERT_TRUE(answered(load));
    ASSERT_TRUE(configure(*cm_, name));
  }
  const auto switch_to = [&](std::vector<std::string> activate, std::vector<std::string> deactivate)
  {
    return switch_controllers(
      *cm_, std::move(activate), std::move(deactivate),
      ControllerManager::SwitchController::Request::FORCE_AUTO);
  };
  ASSERT_TRUE(switch_to({"arm_vel"}, {})->ok);
  const auto rejected = switch_to({"arm_pos"}, {});
  EXPECT_FALSE(rejected->ok);
  EXPECT_NE(rejected->message.find("protected 'arm_vel'"), std::string::npos) << rejected->message;
  EXPECT_TRUE(switch_to({"arm_pos"}, {"arm_vel"})->ok);
}

// The scheduling has its own entry, so an ERROR off a realtime kernel leaves the activity's level
TEST_P(Services, the_scheduling_is_reported_apart_from_the_activity)
{
  std::optional<diagnostic_msgs::msg::DiagnosticStatus> activity;
  std::optional<diagnostic_msgs::msg::DiagnosticStatus> scheduling;
  const auto subscription =
    client_node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10,
      [&](const diagnostic_msgs::msg::DiagnosticArray & array)
      {
        const std::string prefix = std::string(cm_->get_name()) + ": ";
        for (const auto & status : array.status)
        {
          if (status.name == prefix + "Controller Manager Activity")
          {
            activity = status;
          }
          if (status.name == prefix + "Realtime Scheduling")
          {
            scheduling = status;
          }
        }
      });
  ASSERT_TRUE(eventually(
    [&]
    {
      client_executor_.spin_some(100ms);
      return activity && scheduling;
    }));
  const auto has = [](const auto & status, const std::string & key)
  {
    return std::any_of(
      status.values.begin(), status.values.end(),
      [&](const auto & entry) { return entry.key == key; });
  };
  EXPECT_EQ(activity->level, diagnostic_msgs::msg::DiagnosticStatus::OK) << activity->message;
  EXPECT_FALSE(has(*activity, "control_loop.scheduling"));
  EXPECT_TRUE(has(*scheduling, "control_loop.scheduling"));
  // The rig's async component
  EXPECT_TRUE(has(*scheduling, "base.scheduling"));
}

/// Watches the activity diagnostics while the loop stalls in a cycle.
class StuckCycle : public Services
{
protected:
  using Status = diagnostic_msgs::msg::DiagnosticStatus;

  void SetUp() override
  {
    Services::SetUp();
    subscription_ = client_node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10,
      [this](const diagnostic_msgs::msg::DiagnosticArray & array)
      {
        for (const auto & status : array.status)
        {
          if (status.name == std::string(cm_->get_name()) + ": Controller Manager Activity")
          {
            activity_ = status;
            ++reports_;
          }
        }
      });
  }

  /// Spins until the activity reports `level`.
  bool reports(uint8_t level)
  {
    return eventually(
      [&]
      {
        client_executor_.spin_some(100ms);
        return activity_ && activity_->level == level;
      });
  }

  std::optional<Status> activity_;
  int reports_ = 0;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr subscription_;
};

/// The loop runs as the one of ros2_control_node.
class ScheduledStuckCycle : public StuckCycle
{
protected:
  bool schedules_loop() const override { return true; }
  std::vector<rclcpp::Parameter> extra_parameters() const override
  {
    return {{"lock_memory", false}};
  }
};

// A loop stuck in a cycle stops nothing, also not on an e-stop, so the activity reports it
TEST_P(ScheduledStuckCycle, a_stuck_cycle_is_an_error_until_the_loop_cycles_again)
{
  ASSERT_TRUE(reports(Status::OK));
  const testing::OnExit resume([&] { stall_ = false; });
  stall_ = true;
  ASSERT_TRUE(reports(Status::ERROR));
  EXPECT_NE(activity_->message.find("The control loop is stuck in a cycle for"), std::string::npos)
    << activity_->message;
  stall_ = false;
  EXPECT_TRUE(reports(Status::OK)) << activity_->message;
}

// gz writes in the step after its read and update, so an embedded cycle stays open for a whole step
TEST_P(StuckCycle, an_open_cycle_of_an_embedded_loop_is_not_reported)
{
  ASSERT_TRUE(reports(Status::OK));
  const testing::OnExit resume([&] { stall_ = false; });
  stall_ = true;
  // The diagnostics report once a second, the second report comes well past the hang timeout
  const int stalled_from = reports_;
  std::string error;
  ASSERT_TRUE(eventually(
    [&]
    {
      client_executor_.spin_some(100ms);
      error = activity_->level == Status::OK ? error : activity_->message;
      return reports_ >= stalled_from + 2;
    }));
  EXPECT_EQ(error, "");
}

INSTANTIATE_TEST_SUITE_P(ExecutorThreads, StuckCycle, ::testing::Values(1));
INSTANTIATE_TEST_SUITE_P(ExecutorThreads, ScheduledStuckCycle, ::testing::Values(1));

// A switch publishes many statuses, the activity topic carries only those that changed a state
TEST_P(Services, the_activity_is_published_only_on_a_change)
{
  using Activity = controller_manager_msgs::msg::ControllerManagerActivity;
  std::vector<std::string> jsb_states;
  const auto subscription = client_node_->create_subscription<Activity>(
    std::string(cm_->get_fully_qualified_name()) + "/activity",
    // Deep enough to keep every message until the test spins
    rclcpp::QoS(100).reliable().transient_local(),
    [&](const Activity & message)
    {
      for (const auto & controller : message.controllers)
      {
        if (controller.name == "jsb")
        {
          jsb_states.push_back(controller.state.label);
        }
      }
    });
  const auto received = [&](const std::string & label, size_t count)
  {
    return eventually(
      [&]
      {
        client_executor_.spin_some(10ms);
        return std::count(jsb_states.begin(), jsb_states.end(), label) >= static_cast<int>(count);
      });
  };
  auto load = send(load_, "jsb");
  ASSERT_TRUE(answered(load));
  ASSERT_TRUE(configure(*cm_, "jsb"));
  ASSERT_TRUE(received("inactive", 1));
  const size_t before = jsb_states.size();
  const auto switch_to = [&](std::vector<std::string> activate, std::vector<std::string> deactivate)
  { return switch_controllers(*cm_, std::move(activate), std::move(deactivate))->ok; };
  ASSERT_TRUE(switch_to({"jsb"}, {}));
  for (int i = 0; i < 3; ++i)
  {
    ASSERT_TRUE(switch_to({}, {}));
  }
  ASSERT_TRUE(switch_to({}, {"jsb"}));
  ASSERT_TRUE(received("inactive", 2));
  EXPECT_EQ(
    std::vector<std::string>(
      jsb_states.begin() + static_cast<std::ptrdiff_t>(before), jsb_states.end()),
    (std::vector<std::string>{"active", "inactive"}));
}

/// The robot_description_semantic a controller created now gets as a parameter override.
std::string semantic_of_a_new_controller(ControllerManager & cm)
{
  PluginHost & host = cm;
  const auto & monitor = cm_test_suite::rig::controller("monitor");
  const auto plugin =
    host.create_controller(monitor.name, cm_test_suite::rig::plugin_type(monitor));
  std::string semantic;
  for (const auto & parameter : plugin->get_node()->get_node_options().parameter_overrides())
  {
    if (parameter.get_name() == "robot_description_semantic")
    {
      semantic = parameter.as_string();
    }
  }
  host.forget_controller(plugin);
  return semantic;
}

constexpr char SRDF[] = "<robot name=\"test\"><group name=\"arm\"/></robot>";

// Without the parameter the first message on the topic is forwarded, a later one is ignored
TEST_P(Services, the_semantic_description_on_the_topic_reaches_new_controllers)
{
  EXPECT_EQ(semantic_of_a_new_controller(*cm_), "");
  auto publisher = client_node_->create_publisher<std_msgs::msg::String>(
    RUN_NAMESPACE + "/robot_description_semantic", rclcpp::QoS(1).transient_local());
  std_msgs::msg::String message;
  message.data = SRDF;
  publisher->publish(message);
  EXPECT_TRUE(eventually([&] { return semantic_of_a_new_controller(*cm_) == SRDF; }));
  // The first description wins, the manager drops its subscription
  ASSERT_TRUE(eventually([&] { return publisher->get_subscription_count() == 0; }));
}

/// robot_description_semantic set as a parameter of the controller manager.
class Semantic : public Services
{
protected:
  std::vector<rclcpp::Parameter> extra_parameters() const override
  {
    return {{"robot_description_semantic", std::string(SRDF)}};
  }
};

TEST_P(Semantic, the_semantic_description_parameter_reaches_new_controllers)
{
  EXPECT_EQ(semantic_of_a_new_controller(*cm_), SRDF);
}

INSTANTIATE_TEST_SUITE_P(ExecutorThreads, Semantic, ::testing::Values(2));

/// Availability and claim of each listed interface by name.
using Entries = std::map<std::string, std::pair<bool, bool>>;

Entries entries_of(const std::vector<controller_manager_msgs::msg::HardwareInterface> & interfaces)
{
  Entries entries;
  for (const auto & interface : interfaces)
  {
    entries[interface.name] = {interface.is_available, interface.is_claimed};
  }
  return entries;
}

// An inactive component is read but takes no commands, only an active claimer claims
TEST_P(Services, the_lists_report_each_interface_with_its_availability_and_claim)
{
  auto load = send(load_, "arm_vel");
  ASSERT_TRUE(answered(load));
  ASSERT_TRUE(configure(*cm_, "arm_vel"));
  ASSERT_TRUE(switch_controllers(*cm_, {"arm_vel"}, {})->ok);
  auto request = std::make_shared<ControllerManager::SetHardwareComponentState::Request>();
  request->name = "flipper";
  request->target_state.id = lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;
  auto set = std::make_shared<ControllerManager::SetHardwareComponentState::Response>();
  cm_->set_hardware_component_state_srv_cb(request, set);
  ASSERT_TRUE(set->ok);

  const Entries arm_commands = {{"a1/position", {true, false}}, {"a1/velocity", {true, true}},
                                {"a2/position", {true, false}}, {"a2/velocity", {true, true}},
                                {"a3/position", {true, false}}, {"a3/velocity", {true, true}}};
  const Entries arm_states = {{"a1/position", {true, false}}, {"a1/velocity", {true, false}},
                              {"a2/position", {true, false}}, {"a2/velocity", {true, false}},
                              {"a3/position", {true, false}}, {"a3/velocity", {true, false}}};
  const Entries flipper_commands = {
    {"f1/position", {false, false}}, {"f1/velocity", {false, false}}};
  const Entries flipper_states = {{"f1/position", {true, false}}};

  auto components = std::make_shared<ControllerManager::ListHardwareComponents::Response>();
  cm_->list_hardware_components_srv_cb(
    std::make_shared<ControllerManager::ListHardwareComponents::Request>(), components);
  std::map<std::string, std::pair<Entries, Entries>> listed;
  for (const auto & component : components->component)
  {
    listed[component.name] = {
      entries_of(component.command_interfaces), entries_of(component.state_interfaces)};
  }
  EXPECT_EQ(listed["arm"].first, arm_commands);
  EXPECT_EQ(listed["arm"].second, arm_states);
  EXPECT_EQ(listed["flipper"].first, flipper_commands);
  EXPECT_EQ(listed["flipper"].second, flipper_states);

  auto interfaces = std::make_shared<ControllerManager::ListHardwareInterfaces::Response>();
  cm_->list_hardware_interfaces_srv_cb(
    std::make_shared<ControllerManager::ListHardwareInterfaces::Request>(), interfaces);
  const Entries commands = entries_of(interfaces->command_interfaces);
  const Entries states = entries_of(interfaces->state_interfaces);
  for (const auto * expected : {&arm_commands, &flipper_commands})
  {
    for (const auto & [name, entry] : *expected)
    {
      EXPECT_EQ(commands.at(name), entry) << name;
    }
  }
  for (const auto * expected : {&arm_states, &flipper_states})
  {
    for (const auto & [name, entry] : *expected)
    {
      EXPECT_EQ(states.at(name), entry) << name;
    }
  }
  EXPECT_EQ(commands.at("arm_vel/a1"), std::make_pair(true, false));
  EXPECT_EQ(states.count("f1/velocity"), 0u);
}

TEST_P(Services, strictness_zero_runs_as_strict_with_one_warning)
{
  const testing::LogCapture log;
  EXPECT_TRUE(switch_controllers(*cm_, {}, {}, 0)->ok);
  EXPECT_TRUE(switch_controllers(*cm_, {}, {}, 0)->ok);
  EXPECT_EQ(
    log.count("BEST_EFFORT and strictness 0 are not supported, the switch runs as STRICT"), 1u)
    << log.text();
}

// An embedding process removing a robot: stop the active controllers, then unload all listed ones
TEST_P(Services, an_embedder_stops_and_unloads_every_controller_without_the_services)
{
  for (const std::string name : {"arm_vel", "arm_pos"})
  {
    ASSERT_TRUE(cm_->load_controller(name).ok);
    ASSERT_TRUE(configure(*cm_, name));
  }
  core::SwitchRequest activate;
  activate.activate = {"arm_vel"};
  const Response activated = cm_->switch_controllers(activate);
  ASSERT_TRUE(activated.ok) << activated.message;
  const auto active = cm_->active_controllers();
  EXPECT_EQ(active, std::vector<std::string>{"arm_vel"});
  core::SwitchRequest deactivate;
  deactivate.deactivate = {active.begin(), active.end()};
  const Response deactivated = cm_->switch_controllers(deactivate);
  ASSERT_TRUE(deactivated.ok) << deactivated.message;
  std::map<std::string, std::string> listed;
  for (const auto & controller : cm_->list_controllers())
  {
    listed[controller.name] = controller.state;
  }
  EXPECT_EQ(
    listed, (std::map<std::string, std::string>{{"arm_pos", "inactive"}, {"arm_vel", "inactive"}}));
  for (const auto & [name, state] : listed)
  {
    const Response unloaded = cm_->unload_controller(name);
    EXPECT_TRUE(unloaded.ok) << name << ": " << unloaded.message;
  }
  EXPECT_TRUE(cm_->list_controllers().empty());
}

// The caller's timeout bounds the wait, even behind a slow activation
TEST_P(Services, a_switch_answers_within_the_timeout_it_was_given)
{
  ASSERT_TRUE(cm_->load_controller("arm_vel").ok);
  ASSERT_TRUE(configure(*cm_, "arm_vel"));
  cm_test_suite::faults().arm(
    {cm_test_suite::TargetKind::Controller, *cm_test_suite::rig::controller_index("arm_vel")},
    cm_test_suite::Hook::Activate, cm_test_suite::Fault::Late);
  core::SwitchRequest activate;
  activate.activate = {"arm_vel"};
  const auto start = Clock::now();
  const Response switched = cm_->switch_controllers(activate, 200ms);
  EXPECT_FALSE(switched.ok);
  // Rolled back because the activation was still running at the deadline
  EXPECT_TRUE(
    switched.message.starts_with("Switch failed and was rolled back: Not reached: 'arm_vel'"))
    << switched.message;
  EXPECT_LT(Clock::now() - start, cm_test_suite::LATE);
}

TEST_P(Services, the_controller_types_are_listed_with_their_base_class)
{
  auto response = std::make_shared<ControllerManager::ListControllerTypes::Response>();
  cm_->list_controller_types_srv_cb(
    std::make_shared<ControllerManager::ListControllerTypes::Request>(), response);
  ASSERT_EQ(response->types.size(), response->base_classes.size());
  std::map<std::string, std::string> listed;
  for (size_t i = 0; i < response->types.size(); ++i)
  {
    listed[response->types[i]] = response->base_classes[i];
  }
  EXPECT_EQ(listed["cm_test_suite/TraceController"], "controller_interface::ControllerInterface");
  EXPECT_EQ(
    listed["cm_test_suite/TraceChainableController"],
    "controller_interface::ChainableControllerInterface");
}

// The hold of the hung base waits up to mode_switch_timeout_ms behind its owner, yet the lists tell
// at once that base_vel and base are on their way down
TEST_P(Services, a_hang_reports_the_component_and_its_stopped_controller_deactivating_at_once)
{
  auto load = send(load_, "base_vel");
  ASSERT_TRUE(answered(load));
  ASSERT_TRUE(configure(*cm_, "base_vel"));
  ASSERT_TRUE(switch_controllers(*cm_, {"base_vel"}, {})->ok);
  ASSERT_EQ(hardware_state_of(*cm_, "base"), "active");
  cm_test_suite::faults().arm(
    {cm_test_suite::TargetKind::Hardware, *cm_test_suite::rig::hardware_index("base")},
    cm_test_suite::Hook::Write, cm_test_suite::Fault::Hang);
  // The hang timeout and a margin, well below the mode switch timeout of 1 s
  EXPECT_TRUE(eventually(
    [&]
    {
      return hardware_state_of(*cm_, "base") == "deactivating" &&
             state_of(*cm_, "base_vel") == "deactivating";
    },
    500ms))
    << hardware_state_of(*cm_, "base") << " " << state_of(*cm_, "base_vel");
  EXPECT_TRUE(eventually([&] { return state_of(*cm_, "base_vel") == "inactive"; }));
}

// A topic that delivered nothing counts as engaged, a switch is accepted once both released
TEST_P(EStop, an_unknown_estop_state_counts_as_engaged_and_an_engage_stops_claimers)
{
  for (const std::string name : {"jsb", "base_vel"})
  {
    auto load = send(load_, name);
    ASSERT_TRUE(answered(load));
    ASSERT_TRUE(configure(*cm_, name));
  }
  EXPECT_TRUE(switch_controllers(*cm_, {"jsb"}, {})->ok) << "a broadcaster claims no command";
  const testing::LogCapture log;
  const auto rejected = switch_controllers(*cm_, {"base_vel"}, {});
  EXPECT_FALSE(rejected->ok);
  EXPECT_NE(rejected->message.find("e-stop is engaged"), std::string::npos) << rejected->message;
  EXPECT_TRUE(log.contains("Switch rejected: " + rejected->message)) << log.text();
  publish("a", false);
  // Only one of two topics released, the other has said nothing yet
  const std::string cause = "e-stop is engaged by '" + topic("b") + "', it sent no message yet";
  EXPECT_TRUE(eventually(
    [&]
    {
      return switch_controllers(*cm_, {"base_vel"}, {})->message.find(cause) != std::string::npos;
    }));
  publish("b", false);
  EXPECT_TRUE(eventually([&] { return switch_controllers(*cm_, {"base_vel"}, {})->ok; }));
  publish("a", true);
  EXPECT_TRUE(eventually([&] { return state_of(*cm_, "base_vel") == "inactive"; }));
  EXPECT_EQ(state_of(*cm_, "jsb"), "active");
}

// A released topic whose publisher dies is engaged again, until a new publisher releases it
TEST_P(EStop, a_publisher_that_goes_away_engages_until_a_new_one_releases)
{
  {
    const testing::LogCapture log;
    publish("a", false);
    publish("b", false);
    ASSERT_TRUE(eventually([&] { return log.contains("E-stop released"); }));
  }
  {
    const testing::LogCapture log;
    const auto begin = std::chrono::steady_clock::now();
    publishers_.erase("a");
    EXPECT_TRUE(eventually(
      [&] { return log.contains("engaged by '" + topic("a") + "', it has no publisher"); }));
    // The grace of 1 s plus one check of 100 ms
    EXPECT_LT(std::chrono::steady_clock::now() - begin, 1500ms);
  }
  const testing::LogCapture log;
  publish("a", false);
  EXPECT_TRUE(eventually([&] { return log.contains("E-stop released"); }));
}

// A publisher the subscription does not match never delivers, the topic stays engaged
TEST_P(EStop, a_qos_incompatible_publisher_does_not_release)
{
  const testing::LogCapture log;
  publish("b", false);
  auto volatile_publisher =
    client_node_->create_publisher<std_msgs::msg::Bool>(topic("a"), rclcpp::QoS(1).best_effort());
  std_msgs::msg::Bool released;
  released.data = false;
  for (int i = 0; i < 10; ++i)
  {
    volatile_publisher->publish(released);
    std::this_thread::sleep_for(50ms);
  }
  EXPECT_FALSE(log.contains("E-stop released"));
  publish("a", false);
  EXPECT_TRUE(eventually([&] { return log.contains("E-stop released"); }))
    << "precondition: a matching publisher releases the topic";
}

INSTANTIATE_TEST_SUITE_P(ExecutorThreads, EStop, ::testing::Values(2));

/// The e-stop topics with a deadline, as the upstream e_stop_manager republishes its aggregates.
class EStopDeadline : public EStop
{
protected:
  std::vector<rclcpp::Parameter> extra_parameters() const override
  {
    auto parameters = EStop::extra_parameters();
    parameters.emplace_back("estop_deadline_ms", int64_t{500});
    return parameters;
  }

  /// Publishes false on the topics every 100 ms until `done` holds or the time is up.
  template <typename Done>
  void release_periodically(
    const std::vector<std::string> & which, Done done, std::chrono::milliseconds time)
  {
    const auto end = std::chrono::steady_clock::now() + time;
    while (!done() && std::chrono::steady_clock::now() < end)
    {
      for (const auto & name : which)
      {
        publish(name, false);
      }
      std::this_thread::sleep_for(100ms);
    }
  }
};

TEST_P(EStopDeadline, a_topic_that_misses_its_deadline_engages_until_a_new_release)
{
  {
    const testing::LogCapture log;
    release_periodically({"a", "b"}, [&] { return log.contains("E-stop released"); }, 5s);
    ASSERT_TRUE(log.contains("E-stop released"));
  }
  {
    const testing::LogCapture log;
    release_periodically({"a", "b"}, [] { return false; }, 1500ms);
    EXPECT_FALSE(log.contains("E-stop engaged")) << log.text();
  }
  const std::string missed = "engaged by '" + topic("a") + "', it sent no message within";
  {
    const testing::LogCapture log;
    const auto begin = std::chrono::steady_clock::now();
    // a keeps its publisher, only its messages stop
    release_periodically({"b"}, [&] { return log.contains(missed); }, 3s);
    EXPECT_TRUE(log.contains(missed)) << log.text();
    // The deadline of 500 ms plus one check of 100 ms, with room for a loaded machine
    EXPECT_LT(std::chrono::steady_clock::now() - begin, 1500ms);
  }
  const testing::LogCapture log;
  publish("a", false);
  EXPECT_TRUE(eventually([&] { return log.contains("E-stop released"); }));
}

// An operator who reads why a stopped controller does not start again
TEST_P(EStopDeadline, the_cause_of_an_engage_reaches_a_refused_switch_and_the_diagnostics)
{
  auto load = send(load_, "base_vel");
  ASSERT_TRUE(answered(load));
  ASSERT_TRUE(configure(*cm_, "base_vel"));
  const std::string cause =
    "E-stop engaged by '" + topic("a") + "', it sent no message within estop_deadline_ms";
  {
    const testing::LogCapture log;
    release_periodically({"a", "b"}, [&] { return log.contains("E-stop released"); }, 5s);
    ASSERT_TRUE(log.contains("E-stop released"));
  }
  {
    const testing::LogCapture log;
    release_periodically({"b"}, [&] { return log.contains(cause); }, 3s);
    ASSERT_TRUE(log.contains(cause)) << log.text();
  }
  const auto rejected = switch_controllers(*cm_, {"base_vel"}, {});
  EXPECT_FALSE(rejected->ok);
  EXPECT_NE(
    rejected->message.find("e-stop is engaged by '" + topic("a") + "', it sent no message"),
    std::string::npos)
    << rejected->message;
  bool diagnosed = false;
  const auto subscription =
    client_node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 10,
      [&](const diagnostic_msgs::msg::DiagnosticArray & array)
      {
        for (const auto & status : array.status)
        {
          diagnosed = diagnosed || (status.level == diagnostic_msgs::msg::DiagnosticStatus::WARN &&
                                    status.message == cause);
        }
      });
  EXPECT_TRUE(eventually(
    [&]
    {
      client_executor_.spin_some(100ms);
      return diagnosed;
    }));
}

INSTANTIATE_TEST_SUITE_P(ExecutorThreads, EStopDeadline, ::testing::Values(3));

INSTANTIATE_TEST_SUITE_P(
  ExecutorThreads, Services, ::testing::Values(1, 2),
  [](const ::testing::TestParamInfo<size_t> & info) { return std::to_string(info.param); });

}  // namespace
}  // namespace hector_controller_manager
