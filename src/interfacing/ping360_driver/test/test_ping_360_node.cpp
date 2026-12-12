#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/msg/transition.hpp>
#include <marine_acoustic_msgs/msg/raw_sonar_image.hpp>

#include "ping360_driver/conversions.hpp"
#include "ping360_driver/fake_ping360.hpp"
#include "ping360_driver/ping360_node.hpp"
#include "test_fixtures/test_executor_fixture.hpp"
#include "test_nodes/subscriber_test_node.hpp"

using Catch::Matchers::WithinAbs;
using lifecycle_msgs::msg::State;
using lifecycle_msgs::msg::Transition;
using marine_acoustic_msgs::msg::RawSonarImage;
using ping360_driver::FakePing360;
using ping360_driver::gradians_to_radians;
using ping360_driver::Ping360Node;
using ping360_driver::Ping360Ping;
using ping360_driver::Ping360Settings;
using ping360_driver::PingSource;
using wato::test::SubscriberTestNode;
using wato::test::TestExecutorFixture;

namespace
{

const char kNamespace[] = "/ping360_test";
const char kPingsTopic[] = "/ping360_test/ping360/pings";
const auto kMessageTimeout = std::chrono::seconds(2);

struct SourceControl
{
  std::atomic<bool> answers{true};
  std::atomic<bool> closed{false};
  std::atomic<int> fails_at_angle{-1};
};

class ControlledSource : public PingSource
{
public:
  explicit ControlledSource(std::shared_ptr<SourceControl> control)
  : control_(std::move(control)) {};

  ~ControlledSource() override
  {
    control_->closed = true;
  }

  std::optional<Ping360Ping> ping(const Ping360Settings & settings) override
  {
    if (!control_->answers) {
      return std::nullopt;
    }
    if (settings.angle_grad == control_->fails_at_angle) {
      throw std::runtime_error("Simulated sonar refusal at ping");
    }
    return fake_.ping(settings);
  }

private:
  std::shared_ptr<SourceControl> control_;
  FakePing360 fake_;
};

std::shared_ptr<Ping360Node> make_node(
  std::shared_ptr<SourceControl> control, std::vector<rclcpp::Parameter> overrides = {})
{
  std::vector<rclcpp::Parameter> parameters{{"rate_hz", 50.0}, {"number_of_samples", 200}, {"step_grad", 100}};
  parameters.insert(parameters.end(), overrides.begin(), overrides.end());
  rclcpp::NodeOptions options;
  options.parameter_overrides(parameters);
  options.arguments({"--ros-args", "-r", std::string("__ns:=") + kNamespace});
  return std::make_shared<Ping360Node>(options, [control]() { return std::make_unique<ControlledSource>(control); });
}

}  // namespace

TEST_CASE_METHOD(TestExecutorFixture, "Ping360Node publishes its pings", "[ping360]")
{
  auto control = std::make_shared<SourceControl>();
  auto node = make_node(control);
  auto pings_sub = std::make_shared<SubscriberTestNode<RawSonarImage>>(kPingsTopic, "pings_sub");
  add_node(node);
  add_node(pings_sub);
  start_spinning();

  REQUIRE(node->trigger_transition(Transition::TRANSITION_CONFIGURE).id() == State::PRIMARY_STATE_INACTIVE);
  REQUIRE(node->trigger_transition(Transition::TRANSITION_ACTIVATE).id() == State::PRIMARY_STATE_ACTIVE);
  REQUIRE(pings_sub->wait_for_publishers(1));

  SECTION("Each ping is a one-beam image of all its samples")
  {
    auto future = pings_sub->expect_next_message();
    REQUIRE(future.wait_for(kMessageTimeout) == std::future_status::ready);
    const RawSonarImage msg = future.get();
    REQUIRE(msg.samples_per_beam == 200);
    REQUIRE(msg.image.data.size() == 200);
    REQUIRE(msg.image.beam_count == 1);
    REQUIRE(msg.header.frame_id == "ping360_link");
  }

  SECTION("The head steps by step_grad between pings")
  {
    auto first_future = pings_sub->expect_next_message();
    REQUIRE(first_future.wait_for(kMessageTimeout) == std::future_status::ready);
    const float first = first_future.get().rx_angles.at(0);
    auto second_future = pings_sub->expect_next_message();
    REQUIRE(second_future.wait_for(kMessageTimeout) == std::future_status::ready);
    const float second = second_future.get().rx_angles.at(0);

    // 100 gradians is a quarter turn; going from 300 to 0 wraps around
    const double step = std::remainder(second - first, 2.0 * M_PI);
    REQUIRE_THAT(step, WithinAbs(gradians_to_radians(100), 1e-5));
  }

  SECTION("A ping with no reply publishes nothing")
  {
    control->answers = false;
    // Let any ping already in flight arrive, then expect silence
    auto in_flight = pings_sub->expect_next_message();
    in_flight.wait_for(std::chrono::milliseconds(200));
    auto future = pings_sub->expect_next_message();
    REQUIRE(future.wait_for(std::chrono::milliseconds(300)) == std::future_status::timeout);
  }

  SECTION("A ping that fails does not stop the sweep")
  {
    control->fails_at_angle = 0;
    auto in_flight = pings_sub->expect_next_message();
    in_flight.wait_for(std::chrono::milliseconds(200));
    auto future = pings_sub->expect_next_message();
    REQUIRE(future.wait_for(kMessageTimeout) == std::future_status::ready);
  }

  SECTION("Cleaning up releases the sonar")
  {
    REQUIRE(node->trigger_transition(Transition::TRANSITION_DEACTIVATE).id() == State::PRIMARY_STATE_INACTIVE);
    REQUIRE(node->trigger_transition(Transition::TRANSITION_CLEANUP).id() == State::PRIMARY_STATE_UNCONFIGURED);
    REQUIRE(control->closed);
  }
}

TEST_CASE_METHOD(TestExecutorFixture, "Ping360Node refuses bad parameters", "[ping360]")
{
  auto control = std::make_shared<SourceControl>();

  SECTION("Too many samples")
  {
    auto node = make_node(control, {{"number_of_samples", 1201}});
    add_node(node);
    REQUIRE(node->trigger_transition(Transition::TRANSITION_CONFIGURE).id() == State::PRIMARY_STATE_UNCONFIGURED);
  }

  SECTION("A range that is not positive")
  {
    auto node = make_node(control, {{"range_m", 0.0}});
    add_node(node);
    REQUIRE(node->trigger_transition(Transition::TRANSITION_CONFIGURE).id() == State::PRIMARY_STATE_UNCONFIGURED);
  }

  SECTION("A gain the sonar does not have")
  {
    auto node = make_node(control, {{"gain_setting", 3}});
    add_node(node);
    REQUIRE(node->trigger_transition(Transition::TRANSITION_CONFIGURE).id() == State::PRIMARY_STATE_UNCONFIGURED);
  }

  SECTION("Fewer samples than the Ping360 takes")
  {
    auto node = make_node(control, {{"number_of_samples", 199}});
    add_node(node);
    REQUIRE(node->trigger_transition(Transition::TRANSITION_CONFIGURE).id() == State::PRIMARY_STATE_UNCONFIGURED);
  }

  SECTION("A range too short for the number of samples")
  {
    auto node = make_node(control, {{"range_m", 0.1}, {"number_of_samples", 200}});
    add_node(node);
    REQUIRE(node->trigger_transition(Transition::TRANSITION_CONFIGURE).id() == State::PRIMARY_STATE_UNCONFIGURED);
  }

  SECTION("A transmit duration the Ping360 cannot do")
  {
    auto node = make_node(control, {{"transmit_duration_us", 0}});
    add_node(node);
    REQUIRE(node->trigger_transition(Transition::TRANSITION_CONFIGURE).id() == State::PRIMARY_STATE_UNCONFIGURED);
  }
}
