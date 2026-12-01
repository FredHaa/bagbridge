// Runs the player component in-process and checks what arrives on the ROS2 graph.

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "bagbridge/core/testing.hpp"
#include "bagbridge/ros1_bag_player.hpp"

namespace bagbridge {
namespace {

using namespace std::chrono_literals;

class PlayerTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    test::BagWriter w;
    const auto chatter = w.add_connection({"/chatter", "std_msgs/String", "string data\n"});
    const auto latched = w.add_connection({"/config", "std_msgs/String", "string data\n", true});
    w.write(latched, {50, 0}, test::Ros1Buffer().str("latched").bytes);
    for (std::uint32_t i = 0; i < 5; ++i) {
      w.write(chatter, {50, i * 100'000'000}, test::Ros1Buffer().str("msg " + std::to_string(i)).bytes);
    }
    w.save(dir_ / "chatter.bag");
  }

  std::shared_ptr<Ros1BagPlayer> make_player(double rate) {
    rclcpp::NodeOptions o;
    o.parameter_overrides({{"bag", (dir_ / "chatter.bag").string()}, {"rate", rate}, {"start_delay", 0.3}});
    return std::make_shared<Ros1BagPlayer>(o);
  }

  test::TempDir dir_;
};

TEST_F(PlayerTest, PublishesTranslatedMessagesAndClock) {
  auto listener = std::make_shared<rclcpp::Node>("listener");
  std::vector<std::string> received;
  std::vector<rclcpp::Time> clock;
  auto sub = listener->create_subscription<std_msgs::msg::String>(
      "/chatter", rclcpp::QoS(10).reliable(), [&](const std_msgs::msg::String& m) { received.push_back(m.data); });
  auto clock_sub = listener->create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS(), [&](const rosgraph_msgs::msg::Clock& c) { clock.emplace_back(c.clock); });

  auto player = make_player(4.0);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(player);
  exec.add_node(listener);
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (received.size() < 5 && std::chrono::steady_clock::now() < deadline) exec.spin_some(10ms);

  EXPECT_EQ(received, (std::vector<std::string>{"msg 0", "msg 1", "msg 2", "msg 3", "msg 4"}));
  ASSERT_FALSE(clock.empty());
  EXPECT_TRUE(std::ranges::is_sorted(clock));
  EXPECT_GE(clock.front().seconds(), 50.0);
}

TEST_F(PlayerTest, LatchedTopicReachesLateSubscriber) {
  auto player = make_player(10.0);
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(player);
  const auto until = [&](auto pred) {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (!pred() && std::chrono::steady_clock::now() < deadline) exec.spin_some(10ms);
  };
  // Let playback finish before anyone subscribes.
  const auto played = std::chrono::steady_clock::now() + 1s;
  until([&] { return std::chrono::steady_clock::now() > played; });

  auto late = std::make_shared<rclcpp::Node>("late");
  std::string got;
  auto sub = late->create_subscription<std_msgs::msg::String>(
      "/config", rclcpp::QoS(1).reliable().transient_local(), [&](const std_msgs::msg::String& m) { got = m.data; });
  exec.add_node(late);
  until([&] { return !got.empty(); });
  EXPECT_EQ(got, "latched");
}

TEST_F(PlayerTest, RejectsMissingBagParameter) {
  EXPECT_THROW(std::make_shared<Ros1BagPlayer>(rclcpp::NodeOptions()), std::invalid_argument);
}

}  // namespace
}  // namespace bagbridge
