// Runs the player component in-process and checks what arrives on the ROS2 graph.

#include <gtest/gtest.h>

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_interfaces/srv/burst.hpp>
#include <rosbag2_interfaces/srv/get_rate.hpp>
#include <rosbag2_interfaces/srv/is_paused.hpp>
#include <rosbag2_interfaces/srv/pause.hpp>
#include <rosbag2_interfaces/srv/play_next.hpp>
#include <rosbag2_interfaces/srv/resume.hpp>
#include <rosbag2_interfaces/srv/seek.hpp>
#include <rosbag2_interfaces/srv/set_rate.hpp>
#include <std_msgs/msg/string.hpp>

#include "bagbridge/core/testing.hpp"
#include "bagbridge/ros1_bag_player.hpp"

namespace bagbridge {
namespace {

using namespace std::chrono_literals;
namespace srv = rosbag2_interfaces::srv;
using lifecycle_msgs::msg::State;

class PlayerTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  // /chatter: "msg 0".."msg 4" at 50.0, 50.1, ... 50.4 s; /config (latched) at 50.0 s.
  void SetUp() override {
    test::BagWriter w;
    const auto chatter = w.add_connection({"/chatter", "std_msgs/String", "string data\n"});
    const auto latched = w.add_connection({"/config", "std_msgs/String", "string data\n", true});
    w.write(latched, {50, 0}, test::Ros1Buffer().str("latched").bytes);
    for (std::uint32_t i = 0; i < 5; ++i) {
      w.write(chatter, {50, i * 100'000'000}, test::Ros1Buffer().str("msg " + std::to_string(i)).bytes);
    }
    w.save(dir_ / "chatter.bag");

    listener_ = std::make_shared<rclcpp::Node>("listener");
    sub_ = listener_->create_subscription<std_msgs::msg::String>(
        "/chatter", rclcpp::QoS(10).reliable(), [this](const std_msgs::msg::String& m) { received_.push_back(m.data); });
    exec_.add_node(listener_);
  }

  std::shared_ptr<Ros1BagPlayer> make_player(std::vector<rclcpp::Parameter> extra = {}) {
    std::vector<rclcpp::Parameter> params{{"bag", (dir_ / "chatter.bag").string()}, {"start_delay", 0.3}};
    params.insert(params.end(), extra.begin(), extra.end());
    rclcpp::NodeOptions o;
    o.parameter_overrides(params);
    auto player = std::make_shared<Ros1BagPlayer>(o);
    exec_.add_node(player->get_node_base_interface());
    return player;
  }

  template <typename Pred>
  bool spin_until(Pred pred, std::chrono::milliseconds timeout = 10s) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!pred()) {
      if (std::chrono::steady_clock::now() > deadline) return false;
      exec_.spin_some(10ms);
    }
    return true;
  }
  void spin_for(std::chrono::milliseconds d) {
    const auto until = std::chrono::steady_clock::now() + d;
    spin_until([&] { return std::chrono::steady_clock::now() > until; }, d + 1s);
  }

  /// Calls one of the player's services the way an external tool would.
  template <typename Srv>
  typename Srv::Response call(const std::string& name) {
    return call<Srv>(name, typename Srv::Request());
  }
  template <typename Srv>
  typename Srv::Response call(const std::string& name, const typename Srv::Request& req) {
    auto client = listener_->create_client<Srv>("/ros1_bag_player/" + name);
    EXPECT_TRUE(client->wait_for_service(5s)) << name;
    auto future = client->async_send_request(std::make_shared<typename Srv::Request>(req));
    EXPECT_TRUE(spin_until([&] { return future.wait_for(0s) == std::future_status::ready; })) << name;
    return *future.get();
  }
  bool play_next() { return call<srv::PlayNext>("play_next").success; }
  bool seek(std::int32_t sec, std::uint32_t nsec) {
    srv::Seek::Request req;
    req.time.sec = sec;
    req.time.nanosec = nsec;
    return call<srv::Seek>("seek", req).success;
  }

  test::TempDir dir_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  rclcpp::Node::SharedPtr listener_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  std::vector<std::string> received_;
};

TEST_F(PlayerTest, PublishesTranslatedMessagesAndClock) {
  std::vector<rclcpp::Time> clock;
  auto clock_sub = listener_->create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS(), [&](const rosgraph_msgs::msg::Clock& c) { clock.emplace_back(c.clock); });
  auto player = make_player({{"rate", 4.0}});

  spin_until([&] { return received_.size() >= 5; });
  EXPECT_EQ(received_, (std::vector<std::string>{"msg 0", "msg 1", "msg 2", "msg 3", "msg 4"}));
  ASSERT_FALSE(clock.empty());
  EXPECT_TRUE(std::ranges::is_sorted(clock));
  EXPECT_GE(clock.front().seconds(), 50.0);
}

TEST_F(PlayerTest, LatchedTopicReachesLateSubscriber) {
  auto player = make_player({{"rate", 10.0}});
  spin_for(1s);  // let playback finish before anyone subscribes

  auto late = std::make_shared<rclcpp::Node>("late");
  std::string got;
  auto sub = late->create_subscription<std_msgs::msg::String>(
      "/config", rclcpp::QoS(1).reliable().transient_local(), [&](const std_msgs::msg::String& m) { got = m.data; });
  exec_.add_node(late);
  spin_until([&] { return !got.empty(); });
  EXPECT_EQ(got, "latched");
}

TEST_F(PlayerTest, RejectsMissingBagParameter) {
  EXPECT_THROW(std::make_shared<Ros1BagPlayer>(rclcpp::NodeOptions()), std::invalid_argument);
}

TEST_F(PlayerTest, LifecycleGatesPlayback) {
  auto player = make_player({{"autostart", false}, {"rate", 4.0}, {"start_delay", 0.0}});
  EXPECT_EQ(player->get_current_state().id(), State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(listener_->count_publishers("/chatter"), 0U);

  EXPECT_EQ(player->configure().id(), State::PRIMARY_STATE_INACTIVE);
  spin_until([&] { return listener_->count_publishers("/chatter") == 1; });
  EXPECT_EQ(listener_->count_publishers("/chatter"), 1U);
  spin_for(500ms);
  EXPECT_TRUE(received_.empty()) << "an inactive player must not publish";

  EXPECT_EQ(player->activate().id(), State::PRIMARY_STATE_ACTIVE);
  spin_until([&] { return !received_.empty(); });
  EXPECT_EQ(player->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  const auto when_deactivated = received_.size();
  spin_for(500ms);  // 2 s of bag time at 4x: everything would have played by now
  EXPECT_EQ(received_.size(), when_deactivated);

  EXPECT_EQ(player->activate().id(), State::PRIMARY_STATE_ACTIVE);
  spin_until([&] { return received_.size() >= 5; });
  EXPECT_EQ(received_, (std::vector<std::string>{"msg 0", "msg 1", "msg 2", "msg 3", "msg 4"}));

  // Cleanup releases the bag; a new configure can pick up a different one.
  EXPECT_EQ(player->deactivate().id(), State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(player->cleanup().id(), State::PRIMARY_STATE_UNCONFIGURED);
  player->set_parameter({"bag", (dir_ / "missing.bag").string()});
  EXPECT_EQ(player->configure().id(), State::PRIMARY_STATE_UNCONFIGURED);
  player->set_parameter({"bag", (dir_ / "chatter.bag").string()});
  EXPECT_EQ(player->configure().id(), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(PlayerTest, Rosbag2ServicesStepSeekAndResume) {
  auto player = make_player({{"start_paused", true}, {"start_delay", 0.0}});
  EXPECT_TRUE(call<srv::IsPaused>("is_paused").paused);
  spin_for(300ms);
  EXPECT_TRUE(received_.empty());

  // Messages at the same time go out in ROS1 order: /chatter (connection 0), then /config.
  EXPECT_TRUE(play_next());
  EXPECT_TRUE(play_next());
  EXPECT_TRUE(play_next());
  spin_until([&] { return received_.size() >= 2; });
  EXPECT_EQ(received_, (std::vector<std::string>{"msg 0", "msg 1"}));

  EXPECT_TRUE(seek(50, 300'000'000));
  EXPECT_TRUE(play_next());
  spin_until([&] { return received_.size() >= 3; });
  EXPECT_EQ(received_.back(), "msg 3");
  EXPECT_FALSE(seek(10, 0)) << "before the start of the bag";

  EXPECT_FALSE(call<srv::SetRate>("set_rate", [] {
                 srv::SetRate::Request r;
                 r.rate = 0.0;
                 return r;
               }()).success);
  EXPECT_TRUE(call<srv::SetRate>("set_rate", [] {
                srv::SetRate::Request r;
                r.rate = 2.5;
                return r;
              }()).success);
  EXPECT_DOUBLE_EQ(call<srv::GetRate>("get_rate").rate, 2.5);

  call<srv::Resume>("resume");
  EXPECT_FALSE(call<srv::IsPaused>("is_paused").paused);
  spin_until([&] { return received_.size() >= 4; });
  EXPECT_EQ(received_.back(), "msg 4");
  EXPECT_FALSE(play_next()) << "play_next only works while paused";

  // After the end: seek back and burst the whole bag at once.
  call<srv::Pause>("pause");
  EXPECT_TRUE(seek(50, 0));
  srv::Burst::Request all;
  all.num_messages = 0;
  EXPECT_EQ(call<srv::Burst>("burst", all).actually_burst, 6U);  // 5 x /chatter + /config
  spin_until([&] { return received_.size() >= 9; });
  EXPECT_EQ(std::vector<std::string>(received_.end() - 5, received_.end()),
            (std::vector<std::string>{"msg 0", "msg 1", "msg 2", "msg 3", "msg 4"}));
}

}  // namespace
}  // namespace bagbridge
