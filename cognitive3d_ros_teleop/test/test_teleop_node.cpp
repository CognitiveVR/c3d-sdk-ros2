// The real node on a real graph, with a transport made of function calls: what an operator's
// requests and commands turn into on the command topic, and what the node refuses to start with.
#include <gtest/gtest.h>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "cognitive3d_ros_teleop/protocol.hpp"
#include "cognitive3d_ros_teleop/teleop_node.hpp"

namespace teleop = cognitive3d_ros_teleop;
using namespace std::chrono_literals;

namespace {

// What the node was handed, and what it sent, shared with the test that outlives the transport.
struct FakeLink {
  std::mutex mutex;
  teleop::TransportHandlers handlers;
  bool joined = false;
  std::string url, token;
  std::vector<std::string> status;
  int rgba_width = 0, rgba_height = 0;
  std::vector<std::uint8_t> rgba;
};

class FakeTransport : public teleop::Transport {
 public:
  explicit FakeTransport(std::shared_ptr<FakeLink> link) : link_(std::move(link)) {}
  bool Connect(const std::string& url, const std::string& token, std::string*) override {
    std::lock_guard<std::mutex> lock(link_->mutex);
    link_->url = url;
    link_->token = token;
    link_->joined = true;
    return true;
  }
  void Disconnect() override {
    std::lock_guard<std::mutex> lock(link_->mutex);
    link_->joined = false;
  }
  bool up() const override {
    std::lock_guard<std::mutex> lock(link_->mutex);
    return link_->joined;
  }
  std::string room() const override { return "robot-7"; }
  std::string identity() const override { return "robot:7"; }
  void SendStatus(const std::string& json) override {
    std::lock_guard<std::mutex> lock(link_->mutex);
    link_->status.push_back(json);
  }
  bool SendRgba(int width, int height, const std::uint8_t* rgba, std::size_t size,
                std::int64_t) override {
    std::lock_guard<std::mutex> lock(link_->mutex);
    link_->rgba_width = width;
    link_->rgba_height = height;
    link_->rgba.assign(rgba, rgba + size);
    return true;
  }
  bool SendH264(int, int, const std::uint8_t*, std::size_t, bool, std::int64_t) override {
    return true;
  }

 private:
  std::shared_ptr<FakeLink> link_;
};

class TeleopNodeTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    setenv(teleop::kTokenEnv, "a-token", 1);
    unsetenv(teleop::kTokenFileEnv);
    link_ = std::make_shared<FakeLink>();
    helper_ = std::make_shared<rclcpp::Node>("teleop_test_helper");
    twist_sub_ = helper_->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(10).reliable(),
        [this](const geometry_msgs::msg::Twist::ConstSharedPtr& m) { twists_.push_back(*m); });
  }

  void TearDown() override {
    executor_.reset();
    node_.reset();
    twist_sub_.reset();
    helper_.reset();
  }

  std::vector<rclcpp::Parameter> Parameters() {
    return {rclcpp::Parameter("server_url", "wss://teleop.example"),
            rclcpp::Parameter("max_linear_x_mps", 0.4),
            rclcpp::Parameter("max_linear_accel_mps2", 0.0),
            rclcpp::Parameter("recorder_node", "")};
  }

  std::shared_ptr<teleop::TeleopNode> Make(const std::vector<rclcpp::Parameter>& parameters) {
    rclcpp::NodeOptions options;
    options.parameter_overrides(parameters);
    return std::make_shared<teleop::TeleopNode>(
        options, [this](const teleop::TransportHandlers& handlers, const teleop::VideoSettings&) {
          link_->handlers = handlers;
          return std::make_unique<FakeTransport>(link_);
        });
  }

  void Start(const std::vector<rclcpp::Parameter>& parameters) {
    node_ = Make(parameters);
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_->add_node(helper_);
    ASSERT_TRUE(SpinUntil([this] {
      std::lock_guard<std::mutex> lock(link_->mutex);
      return link_->joined;
    }));
  }

  bool SpinUntil(const std::function<bool()>& done, std::chrono::milliseconds limit = 5s) {
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (std::chrono::steady_clock::now() < deadline) {
      executor_->spin_some(10ms);
      if (done()) return true;
      std::this_thread::sleep_for(2ms);
    }
    return done();
  }

  void SpinFor(std::chrono::milliseconds time) {
    SpinUntil([] { return false; }, time);
  }

  teleop::RequestReply Request(const char* method, const std::string& identity) {
    return link_->handlers.on_request(method, identity, "{}");
  }

  void Send(const std::string& identity, float x) {
    teleop::Command command;
    command.flags = teleop::kCommandFlagEnable;
    command.seq = ++seq_;
    command.sent_ms = static_cast<std::uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
    command.linear_x = x;
    const std::string bytes = teleop::SerializeCommand(command);
    link_->handlers.on_command(identity, reinterpret_cast<const std::uint8_t*>(bytes.data()),
                               bytes.size());
  }

  // Sends commands for `time`, at the rate an operator's client does.
  void Drive(const std::string& identity, float x, std::chrono::milliseconds time) {
    const auto deadline = std::chrono::steady_clock::now() + time;
    while (std::chrono::steady_clock::now() < deadline) {
      Send(identity, x);
      SpinFor(50ms);
    }
  }

  std::shared_ptr<FakeLink> link_;
  std::shared_ptr<rclcpp::Node> helper_;
  std::shared_ptr<teleop::TeleopNode> node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
  std::vector<geometry_msgs::msg::Twist> twists_;
  std::uint32_t seq_ = 0;
};

}  // namespace

TEST_F(TeleopNodeTest, JoinsWithTheEnvironmentsTokenAndStaysSilent) {
  Start(Parameters());
  EXPECT_EQ(link_->url, "wss://teleop.example");
  EXPECT_EQ(link_->token, "a-token");
  // Commands from someone who never took the lease move nothing and publish nothing.
  Drive("mallory", 1.0f, 300ms);
  EXPECT_TRUE(twists_.empty());
}

TEST_F(TeleopNodeTest, TheHoldersCommandsReachTheTopicScaledAndStopWhenTheyStop) {
  Start(Parameters());
  const teleop::RequestReply reply = Request(teleop::kAcquireMethod, "alice");
  ASSERT_TRUE(reply.ok) << reply.text;
  EXPECT_EQ(reply.text, "{\"holder\":\"alice\"}");
  EXPECT_FALSE(Request(teleop::kAcquireMethod, "bob").ok);

  Drive("alice", 1.0f, 400ms);
  ASSERT_FALSE(twists_.empty());
  EXPECT_DOUBLE_EQ(twists_.back().linear.x, 0.4);
  for (const auto& twist : twists_) EXPECT_LE(twist.linear.x, 0.4);

  // The operator's client goes away without a word: the node says zero by itself.
  twists_.clear();
  ASSERT_TRUE(SpinUntil([this] { return !twists_.empty() && twists_.back().linear.x == 0.0; }, 2s));

  // The status an operator reads says so, and carries what it needs to measure the round trip.
  link_->status.clear();
  ASSERT_TRUE(SpinUntil([this] {
    std::lock_guard<std::mutex> lock(link_->mutex);
    return !link_->status.empty();
  }));
  const std::string status = link_->status.back();
  EXPECT_NE(status.find("\"state\":\"deadman\""), std::string::npos) << status;
  EXPECT_NE(status.find("\"holder\":\"alice\""), std::string::npos) << status;
  EXPECT_NE(status.find("\"ack\":{\"seq\":" + std::to_string(seq_)), std::string::npos) << status;
  EXPECT_NE(status.find("\"linear_x_mps\":0.4000"), std::string::npos) << status;
}

TEST_F(TeleopNodeTest, AMalformedCommandIsCountedAndMovesNothing) {
  Start(Parameters());
  ASSERT_TRUE(Request(teleop::kAcquireMethod, "alice").ok);
  const std::uint8_t junk[5] = {1, 2, 3, 4, 5};
  link_->handlers.on_command("alice", junk, sizeof(junk));
  SpinFor(300ms);
  for (const auto& twist : twists_) EXPECT_DOUBLE_EQ(twist.linear.x, 0.0);
  ASSERT_TRUE(SpinUntil([this] {
    std::lock_guard<std::mutex> lock(link_->mutex);
    return !link_->status.empty() &&
           link_->status.back().find("\"malformed\":1") != std::string::npos;
  }));
}

TEST_F(TeleopNodeTest, TheLocalStopTopicLatchesAndOnlyTheServiceClearsIt) {
  Start(Parameters());
  ASSERT_TRUE(Request(teleop::kAcquireMethod, "alice").ok);
  Drive("alice", 1.0f, 200ms);
  ASSERT_FALSE(twists_.empty());
  EXPECT_GT(twists_.back().linear.x, 0.0);

  auto stop_pub = helper_->create_publisher<std_msgs::msg::Bool>("cognitive3d_teleop/stop",
                                                                rclcpp::QoS(10).reliable());
  ASSERT_TRUE(SpinUntil([&] { return stop_pub->get_subscription_count() > 0; }));
  std_msgs::msg::Bool stop;
  stop.data = true;
  stop_pub->publish(stop);
  ASSERT_TRUE(SpinUntil([this] { return !Request(teleop::kAcquireMethod, "alice").ok; }));
  twists_.clear();
  Drive("alice", 1.0f, 200ms);
  for (const auto& twist : twists_) EXPECT_DOUBLE_EQ(twist.linear.x, 0.0);

  // `false` on the topic is not a clear.
  stop.data = false;
  stop_pub->publish(stop);
  SpinFor(200ms);
  EXPECT_FALSE(Request(teleop::kAcquireMethod, "alice").ok);

  auto clear = helper_->create_client<std_srvs::srv::Trigger>("cognitive3d_teleop/clear_stop");
  ASSERT_TRUE(SpinUntil([&] { return clear->service_is_ready(); }));
  auto future = clear->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_TRUE(SpinUntil(
      [&] { return future.wait_for(0s) == std::future_status::ready; }));
  EXPECT_TRUE(future.get()->success);
  // Cleared, the robot still does nothing until someone takes control again.
  twists_.clear();
  Drive("alice", 1.0f, 200ms);
  for (const auto& twist : twists_) EXPECT_DOUBLE_EQ(twist.linear.x, 0.0);
  EXPECT_TRUE(Request(teleop::kAcquireMethod, "alice").ok);
}

TEST_F(TeleopNodeTest, ALinkDropStopsTheRobotAndFreesTheLease) {
  Start(Parameters());
  ASSERT_TRUE(Request(teleop::kAcquireMethod, "alice").ok);
  Drive("alice", 1.0f, 200ms);
  link_->handlers.on_link(false, "reconnecting");
  twists_.clear();
  Drive("alice", 1.0f, 200ms);
  ASSERT_FALSE(twists_.empty());
  for (const auto& twist : twists_) EXPECT_DOUBLE_EQ(twist.linear.x, 0.0);
  EXPECT_TRUE(Request(teleop::kAcquireMethod, "bob").ok);
}

TEST_F(TeleopNodeTest, AnImageReachesTheTransportAsRgba) {
  auto parameters = Parameters();
  parameters.emplace_back("camera.topic", "camera/image_raw");
  Start(parameters);
  auto image_pub = helper_->create_publisher<sensor_msgs::msg::Image>(
      "camera/image_raw", rclcpp::QoS(1).best_effort());
  sensor_msgs::msg::Image image;
  image.width = 2;
  image.height = 1;
  image.encoding = "bgr8";
  // A row padded past its pixels, as drivers send: blue then red.
  image.step = 8;
  image.data = {255, 0, 0, 0, 0, 255, 9, 9};
  ASSERT_TRUE(SpinUntil(
      [&] {
        image_pub->publish(image);
        std::lock_guard<std::mutex> lock(link_->mutex);
        return !link_->rgba.empty();
      },
      10s));
  EXPECT_EQ(link_->rgba_width, 2);
  EXPECT_EQ(link_->rgba_height, 1);
  EXPECT_EQ(link_->rgba, (std::vector<std::uint8_t>{0, 0, 255, 255, 255, 0, 0, 255}));
}

TEST_F(TeleopNodeTest, TakingControlMarksTheRecordedSessionsLobby) {
  // Stands in for cognitive3d_ros's node, which owns a `lobby_id` parameter.
  auto recorder = std::make_shared<rclcpp::Node>("cognitive3d");
  recorder->declare_parameter<std::string>("lobby_id", "");
  auto parameters = Parameters();
  parameters.back() = rclcpp::Parameter("recorder_node", "/cognitive3d");
  Start(parameters);
  executor_->add_node(recorder);
  SpinFor(500ms);
  ASSERT_TRUE(Request(teleop::kAcquireMethod, "alice").ok);
  ASSERT_TRUE(SpinUntil(
      [&] { return !recorder->get_parameter("lobby_id").as_string().empty(); }, 10s));
  const std::string lobby = recorder->get_parameter("lobby_id").as_string();
  EXPECT_EQ(lobby.rfind("teleop-robot-7-", 0), 0u) << lobby;
  // The operator is told the same id, to put on its own session.
  ASSERT_TRUE(SpinUntil([&] {
    std::lock_guard<std::mutex> lock(link_->mutex);
    return !link_->status.empty() &&
           link_->status.back().find("\"lobby_id\":\"" + lobby + "\"") != std::string::npos;
  }));
  executor_->remove_node(recorder);
}

TEST_F(TeleopNodeTest, RefusesAConfigurationItCannotRunSafely) {
  const auto message = [this](std::vector<rclcpp::Parameter> parameters) -> std::string {
    try {
      Make(parameters);
    } catch (const std::runtime_error& e) {
      return e.what();
    }
    return "";
  };
  auto parameters = Parameters();
  parameters[0] = rclcpp::Parameter("server_url", "");
  EXPECT_NE(message(parameters).find("server_url"), std::string::npos);
  parameters[0] = rclcpp::Parameter("server_url", "ws://teleop.example");
  EXPECT_NE(message(parameters).find("unencrypted"), std::string::npos);
  parameters[0] = rclcpp::Parameter("server_url", "ws://localhost:7880");
  EXPECT_EQ(message(parameters), "");

  // A token in a params file is refused, and the refusal does not repeat it.
  parameters = Parameters();
  parameters.emplace_back("token", "sekrit-value");
  const std::string refused = message(parameters);
  EXPECT_NE(refused.find("never a parameter"), std::string::npos) << refused;
  EXPECT_EQ(refused.find("sekrit-value"), std::string::npos);

  parameters = Parameters();
  parameters.emplace_back("max_yaw_rate_radps", 60.0);
  EXPECT_NE(message(parameters).find("max_yaw_rate_radps"), std::string::npos);

  unsetenv(teleop::kTokenEnv);
  EXPECT_NE(message(Parameters()).find(teleop::kTokenEnv), std::string::npos);
}

TEST(TeleopHelpers, ServerUrl) {
  std::string why;
  EXPECT_TRUE(teleop::CheckServerUrl("wss://a.example", false, &why));
  EXPECT_TRUE(teleop::CheckServerUrl("ws://127.0.0.1:7880", false, &why));
  EXPECT_TRUE(teleop::CheckServerUrl("ws://[::1]:7880/x", false, &why));
  EXPECT_FALSE(teleop::CheckServerUrl("ws://localhost.evil.example", false, &why));
  EXPECT_FALSE(teleop::CheckServerUrl("ws://10.0.0.5:7880", false, &why));
  EXPECT_TRUE(teleop::CheckServerUrl("ws://10.0.0.5:7880", true, &why));
  EXPECT_FALSE(teleop::CheckServerUrl("https://a.example", true, &why));
}

TEST(TeleopHelpers, ImageToRgbaRefusesWhatItCannotRead) {
  std::vector<std::uint8_t> rgba;
  std::string why;
  const std::uint8_t pixels[6] = {1, 2, 3, 4, 5, 6};
  EXPECT_TRUE(teleop::ImageToRgba("rgb8", 2, 1, 6, pixels, 6, &rgba, &why));
  EXPECT_EQ(rgba, (std::vector<std::uint8_t>{1, 2, 3, 255, 4, 5, 6, 255}));
  EXPECT_TRUE(teleop::ImageToRgba("mono8", 2, 1, 2, pixels, 2, &rgba, &why));
  EXPECT_EQ(rgba, (std::vector<std::uint8_t>{1, 1, 1, 255, 2, 2, 2, 255}));
  EXPECT_FALSE(teleop::ImageToRgba("yuv422", 2, 1, 4, pixels, 4, &rgba, &why));
  // Says it is two rows and carries one.
  EXPECT_FALSE(teleop::ImageToRgba("rgb8", 2, 2, 6, pixels, 6, &rgba, &why));
  EXPECT_FALSE(teleop::ImageToRgba("rgb8", 2, 1, 3, pixels, 6, &rgba, &why));
}
