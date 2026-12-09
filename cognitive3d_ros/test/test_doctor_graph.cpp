// topics/qos against real publishers on a real graph: what the RMW reports for each publisher's
// profile, read the way doctor reads it, through to the verdict and the fix it prints.
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <cstdlib>
#include <filesystem>

#include <gtest/gtest.h>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>

#include "cognitive3d_ros/doctor.hpp"
#include "cognitive3d_ros/h264_camera.hpp"
#include "cognitive3d_ros/media_config.hpp"
#include "cognitive3d_ros/node.hpp"
#include "cognitive3d_ros/run_doctor.hpp"
#include "cognitive3d_ros/topic_plan.hpp"
#include "hidden_type_support.hpp"

using cognitive3d_ros::doctor::Check;
using cognitive3d_ros::doctor::Severity;

namespace {

class TopicQosOnTheGraph : public ::testing::Test {
 protected:
  void SetUp() override { observer_ = std::make_shared<rclcpp::Node>("doctor_observer"); }

  // A node of its own per publisher, named, so the check has a node to name.
  void Publish(const std::string& node_name, const std::string& topic, const rclcpp::QoS& qos) {
    auto node = std::make_shared<rclcpp::Node>(node_name);
    publishers_.push_back(node->create_publisher<std_msgs::msg::String>(topic, qos));
    nodes_.push_back(node);
  }

  // The verdict once every publisher is discovered, which is what doctor's waits buy it.
  Check Verdict(const std::string& topic, const cognitive3d_ros::TopicRule& rule) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    std::vector<rclcpp::TopicEndpointInfo> found;
    while (std::chrono::steady_clock::now() < deadline) {
      found = observer_->get_publishers_info_by_topic(topic);
      if (found.size() >= publishers_.size()) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    EXPECT_EQ(found.size(), publishers_.size()) << "discovery did not finish";
    return cognitive3d_ros::doctor::CheckTopicQos(
        {cognitive3d_ros::TopicQosFor(topic, found, rule)});
  }

  static cognitive3d_ros::TopicRule Rule(const std::string& key) {
    cognitive3d_ros::TopicRule rule;
    rule.config_key = "topic_config." + key;
    return rule;
  }

  std::shared_ptr<rclcpp::Node> observer_;
  std::vector<std::shared_ptr<rclcpp::Node>> nodes_;
  std::vector<rclcpp::PublisherBase::SharedPtr> publishers_;
};

bool Says(const Check& check, const std::string& text) {
  return (check.detail + " " + check.remedy).find(text) != std::string::npos;
}

}  // namespace

// The stock ros2_control case: a transient-local broadcaster and a volatile publisher on one topic.
TEST_F(TopicQosOnTheGraph, PublishersThatDisagreeOnDurabilityAreEachNamed) {
  const std::string topic = "/doctor_graph/joint_states";
  Publish("joint_state_broadcaster", topic, rclcpp::QoS(10).reliable().transient_local());
  Publish("joint_state_publisher", topic, rclcpp::QoS(10).reliable().durability_volatile());

  const Check check = Verdict(topic, Rule("doctor_graph.joint_states"));
  EXPECT_EQ(check.severity, Severity::kAdvisory);
  EXPECT_TRUE(Says(check, "/joint_state_broadcaster reliable/transient_local")) << check.detail;
  EXPECT_TRUE(Says(check, "/joint_state_publisher reliable/volatile")) << check.detail;
  EXPECT_TRUE(Says(check, "Set topic_config.doctor_graph.joint_states.qos.durability: volatile "
                          "to match a volatile publisher."))
      << check.remedy;

  // Pinned by the override the check names, either discovery order requests the same profile.
  cognitive3d_ros::TopicRule pinned = Rule("doctor_graph.joint_states");
  pinned.qos.durability = "volatile";
  const Check settled = Verdict(topic, pinned);
  EXPECT_EQ(settled.severity, Severity::kOk);
  EXPECT_TRUE(Says(settled, topic + ": its publishers disagree on durability")) << settled.detail;
  EXPECT_TRUE(Says(settled, "and your override (topic_config.doctor_graph.joint_states.qos."
                            "durability: volatile) reaches every one"))
      << settled.detail;
  EXPECT_FALSE(Says(settled, "topic(s) agree")) << settled.detail;
}

TEST_F(TopicQosOnTheGraph, PublishersThatDisagreeOnReliabilityAreEachNamed) {
  const std::string topic = "/doctor_graph/scan";
  Publish("lidar_driver", topic, rclcpp::QoS(10).best_effort());
  Publish("scan_relay", topic, rclcpp::QoS(10).reliable());

  const Check check = Verdict(topic, Rule("doctor_graph.scan"));
  EXPECT_EQ(check.severity, Severity::kAdvisory);
  EXPECT_TRUE(Says(check, "/lidar_driver best_effort/volatile")) << check.detail;
  EXPECT_TRUE(Says(check, "/scan_relay reliable/volatile")) << check.detail;
  EXPECT_TRUE(Says(check, "Set topic_config.doctor_graph.scan.qos.reliability: best_effort to "
                          "match a best-effort publisher."))
      << check.remedy;
}

TEST_F(TopicQosOnTheGraph, PublishersThatAgreePass) {
  const std::string topic = "/doctor_graph/odom";
  Publish("odometry_a", topic, rclcpp::QoS(10).reliable().transient_local());
  Publish("odometry_b", topic, rclcpp::QoS(5).reliable().transient_local());

  const Check check = Verdict(topic, Rule("doctor_graph.odom"));
  EXPECT_EQ(check.name, "topics/qos");
  EXPECT_EQ(check.severity, Severity::kOk) << check.detail;
}

// camera/<name>'s probe as doctor runs it, against a real node and real publishers: an h264 camera
// is subscribed with the QoS the node subscribes it with (its own reliable, two-second-deep
// defaults, not what the publisher offers), and one whose type support this host lacks is refused
// naming what to install, as the node refuses it at discovery, rather than reported as publishing
// no frame_id.
TEST(DoctorMediaProbe, AnH264CameraIsProbedWithItsOwnQosAndItsTypeSupportChecked) {
  namespace fs = std::filesystem;
  const fs::path dir =
      fs::temp_directory_path() / ("c3d_doctor_probe_" + std::to_string(::getpid()));
  fs::create_directories(dir);
  ::setenv("C3D_APPLICATION_API_KEY", "K", 1);
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"scene_id", std::string("a1b2c3d4-0000-4000-8000-000000000001")},
      {"scene_version", std::string("1")},
      {"device_id", std::string("robot")},
      {"spool_dir", dir.string()},
      {"protocol", std::string("http")},
      {"gateway", std::string("127.0.0.1:1")},
      {"pose_convention", std::string("unity")},
      {"remote_variables", false},
      {"auto_start_session", false},
      {"dry_run", true},
      {"cameras", std::vector<std::string>{"wrist", "pkt"}},
      {"camera.wrist.topic", std::string("/doctor_probe/video")},
      {"camera.wrist.mode", std::string("h264")},
      {"camera.wrist.camera_info_topic", std::string("")},
      {"camera.pkt.topic", std::string("/doctor_probe/packet")},
      {"camera.pkt.mode", std::string("h264")},
      {"camera.pkt.camera_info_topic", std::string("")},
  });
  auto node = std::make_shared<cognitive3d_ros::Cognitive3DNode>(options);
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
      << node->configure_error();

  // Made while every type support loads, as on the camera's own host, and offering keep_last(10).
  auto publishers = std::make_shared<rclcpp::Node>("doctor_probe_publishers");
  auto video = publishers->create_generic_publisher(
      "/doctor_probe/video", cognitive3d_ros::kFoxgloveCompressedVideoType,
      rclcpp::QoS(10).reliable());
  auto packets = publishers->create_generic_publisher(
      "/doctor_probe/packet", cognitive3d_ros::kFfmpegPacketType, rclcpp::QoS(10).reliable());
  const auto on_graph = [&node](const std::string& topic) {
    for (const auto& entry : node->get_topic_names_and_types()) {
      if (entry.first == topic) return true;
    }
    return false;
  };
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
  while (!(on_graph("/doctor_probe/video") && on_graph("/doctor_probe/packet")) &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  ASSERT_TRUE(on_graph("/doctor_probe/video") && on_graph("/doctor_probe/packet"))
      << "discovery did not finish";

  const HiddenTypeSupport hidden("ffmpeg_image_transport_msgs");
  ASSERT_NE(cognitive3d_ros::MissingTypeSupport(cognitive3d_ros::kFfmpegPacketType), "")
      << "the type support was not hidden, so this test would show nothing";
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  auto buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  std::vector<cognitive3d_ros::doctor::CameraFovFacts> fovs;
  bool abandoned = false;
  const auto facts = cognitive3d_ros::ProbeMediaSensors(
      node, executor, buffer, "map", &fovs, 1.0, 1ull << 30, [] { return false; }, &abandoned);
  executor.remove_node(node->get_node_base_interface());
  EXPECT_FALSE(abandoned);
  ASSERT_EQ(facts.size(), 2u);

  const cognitive3d_ros::doctor::MediaSensorFacts& wrist = facts[0];
  EXPECT_EQ(wrist.name, "wrist");
  EXPECT_TRUE(wrist.type_handled);
  EXPECT_EQ(wrist.subscribe_problem, "");
  EXPECT_EQ(wrist.qos, "reliable/volatile/keep_last(60)");

  const cognitive3d_ros::doctor::MediaSensorFacts& pkt = facts[1];
  EXPECT_EQ(pkt.name, "pkt");
  EXPECT_EQ(pkt.type, cognitive3d_ros::kFfmpegPacketType);
  EXPECT_TRUE(pkt.type_handled);
  EXPECT_EQ(pkt.subscribe_problem.rfind("the type support for "
                                        "ffmpeg_image_transport_msgs/msg/FFMPEGPacket is not "
                                        "installed on this host",
                                        0),
            0u)
      << pkt.subscribe_problem;
  const Check check = cognitive3d_ros::doctor::CheckMediaSensor(pkt);
  EXPECT_EQ(check.severity, Severity::kFatal);
  EXPECT_NE(check.detail.find("`sudo apt install ros-$ROS_DISTRO-ffmpeg-image-transport-msgs`"),
            std::string::npos)
      << check.detail;
  EXPECT_EQ(check.detail.find("frame_id"), std::string::npos) << check.detail;
  EXPECT_EQ(packets->get_subscription_count(), 0u);

  node.reset();
  std::error_code ec;
  fs::remove_all(dir, ec);
}

// A probe whose subscription throws for any other reason reports that error as itself, as the node
// would fail to subscribe with it, rather than as a sensor that published nothing. A lidar's type
// is not checked before it is subscribed, so its type support hidden makes the subscription throw.
TEST(DoctorMediaProbe, ASubscriptionThatThrowsIsReportedWithItsOwnError) {
  namespace fs = std::filesystem;
  const fs::path dir =
      fs::temp_directory_path() / ("c3d_doctor_probe_throws_" + std::to_string(::getpid()));
  fs::create_directories(dir);
  ::setenv("C3D_APPLICATION_API_KEY", "K", 1);
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"scene_id", std::string("a1b2c3d4-0000-4000-8000-000000000001")},
      {"scene_version", std::string("1")},
      {"device_id", std::string("robot")},
      {"spool_dir", dir.string()},
      {"protocol", std::string("http")},
      {"gateway", std::string("127.0.0.1:1")},
      {"pose_convention", std::string("unity")},
      {"remote_variables", false},
      {"auto_start_session", false},
      {"dry_run", true},
      {"lidars", std::vector<std::string>{"front"}},
      {"lidar.front.topic", std::string("/doctor_probe_throws/scan")},
  });
  auto node = std::make_shared<cognitive3d_ros::Cognitive3DNode>(options);
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE)
      << node->configure_error();

  auto publishers = std::make_shared<rclcpp::Node>("doctor_probe_throws_publishers");
  auto scans = publishers->create_generic_publisher(
      "/doctor_probe_throws/scan", "sensor_msgs/msg/LaserScan", rclcpp::QoS(10));
  const auto on_graph = [&node](const std::string& topic) {
    for (const auto& entry : node->get_topic_names_and_types()) {
      if (entry.first == topic) return true;
    }
    return false;
  };
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
  while (!on_graph("/doctor_probe_throws/scan") && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  ASSERT_TRUE(on_graph("/doctor_probe_throws/scan")) << "discovery did not finish";

  const HiddenTypeSupport hidden("sensor_msgs");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  auto buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  std::vector<cognitive3d_ros::doctor::CameraFovFacts> fovs;
  bool abandoned = false;
  const auto facts = cognitive3d_ros::ProbeMediaSensors(
      node, executor, buffer, "map", &fovs, 1.0, 1ull << 30, [] { return false; }, &abandoned);
  executor.remove_node(node->get_node_base_interface());
  ASSERT_EQ(facts.size(), 1u);

  const cognitive3d_ros::doctor::MediaSensorFacts& front = facts[0];
  EXPECT_EQ(front.kind, "lidar");
  EXPECT_TRUE(front.type_handled);
  ASSERT_NE(front.subscribe_problem, "") << "the subscription's error was swallowed";
  EXPECT_EQ(front.subscribe_problem.find("is not installed on this host"), std::string::npos)
      << "a lidar's type support is not checked first, so this is the subscription's own error: "
      << front.subscribe_problem;
  const Check check = cognitive3d_ros::doctor::CheckMediaSensor(front);
  EXPECT_EQ(check.severity, Severity::kFatal);
  EXPECT_NE(check.detail.find("/doctor_probe_throws/scan [sensor_msgs/msg/LaserScan] cannot be "
                              "subscribed to: " +
                              front.subscribe_problem),
            std::string::npos)
      << check.detail;
  EXPECT_EQ(scans->get_subscription_count(), 0u);

  node.reset();
  std::error_code ec;
  fs::remove_all(dir, ec);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
