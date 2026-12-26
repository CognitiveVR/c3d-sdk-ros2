#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/time.hpp>
#include <tf2_ros/buffer.h>

#include <cstdint>
#include <memory>
#include <string>

namespace cognitive3d_ros {

// The frame the pose topic's poses are given in, in the node's own tf buffer. Not the name in the
// messages, which tf usually has too (`map`, `odom`) with its own, often planar, chain to the
// robot. PoseSampler::reference_frame_label() is the name to show or record.
constexpr const char* kPoseTopicFrame = "cognitive3d_pose_topic";
// Between the posed frame and kPoseTopicFrame; see PoseTopicSource.
constexpr const char* kPoseTopicAttitudeFrame = "cognitive3d_pose_topic_attitude";

// Whether `frame` is one of the two above, which are the node's and no part of the robot.
bool IsPoseTopicFrame(const std::string& frame);

// `pose_topic`: a robot pose that comes from a topic instead of tf, put into the node's tf buffer
// so that everything posed beside it -- the gaze frame, the rig, a camera at its frame's stamp --
// is looked up as it is with a tf reference frame.
//
// tf gives a frame one parent and the robot usually has one already, so the pose goes in inverted,
// with kPoseTopicFrame a CHILD of the frame the topic poses. In two links, the rotation and then
// the translation: tf interpolates each link on its own, and the inverse as one link would swing
// the position off its path between two messages, by more the further the robot is from the origin.
//
// Not thread-safe: used from the node's one callback thread.
class PoseTopicSource {
 public:
  // `posed_frame` is the frame the topic's poses are of. Empty takes an Odometry's own
  // `child_frame_id`, and `robot_frame` for a message that names none.
  PoseTopicSource(std::shared_ptr<tf2_ros::Buffer> buffer, std::string topic,
                  std::string posed_frame, std::string robot_frame);

  // Whether a topic of this message type can be read, and the types that can, as one phrase.
  static bool Handles(const std::string& type);
  static const char* HandledTypes();

  // Each takes one message, `now` being the node's ROS clock, and returns false when it is refused,
  // which last_refusal() explains. A message without a stamp is taken as measured at `now`.
  bool Accept(const geometry_msgs::msg::PoseStamped& message, const rclcpp::Time& now);
  bool Accept(const geometry_msgs::msg::PoseWithCovarianceStamped& message,
              const rclcpp::Time& now);
  bool Accept(const nav_msgs::msg::Odometry& message, const rclcpp::Time& now);

  // Forgets the frames and the counts. For when the buffer is cleared.
  void Reset();
  // The refusal count alone, which is per session.
  void ResetRefusals() { refused_ = 0; }

  const std::string& topic() const { return topic_; }
  // The messages' `header.frame_id`, from the first one taken. A message in another frame is
  // refused until Reset(): two origins in one path would read as the robot jumping between them.
  const std::string& reference_frame() const { return reference_frame_; }
  // The frame the last pose was of.
  const std::string& posed_frame() const { return posed_frame_; }
  std::uint64_t accepted() const { return accepted_; }
  std::uint64_t refused() const { return refused_; }
  const std::string& last_refusal() const { return last_refusal_; }

 private:
  bool Take(const std_msgs::msg::Header& header, const std::string& child_frame,
            const geometry_msgs::msg::Pose& pose, const rclcpp::Time& now);
  bool Refuse(const std::string& why);

  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::string topic_;
  std::string configured_posed_frame_;
  std::string robot_frame_;
  std::string reference_frame_;
  std::string posed_frame_;
  std::int64_t last_stamp_ns_ = 0;
  // ROS time at the last message, and whether it has gone backwards since a pose was put in order.
  // A stamp ahead of the clock is no sign of that: a publisher's clock can be ahead for good.
  std::int64_t last_now_ns_ = 0;
  bool clock_set_back_ = false;
  std::uint64_t accepted_ = 0;
  std::uint64_t refused_ = 0;
  std::string last_refusal_;
};

}  // namespace cognitive3d_ros
