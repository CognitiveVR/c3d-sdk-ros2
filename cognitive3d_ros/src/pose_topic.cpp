#include "cognitive3d_ros/pose_topic.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace cognitive3d_ros {
namespace {

// tf2's own tolerance on a rotation's length.
constexpr double kUnitTolerance = 0.01;

// How many poses in a row have to be older than one stamped ahead of the clock before it is dropped
// for them. More than one, so that two publishers taking turns, one with its clock ahead, are left
// as they are: the poses refused then are how that shows.
constexpr int kPosesToOutvoteOneAhead = 3;

// A tf1-style `/map` names the frame tf2 calls `map`, and tf2 refuses the slash.
std::string FrameId(const std::string& frame) {
  return !frame.empty() && frame.front() == '/' ? frame.substr(1) : frame;
}

}  // namespace

bool IsPoseTopicFrame(const std::string& frame) {
  return frame == kPoseTopicFrame || frame == kPoseTopicAttitudeFrame;
}

PoseTopicSource::PoseTopicSource(std::shared_ptr<tf2_ros::Buffer> buffer, std::string topic,
                                 std::string posed_frame, std::string robot_frame)
    : buffer_(std::move(buffer)),
      topic_(std::move(topic)),
      configured_posed_frame_(FrameId(posed_frame)),
      robot_frame_(std::move(robot_frame)) {}

bool PoseTopicSource::Handles(const std::string& type) {
  return type == "geometry_msgs/msg/PoseStamped" ||
         type == "geometry_msgs/msg/PoseWithCovarianceStamped" ||
         type == "nav_msgs/msg/Odometry";
}

const char* PoseTopicSource::HandledTypes() {
  return "geometry_msgs/msg/PoseStamped, geometry_msgs/msg/PoseWithCovarianceStamped or "
         "nav_msgs/msg/Odometry";
}

bool PoseTopicSource::Accept(const geometry_msgs::msg::PoseStamped& message,
                             const rclcpp::Time& now) {
  return Take(message.header, "", message.pose, now);
}

bool PoseTopicSource::Accept(const geometry_msgs::msg::PoseWithCovarianceStamped& message,
                             const rclcpp::Time& now) {
  return Take(message.header, "", message.pose.pose, now);
}

bool PoseTopicSource::Accept(const nav_msgs::msg::Odometry& message, const rclcpp::Time& now) {
  return Take(message.header, message.child_frame_id, message.pose.pose, now);
}

void PoseTopicSource::Reset() {
  reference_frame_.clear();
  posed_frame_.clear();
  last_stamp_ns_ = 0;
  newest_stamp_ns_ = 0;
  accepted_ = 0;
  refused_ = 0;
  last_refusal_.clear();
}

bool PoseTopicSource::Refuse(const std::string& why) {
  ++refused_;
  last_refusal_ = why;
  return false;
}

bool PoseTopicSource::Take(const std_msgs::msg::Header& header, const std::string& child_frame,
                           const geometry_msgs::msg::Pose& pose, const rclcpp::Time& now) {
  const std::string reference = FrameId(header.frame_id);
  if (accepted_ > 0 && reference != reference_frame_) {
    return Refuse("its frame_id is '" + reference + "' and the poses before it were in '" +
                  reference_frame_ + "'");
  }
  const auto& p = pose.position;
  const auto& q = pose.orientation;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
    return Refuse("its position is not finite");
  }
  const double length = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  // Written so that a NaN is refused too.
  if (!(std::fabs(length - 1.0) <= kUnitTolerance)) {
    return Refuse("its orientation is not a rotation: a quaternion of length " +
                  std::to_string(length) + ", not 1");
  }
  std::int64_t stamp_ns =
      static_cast<std::int64_t>(header.stamp.sec) * 1000000000 + header.stamp.nanosec;
  if (stamp_ns == 0) stamp_ns = now.nanoseconds();
  // tf reads a zero stamp as a transform that never moves.
  if (stamp_ns <= 0) return Refuse("it has no stamp, and ROS time is still zero");
  if (stamp_ns == last_stamp_ns_) return true;

  std::string posed = configured_posed_frame_;
  if (posed.empty()) posed = FrameId(child_frame);
  if (posed.empty()) posed = robot_frame_;

  geometry_msgs::msg::TransformStamped attitude;
  attitude.header.stamp.sec = static_cast<std::int32_t>(stamp_ns / 1000000000);
  attitude.header.stamp.nanosec = static_cast<std::uint32_t>(stamp_ns % 1000000000);
  attitude.header.frame_id = posed;
  attitude.child_frame_id = kPoseTopicAttitudeFrame;
  attitude.transform.rotation.x = -q.x / length;
  attitude.transform.rotation.y = -q.y / length;
  attitude.transform.rotation.z = -q.z / length;
  attitude.transform.rotation.w = q.w / length;

  geometry_msgs::msg::TransformStamped origin;
  origin.header.stamp = attitude.header.stamp;
  origin.header.frame_id = kPoseTopicAttitudeFrame;
  origin.child_frame_id = kPoseTopicFrame;
  origin.transform.translation.x = -p.x;
  origin.transform.translation.y = -p.y;
  origin.transform.translation.z = -p.z;
  origin.transform.rotation.w = 1.0;

  // One pose stamped ahead of the clock, from a publisher whose clock was then corrected or from
  // before ROS time was set back, would stay the latest or keep the others out until the clock
  // reached it.
  const bool outdated = stamp_ns < newest_stamp_ns_ && newest_stamp_ns_ > now.nanoseconds();
  outdated_in_a_row_ = outdated ? outdated_in_a_row_ + 1 : 0;
  if (outdated_in_a_row_ >= kPosesToOutvoteOneAhead) {
    // tf drops a link's history when the link turns static, and every other link keeps its own.
    buffer_->setTransform(attitude, topic_, /*is_static=*/true);
    buffer_->setTransform(origin, topic_, /*is_static=*/true);
    newest_stamp_ns_ = 0;
  }
  if (!buffer_->setTransform(attitude, topic_) || !buffer_->setTransform(origin, topic_)) {
    return Refuse("tf refused it: its stamp is older than what tf keeps");
  }
  last_stamp_ns_ = stamp_ns;
  newest_stamp_ns_ = std::max(newest_stamp_ns_, stamp_ns);
  reference_frame_ = reference;
  posed_frame_ = posed;
  ++accepted_;
  return true;
}

}  // namespace cognitive3d_ros
