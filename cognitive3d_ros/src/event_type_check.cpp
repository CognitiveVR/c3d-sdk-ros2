#include "cognitive3d_ros/event_type_check.hpp"

#include <cstdio>
#include <cstring>

#include "c3d/version.hpp"

namespace cognitive3d_ros {

std::string PublisherKey(const std::uint8_t* gid, std::size_t size) {
  std::string key;
  key.reserve(size * 2);
  char byte[3];
  for (std::size_t i = 0; i < size; ++i) {
    std::snprintf(byte, sizeof byte, "%02x", gid[i]);
    key += byte;
  }
  return key;
}

std::string PublisherNodeLabel(const std::string& node_namespace, const std::string& node_name) {
  // What rmw_dds_common answers for an endpoint whose participant has not told it the node's name.
  if (node_name.empty() || node_name == "_NODE_NAME_UNKNOWN_") {
    return "a node the graph does not name";
  }
  if (node_namespace.empty() || node_namespace == "/") return "/" + node_name;
  return node_namespace + "/" + node_name;
}

std::string MismatchedPublisherWarning(const std::string& topic, const std::string& node_label,
                                       const std::string& detail) {
  return "a publisher on " + topic + " (" + node_label +
         ") was built against a different version of cognitive3d_ros_msgs than this node, which "
         "has the one from " + std::string(c3d::kSdkVersion) +
         ": depending on the RMW its events are lost, or recorded without the fields the two "
         "versions do not share" +
         (detail.empty() ? std::string() : " (" + detail + ")") +
         ". Rebuild it against the cognitive3d_ros_msgs installed with this node, or for a Python "
         "publisher install that package where it runs; a publisher newer than this node needs "
         "the node upgraded instead. Counted in "
         "c3d.event_publishers_mismatched; not warned about again this session.";
}

#if RCLCPP_VERSION_GTE(21, 0, 0)
bool TypeHashesDiffer(const rosidl_type_hash_t& own, const rosidl_type_hash_t& theirs) {
  if (theirs.version == ROSIDL_TYPE_HASH_VERSION_UNSET) return false;
  if (theirs.version != own.version) return true;
  return std::memcmp(theirs.value, own.value, ROSIDL_TYPE_HASH_SIZE) != 0;
}

std::string TypeHashText(const rosidl_type_hash_t& hash) {
  if (hash.version == ROSIDL_TYPE_HASH_VERSION_UNSET) return "unset";
  char prefix[16];
  std::snprintf(prefix, sizeof prefix, "RIHS%02x_", static_cast<unsigned>(hash.version));
  return prefix + PublisherKey(hash.value, ROSIDL_TYPE_HASH_SIZE);
}
#endif

}  // namespace cognitive3d_ros
