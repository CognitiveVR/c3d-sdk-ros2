// How the node tells a publisher on `~/events` built against another cognitive3d_ros_msgs: the
// pieces that need no graph. The node's use of them, against publishers on a real graph, is in
// test_session_control.

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <string>

#include "cognitive3d_ros/event_type_check.hpp"

using namespace cognitive3d_ros;

TEST(EventTypeCheck, APublisherKeyIsItsGidInHex) {
  const std::uint8_t gid[] = {0x01, 0xab, 0x00, 0xff};
  EXPECT_EQ(PublisherKey(gid, sizeof gid), "01ab00ff");
  EXPECT_EQ(PublisherKey(gid, 0), "");
}

TEST(EventTypeCheck, ANodeIsNamedFullyOrSaidToBeUnnamed) {
  EXPECT_EQ(PublisherNodeLabel("/", "mission"), "/mission");
  EXPECT_EQ(PublisherNodeLabel("", "mission"), "/mission");
  EXPECT_EQ(PublisherNodeLabel("/robot1", "mission"), "/robot1/mission");
  // What the graph answers for an endpoint whose node it has not been told.
  EXPECT_EQ(PublisherNodeLabel("/", "_NODE_NAME_UNKNOWN_"), "a node the graph does not name");
  EXPECT_EQ(PublisherNodeLabel("", ""), "a node the graph does not name");
}

TEST(EventTypeCheck, TheWarningNamesTheTopicTheNodeTheFixAndTheSeries) {
  const std::string warning =
      MismatchedPublisherWarning("/cognitive3d/events", "/mission", "what showed it");
  EXPECT_NE(warning.find("/cognitive3d/events"), std::string::npos) << warning;
  EXPECT_NE(warning.find("(/mission)"), std::string::npos) << warning;
  EXPECT_NE(warning.find("different version of cognitive3d_ros_msgs"), std::string::npos)
      << warning;
  EXPECT_NE(warning.find("Rebuild it"), std::string::npos) << warning;
  EXPECT_NE(warning.find("(what showed it)"), std::string::npos) << warning;
  EXPECT_NE(warning.find("c3d.event_publishers_mismatched"), std::string::npos) << warning;
  EXPECT_EQ(MismatchedPublisherWarning("/t", "/n", "").find("()"), std::string::npos);
}

#if RCLCPP_VERSION_GTE(21, 0, 0)
namespace {
rosidl_type_hash_t Hash(std::uint8_t version, std::uint8_t fill) {
  rosidl_type_hash_t hash;
  hash.version = version;
  std::memset(hash.value, fill, ROSIDL_TYPE_HASH_SIZE);
  return hash;
}
}  // namespace

TEST(EventTypeCheck, OnlyAKnownHashThatIsNotOursDiffers) {
  const rosidl_type_hash_t own = Hash(1, 0xb7);
  EXPECT_FALSE(TypeHashesDiffer(own, Hash(1, 0xb7)));
  EXPECT_TRUE(TypeHashesDiffer(own, Hash(1, 0xaf)));
  // One byte is enough.
  rosidl_type_hash_t last_byte = Hash(1, 0xb7);
  last_byte.value[ROSIDL_TYPE_HASH_SIZE - 1] = 0x00;
  EXPECT_TRUE(TypeHashesDiffer(own, last_byte));
  // Another hashing standard: the hashes cannot be compared, and the definitions are not known to
  // be the same, so it is not ours.
  EXPECT_TRUE(TypeHashesDiffer(own, Hash(2, 0xb7)));
  // Unset says nothing: a publisher from before Iron, or an RMW that does not fill it in.
  EXPECT_FALSE(TypeHashesDiffer(own, Hash(ROSIDL_TYPE_HASH_VERSION_UNSET, 0x00)));
  EXPECT_FALSE(TypeHashesDiffer(own, Hash(ROSIDL_TYPE_HASH_VERSION_UNSET, 0xaf)));
}

TEST(EventTypeCheck, AHashIsWrittenAsRihsText) {
  std::string ab;
  for (int i = 0; i < ROSIDL_TYPE_HASH_SIZE; ++i) ab += "ab";
  EXPECT_EQ(TypeHashText(Hash(1, 0xab)), "RIHS01_" + ab);
  EXPECT_EQ(TypeHashText(Hash(ROSIDL_TYPE_HASH_VERSION_UNSET, 0)), "unset");
}
#endif
