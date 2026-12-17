#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include <rclcpp/version.h>

#if RCLCPP_VERSION_GTE(21, 0, 0)
#include <rosidl_runtime_c/type_hash.h>
#endif

namespace cognitive3d_ros {

// Telling a publisher on `~/events` built against another `cognitive3d_ros_msgs` from one built
// against this node's. Its type has the same name and a different definition, and what happens to
// its events depends on the RMW: Fast DDS matches the two and drops every message it cannot read,
// without a word; Cyclone DDS delivers them with the fields the publisher lacks left empty; Zenoh
// never matches them at all. No RMW raises the incompatible-type event for it. So the node looks
// for itself: from Iron on, at the type hash every publisher carries on the graph; on Humble,
// whose graph carries none, at whether a message's bytes read as this node's Event.

// A publisher's gid as text, the key a publisher is counted under once per session.
std::string PublisherKey(const std::uint8_t* gid, std::size_t size);

// How a warning names a publisher's node: its fully qualified name, or a phrase saying the graph
// gave none, which it does not for some RMWs and for a node the graph has not yet named.
std::string PublisherNodeLabel(const std::string& node_namespace, const std::string& node_name);

// The warning, one per publisher per session. `detail` says what showed it, or is empty.
std::string MismatchedPublisherWarning(const std::string& topic, const std::string& node_label,
                                       const std::string& detail);

#if RCLCPP_VERSION_GTE(21, 0, 0)
// True when `theirs` is a known hash and is not `own`. An unset hash (RIHS version 0), which a
// publisher from before Iron or an RMW that does not fill it carries, says nothing either way.
bool TypeHashesDiffer(const rosidl_type_hash_t& own, const rosidl_type_hash_t& theirs);

// `RIHS01_<hex>`, or "unset".
std::string TypeHashText(const rosidl_type_hash_t& hash);
#endif

}  // namespace cognitive3d_ros
