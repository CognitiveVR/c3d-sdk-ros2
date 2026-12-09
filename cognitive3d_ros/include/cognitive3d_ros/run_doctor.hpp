#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "cognitive3d_ros/doctor.hpp"
#include "cognitive3d_ros/run_node.hpp"
#include "cognitive3d_ros/topic_plan.hpp"

namespace tf2_ros {
class Buffer;
}  // namespace tf2_ros

namespace cognitive3d_ros {

class Cognitive3DNode;

// The body of every shipped `doctor` executable: it builds the node `make` builds, in dry_run, and
// reports on it. `package` is the package whose node that is, named in the report's `build` line
// beside the message types it translates. `handoff_error` is why the doctor of the build the launch
// file runs could not be started, when this is a fallback from it, and `index_error` why the ament
// index could not say which build that is.
int RunDoctor(int argc, char** argv, const NodeFactory& make, const std::string& package,
              const std::string& handoff_error = "", const std::string& index_error = "");

// The doctor executable of the build `launch/cognitive3d.launch.py` runs, when that is not this
// package's: cognitive3d_ros_nav2's whenever that package is installed, decided the way the launch
// file decides it. Empty when it is not installed. `package_prefix` answers a package's install
// prefix, or empty when the package is not installed.
std::string LaunchedBuildDoctor(
    const std::function<std::string(const std::string&)>& package_prefix);

// The ament index's answer to `package_prefix` above. Empty as well when the index cannot be read,
// with why in `index_error`.
std::string InstalledPackagePrefix(const std::string& package, std::string* index_error);

// scene/project's facts, from one GET of `<api_base>/v0/scenes/<scene_id>` with the organisation
// key: `api_base` is a scheme and a host. `facts` arrives with what the configuration and the
// environment say; `body` receives the scene document for mesh/files, which reads it too.
doctor::SceneProjectFacts ProbeSceneProject(doctor::SceneProjectFacts facts,
                                            const std::string& api_base,
                                            const std::string& org_key, int timeout_s,
                                            std::string* body);

// camera/<name> and lidar/<name>'s facts: one window in which `node`'s configured cameras and
// lidars are subscribed as the node subscribes them (each h264 camera with its own QoS, after its
// type support is checked) and sampled, `executor` spinning `node`. Each camera's CameraInfo goes
// into `fov_facts`. `reference_frame` is what a sample's frame must resolve to in `buffer`. An
// h264 camera is sampled for up to `h264_sample_s`; `spool_max_bytes` sizes its spool line. The
// window ends early, with `*abandoned` set, once `duplicate_present` answers yes.
std::vector<doctor::MediaSensorFacts> ProbeMediaSensors(
    const std::shared_ptr<Cognitive3DNode>& node,
    rclcpp::executors::SingleThreadedExecutor& executor,
    const std::shared_ptr<tf2_ros::Buffer>& buffer, const std::string& reference_frame,
    std::vector<doctor::CameraFovFacts>* fov_facts, double h264_sample_s,
    std::uint64_t spool_max_bytes, const std::function<bool()>& duplicate_present,
    bool* abandoned);

// topics/qos's facts for one allowlisted topic: every publisher the graph reports, and the profile
// ResolveQos chooses from all of them under `rule`, the rule the node resolves for the topic.
doctor::TopicQosFacts TopicQosFor(const std::string& topic,
                                  const std::vector<rclcpp::TopicEndpointInfo>& publishers,
                                  const TopicRule& rule);

}  // namespace cognitive3d_ros
