"""Launch cognitive3d_ros as a managed lifecycle node.

The node comes up unconfigured. Configure and activate it explicitly, either
with a lifecycle manager or by hand:

    ros2 lifecycle set /cognitive3d configure
    ros2 lifecycle set /cognitive3d activate

or pass `autostart:=true`, which configures the node as soon as it starts and
activates it once configure succeeds -- for a systemd unit or a container with
no lifecycle manager. Autostart reads the node's state from its `get_state`
service and asks for the next transition until the node is active, so a reply
or a transition event lost on a busy graph does not leave it inactive. It ends
once the node is active, once the node refuses a transition, or after
six requests in all go unanswered, logging why in the last two cases.
After that the lifecycle is the operator's, so a later manual configure leaves
the node inactive. A configure that fails leaves the node unconfigured, with the
reason in its log.

`params_file` is required: start from the package's config/params.minimal.yaml.

Deactivating destroys every subscription, the tf listener and `~/events`
included, so the node stops receiving topic traffic entirely rather than merely
ignoring it. That is the kill switch a safety review asks about.
"""

import os
import threading
import time

import launch.logging
from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.ros_adapters import get_ros_node
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState


_MINIMAL_PARAMS = (
    "$(ros2 pkg prefix cognitive3d_ros)/share/cognitive3d_ros/config/params.minimal.yaml"
)

_TRUE_VALUES = ("true", "1", "yes", "on")
_FALSE_VALUES = ("false", "0", "no", "off")

# How long autostart waits for each reply from the node's lifecycle services, and how many
# requests may go unanswered before it gives up. An activation waits up to
# remote_variables_timeout_s for the remote variables, and the node answers get_state only once
# a transition is done, so a reply can take seconds; one that has not come in 10 is taken as lost.
_REPLY_TIMEOUT_S = 10.0
_UNANSWERED_LIMIT = 6

# The transition that takes the node one step toward active, from each state autostart moves it
# out of.
_NEXT_TRANSITION = {
    "unconfigured": (Transition.TRANSITION_CONFIGURE, "configure"),
    "inactive": (Transition.TRANSITION_ACTIVATE, "activate"),
}
_TRANSITIONAL_STATES = (
    "configuring",
    "cleaningup",
    "shuttingdown",
    "activating",
    "deactivating",
    "errorprocessing",
)


def _entry_point():
    """The package and executable to run, which depends on what is installed.

    The Nav2 translators need `nav2_msgs`, and a robot that does not run Nav2 must not be made to
    install it, so they live in their own package and the composition happens THERE: the node is
    the same one either way, and `cognitive3d_ros_nav2` ships an entry point that adds them before
    configure. Choosing it here is what keeps that from being something an operator has to know --
    and the node names the message types it ended up with on every startup, so the choice is
    visible in the log rather than inferred.
    """
    try:
        get_package_share_directory("cognitive3d_ros_nav2")
    except PackageNotFoundError:
        return "cognitive3d_ros", "cognitive3d_node"
    return "cognitive3d_ros_nav2", "cognitive3d_node"


def _boolean(name, value):
    lowered = value.lower()
    if lowered in _TRUE_VALUES:
        return True
    if lowered in _FALSE_VALUES:
        return False
    raise RuntimeError(f"{name} must be true or false, got {value!r}")


class _Stopped(Exception):
    """The launch is shutting down, or the node's process has exited."""


def _drive_to_active(node_name, get_state, change_state, logger, pause=time.sleep):
    """Configure and activate the node from whatever state it reports, until it is active.

    `get_state()` returns the node's state label and `change_state(id)` whether the node made
    the transition; either returns None when no reply came. A transition is asked for only from
    the state the node has just reported, never resent on a lost reply: the node may have made
    it. A refusal ends autostart and leaves the node where it is: the node refuses for a reason
    that asking again does not change, such as an invalid parameter or an unset wall clock.
    Returns True once the node is active.
    """
    unanswered = 0
    state = None
    while unanswered < _UNANSWERED_LIMIT:
        state = get_state()
        if state == "active":
            if unanswered:
                logger.info(f"{node_name} is active")
            return True
        if state in _NEXT_TRANSITION:
            transition_id, verb = _NEXT_TRANSITION[state]
            made = change_state(transition_id)
            if made:
                continue
            if made is not None:
                now = get_state() or "not answering"
                logger.error(
                    f"{node_name} refused to {verb} and is {now}; its log says why. "
                    "Autostart leaves it there."
                )
                return False
            logger.warning(
                f"no reply from {node_name}/change_state to {verb} in "
                f"{_REPLY_TIMEOUT_S:g} s; reading its state again"
            )
        elif state is None:
            logger.warning(
                f"no reply from {node_name}/get_state in {_REPLY_TIMEOUT_S:g} s; "
                "asking again"
            )
        elif state in _TRANSITIONAL_STATES:
            pause(1.0)
        else:
            break
        unanswered += 1
    logger.error(
        f"gave up: {node_name} is still {state or 'not answering'}. "
        f"Check it with `ros2 lifecycle get {node_name}`, and configure and activate it "
        f"with `ros2 lifecycle set {node_name} configure` and `activate`."
    )
    return False


class _LifecycleServices:
    """The node's get_state and change_state, called from a worker thread of the launch.

    The launch's own ROS node serves the replies on its executor thread. Every wait checks for
    the launch shutting down and the node's process exiting, because the launch does not exit
    while autostart is still running.
    """

    def __init__(self, context, node_name, exited, logger):
        ros_node = get_ros_node(context)
        self._context = context
        self._exited = exited
        self._logger = logger
        self._get_state = ros_node.create_client(GetState, f"{node_name}/get_state")
        self._change_state = ros_node.create_client(ChangeState, f"{node_name}/change_state")
        self._warned_undiscovered = False

    def _stopping(self):
        return self._context.is_shutdown or self._exited.is_set()

    def _call(self, client, request):
        # A node that has not come up yet is waited for as long as its process runs, as a node
        # that comes up slowly is still to be activated; the warning says what autostart waits on.
        waited_s = 0.0
        while not client.wait_for_service(timeout_sec=1.0):
            if self._stopping():
                raise _Stopped()
            waited_s += 1.0
            if waited_s >= 3 * _REPLY_TIMEOUT_S and not self._warned_undiscovered:
                self._warned_undiscovered = True
                self._logger.warning(
                    f"{client.srv_name} is not on the graph after {waited_s:g} s; "
                    "still waiting for it"
                )
        replied = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _: replied.set())
        deadline = time.monotonic() + _REPLY_TIMEOUT_S
        while not replied.wait(1.0):
            if self._stopping():
                client.remove_pending_request(future)
                raise _Stopped()
            if time.monotonic() >= deadline:
                client.remove_pending_request(future)
                return None
        return future.result()

    def get_state(self):
        response = self._call(self._get_state, GetState.Request())
        return None if response is None else response.current_state.label

    def change_state(self, transition_id):
        request = ChangeState.Request()
        request.transition.id = transition_id
        response = self._call(self._change_state, request)
        return None if response is None else bool(response.success)


def _autostart(node):
    """The actions that configure and activate `node` once, from a worker thread."""
    exited = threading.Event()
    logger = launch.logging.get_logger("cognitive3d.autostart")

    def run(context, node_name):
        try:
            services = _LifecycleServices(context, node_name, exited, logger)
            _drive_to_active(node_name, services.get_state, services.change_state, logger)
        except _Stopped:
            pass
        except Exception as error:  # noqa: BLE001 -- a worker thread's exception reaches no one
            if not (context.is_shutdown or exited.is_set()):
                logger.error(f"stopped: {error!r}")

    def start(context):
        # The node's name is final only once its action has run, under any namespace an
        # including launch pushed.
        context.add_completion_future(
            context.asyncio_loop.run_in_executor(None, run, context, node.node_name)
        )

    return [
        RegisterEventHandler(
            OnProcessExit(target_action=node, on_exit=lambda event, context: exited.set())
        ),
        OpaqueFunction(function=start),
    ]


def _launch_node(context):
    """Build the node action, with use_sim_time overriding only when given.

    The parameters list is ordered, and a later entry wins. Appending
    {"use_sim_time": ...} unconditionally would make the parameter DEAD in every
    params file, because an unspecified launch argument would still supply its
    own default and beat the file. That is the one parameter this SDK documents
    as silently fatal to get wrong under simulation, so it is the worst one to
    quietly ignore.
    """
    params_file = LaunchConfiguration("params_file").perform(context).strip()
    if not params_file:
        raise RuntimeError(
            "params_file:=<path> is required. Start from a copy of " + _MINIMAL_PARAMS
        )
    # Checked here because a missing file otherwise reaches the node as an rcl
    # argument error and an exit code, with nothing naming the path.
    if not os.path.isfile(params_file):
        raise RuntimeError(f"params_file {params_file!r} is not a file")

    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).strip()

    parameters = [params_file]
    if use_sim_time:
        # Refuse rather than coerce. A typo silently meaning "false" is how
        # a simulation run ends up putting near-zero ROS time on the wire,
        # which the platform accepts with a 200 and then never shows.
        parameters.append({"use_sim_time": _boolean("use_sim_time", use_sim_time)})

    autostart = _boolean(
        "autostart", LaunchConfiguration("autostart").perform(context).strip()
    )

    package, executable = _entry_point()
    node = LifecycleNode(
        package=package,
        executable=executable,
        name="cognitive3d",
        namespace="",
        output="screen",
        parameters=parameters,
        arguments=[
            "--ros-args",
            "--log-level",
            LaunchConfiguration("log_level"),
        ],
    )
    if not autostart:
        return [node]
    # Autostart reads the node's state rather than waiting for its transition events: the
    # launch's subscription to them may not have matched yet on a busy graph, and an event it
    # misses is not sent again. It ends at active, so an operator's later cleanup and
    # reconfigure is not followed by an activate.
    return [node] + _autostart(node)


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value="",
                description=(
                    "Path to the cognitive3d_ros parameter file. Required; start from "
                    + _MINIMAL_PARAMS
                ),
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="",
                description=(
                    "Set true under Gazebo. ROS time never reaches the wire: "
                    "Cognitive3D timestamps are wall clock, or with the "
                    "sim_time_on_wire parameter, wall clock at the session start "
                    "advanced by ROS time. Leave UNSET to take the value from "
                    "params_file; the parameter file's own default is false."
                ),
            ),
            DeclareLaunchArgument(
                "autostart",
                default_value="false",
                description=(
                    "Set true to configure the node as soon as it starts and "
                    "activate it once configure succeeds, for systemd and "
                    "containers. Leave false when a lifecycle manager or an "
                    "operator drives the transitions."
                ),
            ),
            DeclareLaunchArgument(
                "log_level", default_value="info", description="rclcpp log level."
            ),
            OpaqueFunction(function=_launch_node),
        ]
    )
