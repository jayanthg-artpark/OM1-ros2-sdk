import json
import os
import threading
from pathlib import Path

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

# Allow overriding the save path via env var so Docker mounts work:
#   -e NAMED_LOCATIONS_FILE=/app/om1_ros2_sdk/named_locations.json
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import TransformException

LOCATIONS_FILE = Path(
    os.environ.get(
        "NAMED_LOCATIONS_FILE",
        str(Path.home() / ".ros" / "named_locations.json"),
    )
)


class NamedLocationsManager(Node):
    """
    A ROS2 node for saving and navigating to named locations on the map.

    Save a location:
        ros2 topic pub /save_location std_msgs/String "data: 'kitchen'" --once

    Navigate to a location:
        ros2 topic pub /go_to_location std_msgs/String "data: 'kitchen'" --once

    List saved locations:
        ros2 topic echo /location_list
    """

    def __init__(self):
        super().__init__("named_locations_manager")

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        self.create_subscription(String, "/save_location", self.save_location_callback, 10)
        self.create_subscription(String, "/go_to_location", self.go_to_location_callback, 10)

        self.list_publisher = self.create_publisher(String, "/location_list", 10)
        self.create_timer(5.0, self.publish_location_list)

        self._file_lock = threading.Lock()
        self._last_feedback_log = 0.0

        self.get_logger().info(f"Named Locations Manager started. File: {LOCATIONS_FILE}")
        locations = self._load()
        if locations:
            self.get_logger().info(f"Loaded {len(locations)} saved locations: {list(locations.keys())}")
        else:
            self.get_logger().info("No saved locations yet.")

    # ------------------------------------------------------------------
    # File helpers
    # ------------------------------------------------------------------

    def _load(self) -> dict:
        with self._file_lock:
            if LOCATIONS_FILE.exists():
                try:
                    with open(LOCATIONS_FILE) as f:
                        return json.load(f)
                except Exception as e:
                    self.get_logger().warn(f"Could not read locations file: {e}")
            return {}

    def _save(self, locations: dict):
        with self._file_lock:
            LOCATIONS_FILE.parent.mkdir(parents=True, exist_ok=True)
            with open(LOCATIONS_FILE, "w") as f:
                json.dump(locations, f, indent=2)

    # ------------------------------------------------------------------
    # Topic callbacks
    # ------------------------------------------------------------------

    def save_location_callback(self, msg: String):
        name = msg.data.strip()
        if not name:
            self.get_logger().warn("Received empty name on /save_location — ignoring.")
            return

        try:
            tf = self.tf_buffer.lookup_transform(
                "map", "base_link",
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0),
            )
        except TransformException as ex:
            self.get_logger().error(f"Cannot get current pose to save '{name}': {ex}")
            return

        t = tf.transform
        locations = self._load()
        locations[name] = {
            "x": t.translation.x,
            "y": t.translation.y,
            "z": t.translation.z,
            "qx": t.rotation.x,
            "qy": t.rotation.y,
            "qz": t.rotation.z,
            "qw": t.rotation.w,
        }
        self._save(locations)
        self.get_logger().info(
            f"Saved '{name}': x={t.translation.x:.3f}, y={t.translation.y:.3f}"
        )

    def go_to_location_callback(self, msg: String):
        name = msg.data.strip()
        if not name:
            self.get_logger().warn("Received empty name on /go_to_location — ignoring.")
            return

        locations = self._load()
        if name not in locations:
            self.get_logger().error(
                f"Unknown location '{name}'. Saved locations: {list(locations.keys())}"
            )
            return

        loc = locations[name]
        self.get_logger().info(
            f"Navigating to '{name}': x={loc['x']:.3f}, y={loc['y']:.3f}"
        )
        self._send_nav_goal(name, loc)

    # ------------------------------------------------------------------
    # Navigation
    # ------------------------------------------------------------------

    def _send_nav_goal(self, name: str, loc: dict):
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(
                "navigate_to_pose action server not available. Is Nav2 running?"
            )
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = loc["x"]
        goal.pose.pose.position.y = loc["y"]
        goal.pose.pose.position.z = loc["z"]
        goal.pose.pose.orientation.x = loc["qx"]
        goal.pose.pose.orientation.y = loc["qy"]
        goal.pose.pose.orientation.z = loc["qz"]
        goal.pose.pose.orientation.w = loc["qw"]

        future = self.nav_client.send_goal_async(
            goal,
            feedback_callback=lambda fb: self._feedback_cb(name, fb),
        )
        future.add_done_callback(lambda f: self._goal_response_cb(name, f))

    def _goal_response_cb(self, name: str, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"Goal to '{name}' was rejected by Nav2.")
            return
        self.get_logger().info(f"Goal accepted — robot is navigating to '{name}'.")
        goal_handle.get_result_async().add_done_callback(
            lambda f: self._result_cb(name, f)
        )

    def _feedback_cb(self, name: str, feedback_msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self._last_feedback_log >= 3.0:
            dist = feedback_msg.feedback.distance_remaining
            self.get_logger().info(f"[{name}] Distance remaining: {dist:.2f} m")
            self._last_feedback_log = now

    def _result_cb(self, name: str, future):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"Arrived at '{name}'!")
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn(f"Navigation to '{name}' was canceled.")
        else:
            self.get_logger().error(
                f"Navigation to '{name}' failed (status={status})."
            )

    # ------------------------------------------------------------------
    # Periodic location list publisher
    # ------------------------------------------------------------------

    def publish_location_list(self):
        locations = self._load()
        msg = String()
        msg.data = json.dumps(list(locations.keys()))
        self.list_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = NamedLocationsManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
