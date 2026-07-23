#!/usr/bin/env python3

import math
from typing import Dict, List

import rclpy
from rclpy.node import Node

from geographic_msgs.msg import GeoPoint
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import Odometry, Path
from robot_localization.srv import FromLL
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from nav2_simple_commander.robot_navigator import (
    BasicNavigator,
    TaskResult,
)


class InteractiveGpsWpCommander(Node):
    """
    Interactive GPS waypoint planner for Mapviz and Nav2 Humble.

    Input topics
    ------------
    /clicked_point
        geometry_msgs/msg/PointStamped

        Mapviz WGS84 convention:
            point.x = longitude
            point.y = latitude
            point.z = altitude

    /gps_waypoints/command
        std_msgs/msg/String

        Supported commands:
            confirm
            undo
            clear
            cancel
            list
            clear_path

    /odometry/global
        nav_msgs/msg/Odometry

        Used to draw the actual robot trajectory.

    Output topics
    -------------
    /gps_waypoints/markers
        visualization_msgs/msg/MarkerArray

        Numbered waypoint markers and connecting line.

    /gps_waypoints/robot_path
        nav_msgs/msg/Path

        Actual robot trajectory.

    /gps_waypoints/status
        std_msgs/msg/String

        Messages displayed by the GUI.
    """

    def __init__(self):
        super().__init__("gps_wp_commander")

        # =====================================================
        # PARAMETERS
        # =====================================================
        self.declare_parameter(
            "clicked_point_topic",
            "/clicked_point",
        )

        self.declare_parameter(
            "command_topic",
            "/gps_waypoints/command",
        )

        self.declare_parameter(
            "status_topic",
            "/gps_waypoints/status",
        )

        self.declare_parameter(
            "marker_topic",
            "/gps_waypoints/markers",
        )

        self.declare_parameter(
            "robot_path_topic",
            "/gps_waypoints/robot_path",
        )

        self.declare_parameter(
            "global_odom_topic",
            "/odometry/global",
        )

        self.declare_parameter(
            "from_ll_service",
            "/fromLL",
        )

        self.declare_parameter(
            "map_frame",
            "map",
        )

        self.declare_parameter(
            "wgs84_frame",
            "wgs84",
        )

        self.declare_parameter(
            "path_min_distance",
            0.10,
        )

        self.declare_parameter(
            "max_robot_path_points",
            10000,
        )

        self.clicked_point_topic = (
            self.get_parameter("clicked_point_topic")
            .get_parameter_value()
            .string_value
        )

        self.command_topic = (
            self.get_parameter("command_topic")
            .get_parameter_value()
            .string_value
        )

        self.status_topic = (
            self.get_parameter("status_topic")
            .get_parameter_value()
            .string_value
        )

        self.marker_topic = (
            self.get_parameter("marker_topic")
            .get_parameter_value()
            .string_value
        )

        self.robot_path_topic = (
            self.get_parameter("robot_path_topic")
            .get_parameter_value()
            .string_value
        )

        self.global_odom_topic = (
            self.get_parameter("global_odom_topic")
            .get_parameter_value()
            .string_value
        )

        self.from_ll_service = (
            self.get_parameter("from_ll_service")
            .get_parameter_value()
            .string_value
        )

        self.map_frame = (
            self.get_parameter("map_frame")
            .get_parameter_value()
            .string_value
        )

        self.wgs84_frame = (
            self.get_parameter("wgs84_frame")
            .get_parameter_value()
            .string_value
        )

        self.path_min_distance = (
            self.get_parameter("path_min_distance")
            .get_parameter_value()
            .double_value
        )

        self.max_robot_path_points = (
            self.get_parameter("max_robot_path_points")
            .get_parameter_value()
            .integer_value
        )

        # =====================================================
        # NAV2
        # =====================================================
        self.navigator = BasicNavigator("basic_navigator")

        self.get_logger().info(
            "Waiting for Nav2..."
        )

        # robot_localization is not a lifecycle node.
        # The Humble BasicNavigator function must be patched to skip
        # _waitForNodeToActivate() for robot_localization.
        self.navigator._waitForNodeToActivate("bt_navigator")
        # =====================================================
        # FROM_LL SERVICE
        # =====================================================
        self.from_ll_client = self.create_client(
            FromLL,
            self.from_ll_service,
        )

        self.get_logger().info(
            f"Waiting for service {self.from_ll_service}..."
        )

        while not self.from_ll_client.wait_for_service(
            timeout_sec=1.0
        ):
            self.get_logger().info(
                f"{self.from_ll_service} is not available, "
                "waiting..."
            )

        # =====================================================
        # PUBLISHERS
        # =====================================================
        self.marker_pub = self.create_publisher(
            MarkerArray,
            self.marker_topic,
            10,
        )

        self.robot_path_pub = self.create_publisher(
            Path,
            self.robot_path_topic,
            10,
        )

        self.status_pub = self.create_publisher(
            String,
            self.status_topic,
            10,
        )

        # =====================================================
        # SUBSCRIBERS
        # =====================================================
        self.mapviz_wp_sub = self.create_subscription(
            PointStamped,
            self.clicked_point_topic,
            self.mapviz_wp_cb,
            10,
        )

        self.command_sub = self.create_subscription(
            String,
            self.command_topic,
            self.command_cb,
            10,
        )

        self.robot_odom_sub = self.create_subscription(
            Odometry,
            self.global_odom_topic,
            self.robot_odom_cb,
            20,
        )

        # =====================================================
        # WAYPOINT DATA
        # =====================================================
        self.waypoints: List[Dict[str, float]] = []

        # Store completed FromLL conversions by click sequence.
        # This guarantees correct ordering even when points are
        # clicked quickly.
        self.converted_waypoints: Dict[int, Dict[str, float]] = {}

        self.next_click_sequence = 0
        self.next_store_sequence = 0
        self.pending_conversion_count = 0

        # =====================================================
        # NAVIGATION STATE
        # =====================================================
        self.navigation_active = False
        self.last_reported_waypoint = None

        # =====================================================
        # ROBOT PATH
        # =====================================================
        self.robot_path = Path()
        self.robot_path.header.frame_id = self.map_frame

        self.last_path_x = None
        self.last_path_y = None

        # =====================================================
        # TIMERS
        # =====================================================
        self.navigation_timer = self.create_timer(
            0.5,
            self.check_navigation_status,
        )

        # Republish markers so Mapviz receives them after reopening.
        self.marker_timer = self.create_timer(
            1.0,
            self.publish_markers,
        )

        self.publish_status(
            "GPS waypoint planner is ready. "
            "Click multiple points in Mapviz."
        )

        self.publish_status(
            "Commands: confirm, undo, clear, cancel, "
            "list, clear_path"
        )

    # =========================================================
    # STATUS
    # =========================================================
    def publish_status(self, text: str):
        msg = String()
        msg.data = text

        self.status_pub.publish(msg)
        self.get_logger().info(text)

    # =========================================================
    # MAPVIZ CLICK
    # =========================================================
    def mapviz_wp_cb(self, msg: PointStamped):
        """
        Receive one WGS84 point from Mapviz.
        """

        frame_id = msg.header.frame_id.lstrip("/").lower()
        expected_frame = self.wgs84_frame.lstrip("/").lower()

        if frame_id != expected_frame:
            self.publish_status(
                "Rejected clicked point: expected frame "
                f"'{self.wgs84_frame}', received "
                f"'{msg.header.frame_id}'."
            )
            return

        if self.navigation_active:
            self.publish_status(
                "Navigation is active. Cancel or finish the "
                "mission before adding new waypoints."
            )
            return

        latitude = float(msg.point.y)
        longitude = float(msg.point.x)
        altitude = float(msg.point.z)

        sequence = self.next_click_sequence
        self.next_click_sequence += 1
        self.pending_conversion_count += 1

        displayed_index = sequence + 1

        self.publish_status(
            f"Clicked waypoint {displayed_index}: "
            f"lat={latitude:.8f}, "
            f"lon={longitude:.8f}"
        )

        request = FromLL.Request()

        request.ll_point = GeoPoint()
        request.ll_point.latitude = latitude
        request.ll_point.longitude = longitude
        request.ll_point.altitude = altitude

        future = self.from_ll_client.call_async(request)

        future.add_done_callback(
            lambda completed_future,
            seq=sequence,
            lat=latitude,
            lon=longitude,
            alt=altitude:
            self.from_ll_callback(
                completed_future,
                seq,
                lat,
                lon,
                alt,
            )
        )

    # =========================================================
    # GPS -> MAP
    # =========================================================
    def from_ll_callback(
        self,
        future,
        sequence: int,
        latitude: float,
        longitude: float,
        altitude: float,
    ):
        self.pending_conversion_count = max(
            0,
            self.pending_conversion_count - 1,
        )

        try:
            response = future.result()
        except Exception as error:
            self.publish_status(
                f"Failed to convert waypoint "
                f"{sequence + 1}: {error}"
            )
            return

        waypoint = {
            "sequence": float(sequence),
            "latitude": latitude,
            "longitude": longitude,
            "altitude": altitude,
            "x": float(response.map_point.x),
            "y": float(response.map_point.y),
            "z": float(response.map_point.z),
        }

        self.converted_waypoints[sequence] = waypoint

        # Append converted points only in original click order.
        self.store_completed_waypoints_in_order()

    def store_completed_waypoints_in_order(self):
        """
        Preserve waypoint order even when FromLL service callbacks
        complete out of order.
        """

        added_any = False

        while self.next_store_sequence in self.converted_waypoints:
            waypoint = self.converted_waypoints.pop(
                self.next_store_sequence
            )

            self.waypoints.append(waypoint)

            index = len(self.waypoints)

            self.publish_status(
                f"Waypoint {index} added: "
                f"x={waypoint['x']:.3f}, "
                f"y={waypoint['y']:.3f}"
            )

            self.next_store_sequence += 1
            added_any = True

        if added_any:
            self.publish_markers()

    # =========================================================
    # COMMAND HANDLER
    # =========================================================
    def command_cb(self, msg: String):
        command = msg.data.strip().lower()

        if command in [
            "confirm",
            "start",
            "send",
            "go",
        ]:
            self.confirm_mission()

        elif command in [
            "undo",
            "back",
            "remove",
        ]:
            self.undo_last_waypoint()

        elif command in [
            "clear",
            "reset",
        ]:
            self.clear_waypoints()

        elif command in [
            "cancel",
            "stop",
        ]:
            self.cancel_navigation()

        elif command in [
            "list",
            "show",
            "status",
        ]:
            self.print_waypoint_list()

        elif command in [
            "clear_path",
            "reset_path",
        ]:
            self.clear_robot_path()

        else:
            self.publish_status(
                f"Unknown command '{command}'. "
                "Available: confirm, undo, clear, cancel, "
                "list, clear_path."
            )

    # =========================================================
    # CONFIRM MISSION
    # =========================================================
    def confirm_mission(self):
        if self.navigation_active:
            self.publish_status(
                "A waypoint mission is already active."
            )
            return

        if self.pending_conversion_count > 0:
            self.publish_status(
                "Some clicked points are still being converted. "
                "Confirm again after conversion completes."
            )
            return

        if len(self.converted_waypoints) > 0:
            self.publish_status(
                "Some converted waypoints are waiting to be "
                "stored in sequence."
            )
            return

        if len(self.waypoints) == 0:
            self.publish_status(
                "There are no waypoints to send."
            )
            return

        nav2_poses = self.create_nav2_pose_list()

        self.publish_status(
            f"Mission confirmed with "
            f"{len(nav2_poses)} waypoints."
        )

        for index, waypoint in enumerate(
            self.waypoints,
            start=1,
        ):
            self.get_logger().info(
                f"WP{index}: "
                f"x={waypoint['x']:.3f}, "
                f"y={waypoint['y']:.3f}, "
                f"lat={waypoint['latitude']:.8f}, "
                f"lon={waypoint['longitude']:.8f}"
            )

        self.navigation_active = True
        self.last_reported_waypoint = None

        self.navigator.followWaypoints(nav2_poses)

        self.publish_status(
            "Waypoint sequence sent to Nav2."
        )

    # =========================================================
    # CREATE NAV2 POSE LIST
    # =========================================================
    def create_nav2_pose_list(self) -> List[PoseStamped]:
        poses: List[PoseStamped] = []

        for index, waypoint in enumerate(self.waypoints):
            pose = PoseStamped()

            pose.header.frame_id = self.map_frame
            pose.header.stamp = (
                self.navigator.get_clock().now().to_msg()
            )

            pose.pose.position.x = waypoint["x"]
            pose.pose.position.y = waypoint["y"]
            pose.pose.position.z = 0.0

            yaw = self.calculate_waypoint_yaw(index)

            pose.pose.orientation.x = 0.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)

            poses.append(pose)

        return poses

    def calculate_waypoint_yaw(self, index: int) -> float:
        """
        Orient each waypoint toward the next waypoint.
        The final waypoint uses the heading of the final segment.
        """

        waypoint_count = len(self.waypoints)

        if waypoint_count <= 1:
            return 0.0

        if index < waypoint_count - 1:
            current_wp = self.waypoints[index]
            target_wp = self.waypoints[index + 1]
        else:
            current_wp = self.waypoints[index - 1]
            target_wp = self.waypoints[index]

        dx = target_wp["x"] - current_wp["x"]
        dy = target_wp["y"] - current_wp["y"]

        return math.atan2(dy, dx)

    # =========================================================
    # UNDO
    # =========================================================
    def undo_last_waypoint(self):
        if self.navigation_active:
            self.publish_status(
                "Cannot undo while navigation is active."
            )
            return

        if self.pending_conversion_count > 0:
            self.publish_status(
                "Cannot undo while waypoint conversion is active."
            )
            return

        if len(self.waypoints) == 0:
            self.publish_status(
                "Waypoint list is already empty."
            )
            return

        removed_index = len(self.waypoints)
        removed = self.waypoints.pop()

        # Rebuild sequence counters after undo.
        self.next_click_sequence = len(self.waypoints)
        self.next_store_sequence = len(self.waypoints)
        self.converted_waypoints.clear()

        self.publish_status(
            f"Removed waypoint {removed_index}: "
            f"lat={removed['latitude']:.8f}, "
            f"lon={removed['longitude']:.8f}"
        )

        self.publish_markers()

    # =========================================================
    # CLEAR WAYPOINTS
    # =========================================================
    def clear_waypoints(self):
        if self.navigation_active:
            self.publish_status(
                "Cannot clear waypoints while navigation is "
                "active. Cancel the mission first."
            )
            return

        if self.pending_conversion_count > 0:
            self.publish_status(
                "Cannot clear while waypoint conversion is active."
            )
            return

        self.waypoints.clear()
        self.converted_waypoints.clear()

        self.next_click_sequence = 0
        self.next_store_sequence = 0
        self.pending_conversion_count = 0

        self.delete_all_markers()

        self.publish_status(
            "All planned waypoints have been cleared."
        )

    # =========================================================
    # CANCEL NAVIGATION
    # =========================================================
    def cancel_navigation(self):
        if not self.navigation_active:
            self.publish_status(
                "There is no active navigation mission."
            )
            return

        self.publish_status(
            "Cancelling the active Nav2 waypoint mission..."
        )

        self.navigator.cancelTask()

    # =========================================================
    # NAVIGATION STATUS
    # =========================================================
    def check_navigation_status(self):
        if not self.navigation_active:
            return

        if not self.navigator.isTaskComplete():
            feedback = self.navigator.getFeedback()

            if feedback is None:
                return

            current_waypoint = getattr(
                feedback,
                "current_waypoint",
                None,
            )

            if (
                current_waypoint is not None
                and current_waypoint
                != self.last_reported_waypoint
            ):
                self.last_reported_waypoint = current_waypoint

                self.publish_status(
                    "Travelling to waypoint "
                    f"{current_waypoint + 1}/"
                    f"{len(self.waypoints)}."
                )

            return

        result = self.navigator.getResult()
        self.navigation_active = False
        self.last_reported_waypoint = None

        if result == TaskResult.SUCCEEDED:
            self.publish_status(
                "Mission completed successfully."
            )

        elif result == TaskResult.CANCELED:
            self.publish_status(
                "Mission was cancelled."
            )

        elif result == TaskResult.FAILED:
            self.publish_status(
                "Mission failed."
            )

        else:
            self.publish_status(
                f"Mission finished with result: {result}"
            )

    # =========================================================
    # ROBOT PATH
    # =========================================================
    def robot_odom_cb(self, msg: Odometry):
        """
        Add the robot's current global pose to the displayed path.
        """

        odom_frame = msg.header.frame_id.lstrip("/")
        expected_frame = self.map_frame.lstrip("/")

        if odom_frame != expected_frame:
            self.get_logger().warning(
                f"Global odometry frame is '{msg.header.frame_id}', "
                f"expected '{self.map_frame}'.",
                throttle_duration_sec=5.0,
            )
            return

        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)

        if self.last_path_x is not None:
            dx = x - self.last_path_x
            dy = y - self.last_path_y

            if math.hypot(dx, dy) < self.path_min_distance:
                return

        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = self.map_frame
        pose.pose = msg.pose.pose

        self.robot_path.header.frame_id = self.map_frame
        self.robot_path.header.stamp = (
            self.get_clock().now().to_msg()
        )

        self.robot_path.poses.append(pose)

        if (
            len(self.robot_path.poses)
            > self.max_robot_path_points
        ):
            self.robot_path.poses = self.robot_path.poses[
                -self.max_robot_path_points:
            ]

        self.last_path_x = x
        self.last_path_y = y

        self.robot_path_pub.publish(self.robot_path)

    def clear_robot_path(self):
        self.robot_path = Path()
        self.robot_path.header.frame_id = self.map_frame
        self.robot_path.header.stamp = (
            self.get_clock().now().to_msg()
        )

        self.last_path_x = None
        self.last_path_y = None

        self.robot_path_pub.publish(self.robot_path)

        self.publish_status(
            "Robot path has been cleared."
        )

    # =========================================================
    # WAYPOINT MARKERS
    # =========================================================
    def publish_markers(self):
        marker_array = MarkerArray()

        # Delete old markers before republishing.
        delete_marker = Marker()
        delete_marker.header.frame_id = self.map_frame
        delete_marker.header.stamp = (
            self.get_clock().now().to_msg()
        )
        delete_marker.action = Marker.DELETEALL

        marker_array.markers.append(delete_marker)

        # -----------------------------------------------------
        # CONNECTING LINE
        # -----------------------------------------------------
        if len(self.waypoints) >= 2:
            line_marker = Marker()

            line_marker.header.frame_id = self.map_frame
            line_marker.header.stamp = (
                self.get_clock().now().to_msg()
            )

            line_marker.ns = "gps_waypoint_path"
            line_marker.id = 0

            line_marker.type = Marker.LINE_STRIP
            line_marker.action = Marker.ADD

            line_marker.pose.orientation.w = 1.0
            line_marker.scale.x = 0.12

            line_marker.color.r = 0.0
            line_marker.color.g = 1.0
            line_marker.color.b = 1.0
            line_marker.color.a = 0.9

            for waypoint in self.waypoints:
                point = Point()
                point.x = waypoint["x"]
                point.y = waypoint["y"]
                point.z = 0.10

                line_marker.points.append(point)

            marker_array.markers.append(line_marker)

        # -----------------------------------------------------
        # WAYPOINT SPHERES AND NUMBER LABELS
        # -----------------------------------------------------
        for index, waypoint in enumerate(
            self.waypoints,
            start=1,
        ):
            sphere_marker = Marker()

            sphere_marker.header.frame_id = self.map_frame
            sphere_marker.header.stamp = (
                self.get_clock().now().to_msg()
            )

            sphere_marker.ns = "gps_waypoint_points"
            sphere_marker.id = index

            sphere_marker.type = Marker.SPHERE
            sphere_marker.action = Marker.ADD

            sphere_marker.pose.position.x = waypoint["x"]
            sphere_marker.pose.position.y = waypoint["y"]
            sphere_marker.pose.position.z = 0.15
            sphere_marker.pose.orientation.w = 1.0

            sphere_marker.scale.x = 0.50
            sphere_marker.scale.y = 0.50
            sphere_marker.scale.z = 0.50

            sphere_marker.color.r = 1.0
            sphere_marker.color.g = 0.25
            sphere_marker.color.b = 0.0
            sphere_marker.color.a = 0.95

            marker_array.markers.append(sphere_marker)

            text_marker = Marker()

            text_marker.header.frame_id = self.map_frame
            text_marker.header.stamp = (
                self.get_clock().now().to_msg()
            )

            text_marker.ns = "gps_waypoint_numbers"
            text_marker.id = 1000 + index

            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD

            text_marker.pose.position.x = waypoint["x"]
            text_marker.pose.position.y = waypoint["y"]
            text_marker.pose.position.z = 0.75
            text_marker.pose.orientation.w = 1.0

            text_marker.scale.z = 0.60

            text_marker.color.r = 1.0
            text_marker.color.g = 1.0
            text_marker.color.b = 1.0
            text_marker.color.a = 1.0

            text_marker.text = str(index)

            marker_array.markers.append(text_marker)

        self.marker_pub.publish(marker_array)

    def delete_all_markers(self):
        marker_array = MarkerArray()

        marker = Marker()
        marker.header.frame_id = self.map_frame
        marker.header.stamp = (
            self.get_clock().now().to_msg()
        )
        marker.action = Marker.DELETEALL

        marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)

    # =========================================================
    # LIST WAYPOINTS
    # =========================================================
    def print_waypoint_list(self):
        if len(self.waypoints) == 0:
            self.publish_status(
                "Waypoint list is empty."
            )
            return

        self.publish_status(
            f"Current mission contains "
            f"{len(self.waypoints)} waypoints."
        )

        for index, waypoint in enumerate(
            self.waypoints,
            start=1,
        ):
            text = (
                f"WP{index}: "
                f"lat={waypoint['latitude']:.8f}, "
                f"lon={waypoint['longitude']:.8f}, "
                f"x={waypoint['x']:.3f}, "
                f"y={waypoint['y']:.3f}"
            )

            self.get_logger().info(text)

            status_msg = String()
            status_msg.data = text
            self.status_pub.publish(status_msg)

    # =========================================================
    # SHUTDOWN
    # =========================================================
    def shutdown(self):
        if self.navigation_active:
            self.navigator.cancelTask()

        self.delete_all_markers()

        self.robot_path = Path()
        self.robot_path.header.frame_id = self.map_frame
        self.robot_path_pub.publish(self.robot_path)


def main(args=None):
    rclpy.init(args=args)

    node = InteractiveGpsWpCommander()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.shutdown()

        node.navigator.destroyNode()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

