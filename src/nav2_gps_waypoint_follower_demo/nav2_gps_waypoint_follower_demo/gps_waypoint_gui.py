#!/usr/bin/env python3

import sys

import rclpy
from rclpy.node import Node

from std_msgs.msg import String

from python_qt_binding.QtCore import QTimer
from python_qt_binding.QtWidgets import (
    QApplication,
    QGridLayout,
    QGroupBox,
    QLabel,
    QListWidget,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


class GpsWaypointGuiNode(Node):
    """
    ROS interface for the GPS waypoint GUI.
    """

    def __init__(self):
        super().__init__("gps_waypoint_gui")

        self.command_pub = self.create_publisher(
            String,
            "/gps_waypoints/command",
            10,
        )

        self.status_sub = self.create_subscription(
            String,
            "/gps_waypoints/status",
            self.status_callback,
            10,
        )

        self.status_messages = []

    def send_command(self, command: str):
        msg = String()
        msg.data = command
        self.command_pub.publish(msg)

        self.get_logger().info(
            f"Command sent: {command}"
        )

    def status_callback(self, msg: String):
        self.status_messages.append(msg.data)

        if len(self.status_messages) > 100:
            self.status_messages.pop(0)


class GpsWaypointGui(QMainWindow):

    def __init__(self, ros_node: GpsWaypointGuiNode):
        super().__init__()

        self.ros_node = ros_node
        self.last_status_index = 0

        self.setWindowTitle(
            "Nav2 GPS Waypoint Mission"
        )

        self.setMinimumSize(430, 520)

        self.create_ui()

        # Timer spin ROS không chặn Qt.
        self.ros_timer = QTimer(self)
        self.ros_timer.timeout.connect(self.spin_ros_once)
        self.ros_timer.start(20)

        # Timer cập nhật status.
        self.status_timer = QTimer(self)
        self.status_timer.timeout.connect(
            self.update_status_list
        )
        self.status_timer.start(200)

    def create_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)

        main_layout = QVBoxLayout(central_widget)

        title = QLabel(
            "GPS Waypoint Mission Controller"
        )
        title.setStyleSheet(
            "font-size: 18px; "
            "font-weight: bold; "
            "padding: 8px;"
        )

        instruction = QLabel(
            "1. Click nhiều điểm trong Mapviz\n"
            "2. Kiểm tra thứ tự waypoint\n"
            "3. Nhấn CONFIRM để gửi nhiệm vụ"
        )

        instruction.setStyleSheet(
            "font-size: 13px; "
            "padding: 6px;"
        )

        main_layout.addWidget(title)
        main_layout.addWidget(instruction)

        # ============================================
        # WAYPOINT EDITING
        # ============================================
        edit_group = QGroupBox(
            "Waypoint editing"
        )

        edit_layout = QGridLayout(edit_group)

        self.list_button = QPushButton(
            "List Waypoints"
        )

        self.undo_button = QPushButton(
            "Undo Last"
        )

        self.clear_button = QPushButton(
            "Clear All"
        )

        edit_layout.addWidget(
            self.list_button,
            0,
            0,
        )

        edit_layout.addWidget(
            self.undo_button,
            0,
            1,
        )

        edit_layout.addWidget(
            self.clear_button,
            1,
            0,
            1,
            2,
        )

        main_layout.addWidget(edit_group)

        # ============================================
        # MISSION CONTROL
        # ============================================
        mission_group = QGroupBox(
            "Mission control"
        )

        mission_layout = QGridLayout(
            mission_group
        )

        self.confirm_button = QPushButton(
            "CONFIRM AND START"
        )

        self.cancel_button = QPushButton(
            "CANCEL MISSION"
        )

        self.confirm_button.setMinimumHeight(52)
        self.cancel_button.setMinimumHeight(42)

        self.confirm_button.setStyleSheet(
            "font-size: 15px; "
            "font-weight: bold; "
            "background-color: #2e8b57; "
            "color: white;"
        )

        self.cancel_button.setStyleSheet(
            "font-size: 14px; "
            "font-weight: bold; "
            "background-color: #b22222; "
            "color: white;"
        )

        mission_layout.addWidget(
            self.confirm_button,
            0,
            0,
        )

        mission_layout.addWidget(
            self.cancel_button,
            1,
            0,
        )

        main_layout.addWidget(mission_group)

        # ============================================
        # PATH CONTROL
        # ============================================
        path_group = QGroupBox(
            "Robot path"
        )

        path_layout = QGridLayout(path_group)

        self.clear_path_button = QPushButton(
            "Clear Robot Path"
        )

        path_layout.addWidget(
            self.clear_path_button,
            0,
            0,
        )

        main_layout.addWidget(path_group)

        # ============================================
        # STATUS
        # ============================================
        status_group = QGroupBox(
            "Status"
        )

        status_layout = QVBoxLayout(
            status_group
        )

        self.status_list = QListWidget()

        status_layout.addWidget(
            self.status_list
        )

        main_layout.addWidget(status_group)

        # ============================================
        # SIGNALS
        # ============================================
        self.list_button.clicked.connect(
            lambda: self.send_command("list")
        )

        self.undo_button.clicked.connect(
            lambda: self.send_command("undo")
        )

        self.clear_button.clicked.connect(
            self.confirm_clear_waypoints
        )

        self.confirm_button.clicked.connect(
            self.confirm_start_mission
        )

        self.cancel_button.clicked.connect(
            self.confirm_cancel_mission
        )

        self.clear_path_button.clicked.connect(
            self.confirm_clear_path
        )

    def send_command(self, command: str):
        self.ros_node.send_command(command)

        self.status_list.addItem(
            f"Command: {command}"
        )

        self.status_list.scrollToBottom()

    def confirm_start_mission(self):
        answer = QMessageBox.question(
            self,
            "Confirm mission",
            "Send the complete waypoint sequence "
            "to Nav2?",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )

        if answer == QMessageBox.Yes:
            self.send_command("confirm")

    def confirm_clear_waypoints(self):
        answer = QMessageBox.question(
            self,
            "Clear waypoints",
            "Remove all planned waypoints?",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )

        if answer == QMessageBox.Yes:
            self.send_command("clear")

    def confirm_cancel_mission(self):
        answer = QMessageBox.question(
            self,
            "Cancel mission",
            "Cancel the active Nav2 mission?",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )

        if answer == QMessageBox.Yes:
            self.send_command("cancel")

    def confirm_clear_path(self):
        answer = QMessageBox.question(
            self,
            "Clear robot path",
            "Clear the displayed robot path?",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No,
        )

        if answer == QMessageBox.Yes:
            self.send_command("clear_path")

    def spin_ros_once(self):
        if rclpy.ok():
            rclpy.spin_once(
                self.ros_node,
                timeout_sec=0.0,
            )

    def update_status_list(self):
        messages = self.ros_node.status_messages

        while self.last_status_index < len(messages):
            message = messages[
                self.last_status_index
            ]

            self.status_list.addItem(message)
            self.last_status_index += 1

        self.status_list.scrollToBottom()

    def closeEvent(self, event):
        self.ros_timer.stop()
        self.status_timer.stop()
        event.accept()


def main(args=None):
    rclpy.init(args=args)

    ros_node = GpsWaypointGuiNode()

    app = QApplication(sys.argv)

    window = GpsWaypointGui(ros_node)
    window.show()

    exit_code = app.exec_()

    ros_node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()

    sys.exit(exit_code)


if __name__ == "__main__":
    main()
