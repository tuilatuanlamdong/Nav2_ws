#!/usr/bin/env python3

import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class WASDTeleop(Node):
    def __init__(self):
        super().__init__('wasd_teleop')

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # =========================
        # NHAP TOC DO TU TERMINAL
        # =========================
        self.linear_x = self.input_float(
            "Nhap linear.x toc do tien/lui, don vi m/s, vi du 0.15: ",
            0.15
        )

        self.angular_z = self.input_float(
            "Nhap angular.z toc do quay, don vi rad/s, vi du 0.50: ",
            0.50
        )

        # Khi moi khoi dong, gui lenh dung
        # Robot se KHONG chay cho toi khi bam W/S/A/D
        self.stop_robot()

        self.get_logger().info('WASD Teleop started')
        self.print_help()

    def input_float(self, text, default_value):
        try:
            value = input(text)

            if value.strip() == "":
                print(f"Khong nhap gi, dung mac dinh: {default_value}")
                return default_value

            value = float(value)

            if value < 0.0:
                print(f"Khong duoc nhap so am, dung mac dinh: {default_value}")
                return default_value

            return value

        except ValueError:
            print(f"Nhap sai, dung mac dinh: {default_value}")
            return default_value

    def print_help(self):
        print("""
====================================
       DIEU KHIEN ROBOT BANG WASD
====================================

W       : tien
S       : lui
A       : quay trai
D       : quay phai
SPACE   : dung robot
Q       : thoat chuong trinh
Ctrl+C  : thoat chuong trinh

+       : tang linear.x
-       : giam linear.x
E       : tang angular.z
C       : giam angular.z

====================================
""")
        self.print_speed()

    def print_speed(self):
        print(f"linear.x hien tai : {self.linear_x:.2f} m/s")
        print(f"angular.z hien tai: {self.angular_z:.2f} rad/s")
        print("------------------------------------")

    def publish_cmd(self, linear_x, angular_z):
        msg = Twist()

        msg.linear.x = float(linear_x)
        msg.linear.y = 0.0
        msg.linear.z = 0.0

        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = float(angular_z)

        self.pub.publish(msg)

    def stop_robot(self):
        self.publish_cmd(0.0, 0.0)


def get_key():
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)

    try:
        tty.setraw(fd)
        key = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

    return key


def main(args=None):
    rclpy.init(args=args)
    node = WASDTeleop()

    try:
        while rclpy.ok():
            key = get_key()

            # Ctrl + C
            if key == '\x03':
                node.stop_robot()
                print("Ctrl+C - thoat teleop")
                break

            # W: tien
            elif key == 'w' or key == 'W':
                node.publish_cmd(node.linear_x, 0.0)
                print(f"Tien: linear.x = {node.linear_x:.2f} m/s")

            # S: lui
            elif key == 's' or key == 'S':
                node.publish_cmd(-node.linear_x, 0.0)
                print(f"Lui: linear.x = {-node.linear_x:.2f} m/s")

            # A: quay trai
            elif key == 'a' or key == 'A':
                node.publish_cmd(0.0, node.angular_z)
                print(f"Quay trai: angular.z = {node.angular_z:.2f} rad/s")

            # D: quay phai
            elif key == 'd' or key == 'D':
                node.publish_cmd(0.0, -node.angular_z)
                print(f"Quay phai: angular.z = {-node.angular_z:.2f} rad/s")

            # SPACE: dung
            elif key == ' ':
                node.stop_robot()
                print("Dung robot")

            # Tang linear.x
            elif key == '+':
                node.linear_x += 0.05
                print("Tang linear.x")
                node.print_speed()

            # Giam linear.x
            elif key == '-':
                node.linear_x -= 0.05
                if node.linear_x < 0.0:
                    node.linear_x = 0.0
                print("Giam linear.x")
                node.print_speed()

            # Tang angular.z
            elif key == 'c' or key == 'C':
                node.angular_z += 0.10
                print("Tang angular.z")
                node.print_speed()

            # Giam angular.z
            elif key == 'z' or key == 'Z':
                node.angular_z -= 0.10
                if node.angular_z < 0.0:
                    node.angular_z = 0.0
                print("Giam angular.z")
                node.print_speed()

            # Q: thoat
            elif key == 'q' or key == 'Q':
                node.stop_robot()
                print("Thoat teleop")
                break

            # Phim khac: khong lam gi
            else:
                print("Phim khong dung")

    except KeyboardInterrupt:
        node.stop_robot()
        print("KeyboardInterrupt - dung robot")

    node.stop_robot()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()