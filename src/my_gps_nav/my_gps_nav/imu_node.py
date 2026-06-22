#!/usr/bin/env python3

import math
import struct
import serial

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Quaternion


class IMUNode(Node):
    def __init__(self):
        super().__init__('imu_node')

        self.declare_parameter('port', '/dev/ttyUSB1')
        self.declare_parameter('baudrate', 9600)

        self.port = self.get_parameter('port').value
        self.baudrate = self.get_parameter('baudrate').value

        self.pub = self.create_publisher(Imu, '/imu/data', 10)

        self.ax = self.ay = self.az = 0.0
        self.gx = self.gy = self.gz = 0.0
        self.roll = self.pitch = self.yaw = 0.0

        self.ser = serial.Serial(self.port, self.baudrate, timeout=1)

        self.get_logger().info(
            f'IMU connected: {self.port}, baud={self.baudrate}'
        )

        self.timer = self.create_timer(0.01, self.read_imu)

    def euler_to_quaternion(self, roll, pitch, yaw):
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        q = Quaternion()
        q.w = cr * cp * cy + sr * sp * sy
        q.x = sr * cp * cy - cr * sp * sy
        q.y = cr * sp * cy + sr * cp * sy
        q.z = cr * cp * sy - sr * sp * cy
        return q

    def read_imu(self):
        try:
            if self.ser.read(1) != b'\x55':
                return

            frame_type = self.ser.read(1)
            payload = self.ser.read(8)
            self.ser.read(1)

            if len(payload) != 8:
                return

            raw = struct.unpack('<hhhh', payload)

            if frame_type == b'\x51':
                self.ax = raw[0] / 32768.0 * 16.0 * 9.80665
                self.ay = raw[1] / 32768.0 * 16.0 * 9.80665
                self.az = raw[2] / 32768.0 * 16.0 * 9.80665

            elif frame_type == b'\x52':
                self.gx = math.radians(raw[0] / 32768.0 * 2000.0)
                self.gy = math.radians(raw[1] / 32768.0 * 2000.0)
                self.gz = math.radians(raw[2] / 32768.0 * 2000.0)

            elif frame_type == b'\x53':
                self.roll = math.radians(raw[0] / 32768.0 * 180.0)
                self.pitch = math.radians(raw[1] / 32768.0 * 180.0)
                self.yaw = math.radians(raw[2] / 32768.0 * 180.0)
                self.publish_imu()

        except Exception as e:
            self.get_logger().warn(f'IMU error: {e}')

    def publish_imu(self):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'

        msg.orientation = self.euler_to_quaternion(
            self.roll,
            self.pitch,
            self.yaw
        )

        msg.angular_velocity.x = self.gx
        msg.angular_velocity.y = self.gy
        msg.angular_velocity.z = self.gz

        msg.linear_acceleration.x = self.ax
        msg.linear_acceleration.y = self.ay
        msg.linear_acceleration.z = self.az

        msg.orientation_covariance = [
            0.05, 0.0, 0.0,
            0.0, 0.05, 0.0,
            0.0, 0.0, 0.10
        ]

        msg.angular_velocity_covariance = [
            0.01, 0.0, 0.0,
            0.0, 0.01, 0.0,
            0.0, 0.0, 0.01
        ]

        msg.linear_acceleration_covariance = [
            0.10, 0.0, 0.0,
            0.0, 0.10, 0.0,
            0.0, 0.0, 0.10
        ]

        self.pub.publish(msg)

        self.get_logger().info(
            f'X={self.ax:.2f} Y={self.ay:.2f} Z={self.az:.2f} | '
            f'Roll={math.degrees(self.roll):.2f} '
            f'Pitch={math.degrees(self.pitch):.2f} '
            f'Yaw={math.degrees(self.yaw):.2f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = IMUNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.ser.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()