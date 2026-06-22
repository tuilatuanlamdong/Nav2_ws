#!/usr/bin/env python3

import serial
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus


class GPSNode(Node):
    def __init__(self):
        super().__init__('gps_node')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 9600)

        self.port = self.get_parameter('port').value
        self.baudrate = self.get_parameter('baudrate').value

        self.pub = self.create_publisher(NavSatFix, '/gps/fix', 10)

        try:
            self.ser = serial.Serial(self.port, self.baudrate, timeout=1)
            self.get_logger().info(f'GPS connected: {self.port}, baud={self.baudrate}')
        except Exception as e:
            self.ser = None
            self.get_logger().error(f'Cannot open GPS serial port: {e}')

        self.timer = self.create_timer(0.2, self.read_gps)

    def nmea_to_decimal(self, value, direction):
        if value == '' or direction == '':
            return None

        raw = float(value)
        degrees = int(raw / 100)
        minutes = raw - degrees * 100
        decimal = degrees + minutes / 60.0

        if direction in ['S', 'W']:
            decimal *= -1.0

        return decimal

    def read_gps(self):
        if self.ser is None:
            return

        try:
            line = self.ser.readline().decode('utf-8', errors='ignore').strip()

            if not (
                line.startswith('$GNGGA') or
                line.startswith('$GPGGA') or
                line.startswith('$BDGGA')
            ):
                return

            data = line.split(',')

            if len(data) < 10:
                return

            fix_quality = int(data[6]) if data[6] else 0
            if fix_quality == 0:
                self.get_logger().warn('GPS has no fix')
                return

            latitude = self.nmea_to_decimal(data[2], data[3])
            longitude = self.nmea_to_decimal(data[4], data[5])
            altitude = float(data[9]) if data[9] else 0.0

            if latitude is None or longitude is None:
                return

            msg = NavSatFix()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'gps_link'

            msg.status.status = NavSatStatus.STATUS_FIX
            msg.status.service = NavSatStatus.SERVICE_GPS

            msg.latitude = latitude
            msg.longitude = longitude
            msg.altitude = altitude

            msg.position_covariance = [
                1.0, 0.0, 0.0,
                0.0, 1.0, 0.0,
                0.0, 0.0, 4.0
            ]
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED

            self.pub.publish(msg)

            self.get_logger().info(
                f'Vi do = {latitude:.7f}, '
                f'Kinh do = {longitude:.7f}, '
                f'Cao do = {altitude:.2f} m'
            )

        except Exception as e:
            self.get_logger().warn(f'GPS parse error: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = GPSNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser is not None:
            node.ser.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()