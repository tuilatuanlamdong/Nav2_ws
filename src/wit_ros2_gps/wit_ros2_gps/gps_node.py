#!/usr/bin/env python3
import math
import threading
import time
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

try:
    import serial
except ImportError:
    serial = None


def nmea_checksum_ok(sentence: str) -> bool:
    sentence = sentence.strip()
    if not sentence.startswith('$') or '*' not in sentence:
        return False
    body, checksum = sentence[1:].split('*', 1)
    checksum = checksum[:2]
    value = 0
    for ch in body:
        value ^= ord(ch)
    try:
        return value == int(checksum, 16)
    except ValueError:
        return False


def dm_to_decimal(dm: str, hemi: str) -> Optional[float]:
    if not dm or not hemi:
        return None
    try:
        raw = float(dm)
    except ValueError:
        return None
    deg = int(raw // 100)
    minutes = raw - deg * 100
    dec = deg + minutes / 60.0
    if hemi.upper() in ['S', 'W']:
        dec = -dec
    return dec


def parse_gga(sentence: str) -> Optional[dict]:
    # $GNGGA,time,lat,N,lon,E,quality,num_sv,hdop,alt,M,geoid,M,...*CS
    if not nmea_checksum_ok(sentence):
        return None
    parts = sentence.strip().split('*')[0].split(',')
    if len(parts) < 10 or not parts[0].endswith('GGA'):
        return None

    lat = dm_to_decimal(parts[2], parts[3])
    lon = dm_to_decimal(parts[4], parts[5])
    if lat is None or lon is None:
        return None

    try:
        quality = int(parts[6]) if parts[6] else 0
    except ValueError:
        quality = 0

    try:
        num_sv = int(parts[7]) if parts[7] else 0
    except ValueError:
        num_sv = 0

    try:
        hdop = float(parts[8]) if parts[8] else 99.0
    except ValueError:
        hdop = 99.0

    try:
        alt = float(parts[9]) if parts[9] else float('nan')
    except ValueError:
        alt = float('nan')

    return {
        'lat': lat,
        'lon': lon,
        'alt': alt,
        'quality': quality,
        'num_sv': num_sv,
        'hdop': hdop,
    }


def fix_status_from_gga_quality(quality: int) -> int:
    # NavSatStatus: STATUS_NO_FIX=-1, STATUS_FIX=0, STATUS_SBAS_FIX=1, STATUS_GBAS_FIX=2
    if quality <= 0:
        return NavSatStatus.STATUS_NO_FIX
    if quality in [2]:
        return NavSatStatus.STATUS_SBAS_FIX
    if quality in [4, 5]:
        return NavSatStatus.STATUS_GBAS_FIX
    return NavSatStatus.STATUS_FIX


class GpsNode(Node):
    def __init__(self):
        super().__init__('gps_node')

        self.declare_parameter('port', '/dev/gps_usb')
        self.declare_parameter('baudrate', 9600)
        self.declare_parameter('frame_id', 'gps_link')
        self.declare_parameter('topic', '/gps/fix')
        self.declare_parameter('rate', 1.0)
        self.declare_parameter('covariance_xy', 25.0)   # 5 m sigma -> variance 25
        self.declare_parameter('covariance_z', 100.0)   # 10 m sigma -> variance 100
        self.declare_parameter('use_hdop_covariance', True)
        self.declare_parameter('debug_nmea', False)

        self.port = self.get_parameter('port').value
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.topic = self.get_parameter('topic').value
        self.rate = float(self.get_parameter('rate').value)
        self.covariance_xy = float(self.get_parameter('covariance_xy').value)
        self.covariance_z = float(self.get_parameter('covariance_z').value)
        self.use_hdop_covariance = bool(self.get_parameter('use_hdop_covariance').value)
        self.debug_nmea = bool(self.get_parameter('debug_nmea').value)

        self.pub = self.create_publisher(NavSatFix, self.topic, 10)
        self.latest_fix = None
        self.lock = threading.Lock()
        self.running = True

        if serial is None:
            raise RuntimeError('pyserial is not installed. Install: sudo apt install python3-serial')

        self.ser = serial.Serial(self.port, self.baudrate, timeout=0.2)
        self.get_logger().info(f'GPS serial opened: {self.port} @ {self.baudrate}')
        self.get_logger().info(f'Publishing NavSatFix on: {self.topic}, frame_id={self.frame_id}')

        self.thread = threading.Thread(target=self.read_loop, daemon=True)
        self.thread.start()

        period = 1.0 / max(self.rate, 0.1)
        self.timer = self.create_timer(period, self.publish_latest)

    def read_loop(self):
        while self.running and rclpy.ok():
            try:
                raw = self.ser.readline().decode('ascii', errors='ignore').strip()
                if not raw:
                    continue
                if self.debug_nmea:
                    self.get_logger().info(raw)
                if raw.startswith('$') and 'GGA' in raw.split(',')[0]:
                    fix = parse_gga(raw)
                    if fix:
                        with self.lock:
                            self.latest_fix = fix
            except Exception as e:
                self.get_logger().warn(f'GPS read error: {e}')
                time.sleep(0.5)

    def publish_latest(self):
        with self.lock:
            fix = dict(self.latest_fix) if self.latest_fix else None

        if fix is None:
            return

        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        msg.status.status = fix_status_from_gga_quality(fix['quality'])
        msg.status.service = NavSatStatus.SERVICE_GPS

        msg.latitude = float(fix['lat'])
        msg.longitude = float(fix['lon'])
        msg.altitude = float(fix['alt']) if not math.isnan(fix['alt']) else 0.0

        if self.use_hdop_covariance and fix['hdop'] > 0 and fix['hdop'] < 99:
            # Rough approximation for normal autonomous GPS.
            # For RTK, override covariance_xy smaller in launch/params if needed.
            xy_var = max(self.covariance_xy, fix['hdop'] * fix['hdop'])
        else:
            xy_var = self.covariance_xy

        msg.position_covariance = [
            xy_var, 0.0, 0.0,
            0.0, xy_var, 0.0,
            0.0, 0.0, self.covariance_z,
        ]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED

        self.pub.publish(msg)

    def destroy_node(self):
        self.running = False
        try:
            if hasattr(self, 'ser') and self.ser.is_open:
                self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GpsNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
