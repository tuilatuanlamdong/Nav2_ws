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
        self.declare_parameter('baudrate', 38400)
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


#!/usr/bin/env python3

#!/usr/bin/env python3

# import math
# import threading
# import time
# from typing import Dict, Optional

# import rclpy
# import serial

# from rclpy.node import Node
# from sensor_msgs.msg import NavSatFix
# from sensor_msgs.msg import NavSatStatus


# def nmea_checksum_is_valid(sentence: str) -> bool:
#     """
#     Kiểm tra checksum NMEA.

#     Ví dụ:
#         $GNGGA,...*5D
#     """

#     if not sentence.startswith('$'):
#         return False

#     if '*' not in sentence:
#         return False

#     payload, received_checksum = sentence[1:].split('*', 1)

#     calculated_checksum = 0

#     for character in payload:
#         calculated_checksum ^= ord(character)

#     try:
#         expected_checksum = int(
#             received_checksum[:2],
#             16
#         )
#     except ValueError:
#         return False

#     return calculated_checksum == expected_checksum


# def nmea_coordinate_to_decimal(
#     raw_value: str,
#     hemisphere: str
# ) -> Optional[float]:
#     """
#     Chuyển tọa độ NMEA ddmm.mmmm sang độ thập phân.

#     Latitude:
#         1050.46317,N

#     Longitude:
#         10648.52849,E
#     """

#     if not raw_value:
#         return None

#     try:
#         value = float(raw_value)
#     except ValueError:
#         return None

#     degrees = int(value // 100.0)
#     minutes = value - degrees * 100.0

#     decimal_value = degrees + minutes / 60.0

#     if hemisphere in ('S', 'W'):
#         decimal_value = -decimal_value

#     return decimal_value


# def status_from_gga_quality(quality: int) -> int:
#     """
#     Chuyển GGA quality sang NavSatStatus.
#     """

#     if quality <= 0:
#         return NavSatStatus.STATUS_NO_FIX

#     if quality == 1:
#         return NavSatStatus.STATUS_FIX

#     if quality == 2:
#         return NavSatStatus.STATUS_SBAS_FIX

#     if quality in (4, 5):
#         return NavSatStatus.STATUS_GBAS_FIX

#     return NavSatStatus.STATUS_FIX


# class GpsNode(Node):

#     def __init__(self) -> None:
#         super().__init__('gps_node')

#         # ====================================================
#         # Tham số serial
#         # ====================================================

#         self.declare_parameter(
#             'port',
#             '/dev/ttyUSB2'
#         )

#         self.declare_parameter(
#             'baudrate',
#             38400
#         )

#         self.declare_parameter(
#             'frame_id',
#             'gps_link'
#         )

#         # ====================================================
#         # Điều kiện chấp nhận GPS
#         # ====================================================

#         self.declare_parameter(
#             'minimum_satellites',
#             8
#         )

#         self.declare_parameter(
#             'maximum_hdop',
#             2.0
#         )

#         # ====================================================
#         # Covariance
#         #
#         # Giữ đúng yêu cầu của bạn:
#         #   covariance_xy = 200
#         #
#         # GPS chỉ hiệu chỉnh chậm, không được kéo mạnh EKF.
#         # ====================================================

#         self.declare_parameter(
#             'covariance_xy',
#             200.0
#         )

#         self.declare_parameter(
#             'covariance_z',
#             400.0
#         )

#         # Bản GGA cũ quá thời gian này sẽ không được publish.
#         self.declare_parameter(
#             'stale_timeout',
#             2.0
#         )

#         # Timer kiểm tra bản tin mới.
#         # Dù timer chạy 20 Hz, mỗi GGA chỉ publish đúng một lần.
#         self.declare_parameter(
#             'timer_rate_hz',
#             20.0
#         )

#         self.declare_parameter(
#             'debug_nmea',
#             False
#         )

#         # ====================================================
#         # Đọc tham số
#         # ====================================================

#         self.port = str(
#             self.get_parameter('port').value
#         )

#         self.baudrate = int(
#             self.get_parameter('baudrate').value
#         )

#         self.frame_id = str(
#             self.get_parameter('frame_id').value
#         )

#         self.minimum_satellites = int(
#             self.get_parameter(
#                 'minimum_satellites'
#             ).value
#         )

#         self.maximum_hdop = float(
#             self.get_parameter(
#                 'maximum_hdop'
#             ).value
#         )

#         self.covariance_xy = float(
#             self.get_parameter(
#                 'covariance_xy'
#             ).value
#         )

#         self.covariance_z = float(
#             self.get_parameter(
#                 'covariance_z'
#             ).value
#         )

#         self.stale_timeout = float(
#             self.get_parameter(
#                 'stale_timeout'
#             ).value
#         )

#         self.timer_rate_hz = float(
#             self.get_parameter(
#                 'timer_rate_hz'
#             ).value
#         )

#         self.debug_nmea = bool(
#             self.get_parameter(
#                 'debug_nmea'
#             ).value
#         )

#         if self.timer_rate_hz <= 0.0:
#             self.timer_rate_hz = 20.0

#         # ====================================================
#         # Publisher
#         # ====================================================

#         self.publisher = self.create_publisher(
#             NavSatFix,
#             '/gps/fix',
#             10
#         )

#         # ====================================================
#         # Biến lưu bản GGA mới nhất
#         # ====================================================

#         self.data_lock = threading.Lock()

#         self.latest_fix: Optional[Dict[str, float]] = None
#         self.latest_fix_time = 0.0

#         # Mỗi GGA mới tăng sequence.
#         self.latest_sequence = 0

#         # Sequence cuối đã publish.
#         self.last_published_sequence = -1

#         self.running = True
#         self.serial_port: Optional[serial.Serial] = None

#         # ====================================================
#         # Khởi động thread serial
#         # ====================================================

#         self.serial_thread = threading.Thread(
#             target=self.serial_loop,
#             daemon=True
#         )

#         self.serial_thread.start()

#         self.timer = self.create_timer(
#             1.0 / self.timer_rate_hz,
#             self.publish_latest_fix
#         )

#         self.get_logger().info(
#             f'GPS serial: {self.port} @ {self.baudrate}'
#         )

#         self.get_logger().info(
#             f'GPS output: /gps/fix, frame_id={self.frame_id}'
#         )

#         self.get_logger().info(
#             'GPS filter: '
#             f'minimum_satellites={self.minimum_satellites}, '
#             f'maximum_hdop={self.maximum_hdop}'
#         )

#         self.get_logger().info(
#             'GPS covariance: '
#             f'xy={self.covariance_xy}, '
#             f'z={self.covariance_z}'
#         )

#         self.get_logger().info(
#             'Không dùng stationary lock, alpha filter '
#             'hoặc khóa tọa độ.'
#         )

#     def parse_gga(
#         self,
#         sentence: str
#     ) -> Optional[Dict[str, float]]:
#         """
#         Parse câu GGA.

#         Các trường quan trọng:

#         0: $GNGGA
#         1: UTC
#         2: latitude
#         3: N/S
#         4: longitude
#         5: E/W
#         6: quality
#         7: satellites
#         8: HDOP
#         9: altitude
#         """

#         if not (
#             sentence.startswith('$GNGGA')
#             or sentence.startswith('$GPGGA')
#             or sentence.startswith('$GBGGA')
#             or sentence.startswith('$GLGGA')
#         ):
#             return None

#         if not nmea_checksum_is_valid(sentence):
#             return None

#         payload = sentence.split('*', 1)[0]
#         fields = payload.split(',')

#         if len(fields) < 10:
#             return None

#         latitude = nmea_coordinate_to_decimal(
#             fields[2],
#             fields[3]
#         )

#         longitude = nmea_coordinate_to_decimal(
#             fields[4],
#             fields[5]
#         )

#         if latitude is None or longitude is None:
#             return None

#         try:
#             quality = int(fields[6] or 0)
#             satellites = int(fields[7] or 0)
#             hdop = float(fields[8])
#             altitude = float(fields[9] or 0.0)
#         except ValueError:
#             return None

#         if not math.isfinite(latitude):
#             return None

#         if not math.isfinite(longitude):
#             return None

#         if not math.isfinite(hdop):
#             return None

#         if not math.isfinite(altitude):
#             altitude = 0.0

#         return {
#             'latitude': latitude,
#             'longitude': longitude,
#             'altitude': altitude,
#             'quality': quality,
#             'satellites': satellites,
#             'hdop': hdop,
#         }

#     def serial_loop(self) -> None:
#         while self.running and rclpy.ok():
#             try:
#                 if (
#                     self.serial_port is None
#                     or not self.serial_port.is_open
#                 ):
#                     self.serial_port = serial.Serial(
#                         port=self.port,
#                         baudrate=self.baudrate,
#                         timeout=1.0
#                     )

#                     self.get_logger().info(
#                         f'Đã mở GPS {self.port}'
#                     )

#                 raw_line = self.serial_port.readline()

#                 if not raw_line:
#                     continue

#                 sentence = raw_line.decode(
#                     'ascii',
#                     errors='ignore'
#                 ).strip()

#                 if not sentence:
#                     continue

#                 if self.debug_nmea:
#                     self.get_logger().info(sentence)

#                 fix = self.parse_gga(sentence)

#                 if fix is None:
#                     continue

#                 with self.data_lock:
#                     self.latest_fix = fix
#                     self.latest_fix_time = time.monotonic()
#                     self.latest_sequence += 1

#             except serial.SerialException as error:
#                 self.get_logger().error(
#                     f'Lỗi serial GPS: {error}'
#                 )

#                 self.close_serial()
#                 time.sleep(1.0)

#             except Exception as error:
#                 self.get_logger().error(
#                     f'Lỗi đọc GPS: {error}'
#                 )

#                 time.sleep(0.1)

#     def publish_latest_fix(self) -> None:
#         with self.data_lock:
#             if self.latest_fix is None:
#                 return

#             fix = dict(self.latest_fix)
#             fix_time = self.latest_fix_time
#             sequence = self.latest_sequence

#         # ====================================================
#         # Không phát lặp cùng một GGA
#         # ====================================================

#         if sequence == self.last_published_sequence:
#             return

#         self.last_published_sequence = sequence

#         # ====================================================
#         # Bỏ dữ liệu đã cũ
#         # ====================================================

#         age = time.monotonic() - fix_time

#         if age > self.stale_timeout:
#             return

#         quality = int(fix['quality'])
#         satellites = int(fix['satellites'])
#         hdop = float(fix['hdop'])

#         # ====================================================
#         # Bỏ GPS không có fix
#         # ====================================================

#         if quality <= 0:
#             self.get_logger().warning(
#                 'Bỏ GPS: chưa có fix',
#                 throttle_duration_sec=5.0
#             )
#             return

#         # ====================================================
#         # Bỏ GPS thiếu vệ tinh
#         # ====================================================

#         if satellites < self.minimum_satellites:
#             self.get_logger().warning(
#                 'Bỏ GPS: '
#                 f'chỉ có {satellites} vệ tinh, '
#                 f'cần ít nhất {self.minimum_satellites}',
#                 throttle_duration_sec=5.0
#             )
#             return

#         # ====================================================
#         # Bỏ GPS có hình học vệ tinh xấu
#         # ====================================================

#         if hdop <= 0.0 or hdop > self.maximum_hdop:
#             self.get_logger().warning(
#                 'Bỏ GPS: '
#                 f'HDOP={hdop:.2f}, '
#                 f'giới hạn={self.maximum_hdop:.2f}',
#                 throttle_duration_sec=5.0
#             )
#             return

#         # ====================================================
#         # Publish NavSatFix
#         # ====================================================

#         message = NavSatFix()

#         message.header.stamp = (
#             self.get_clock().now().to_msg()
#         )

#         message.header.frame_id = self.frame_id

#         message.status.status = status_from_gga_quality(
#             quality
#         )

#         message.status.service = (
#             NavSatStatus.SERVICE_GPS
#         )

#         message.latitude = float(
#             fix['latitude']
#         )

#         message.longitude = float(
#             fix['longitude']
#         )

#         message.altitude = float(
#             fix['altitude']
#         )

#         # Giữ covariance_xy bằng 200.
#         message.position_covariance = [
#             self.covariance_xy, 0.0, 0.0,
#             0.0, self.covariance_xy, 0.0,
#             0.0, 0.0, self.covariance_z
#         ]

#         message.position_covariance_type = (
#             NavSatFix.COVARIANCE_TYPE_APPROXIMATED
#         )

#         self.publisher.publish(message)

#     def close_serial(self) -> None:
#         try:
#             if (
#                 self.serial_port is not None
#                 and self.serial_port.is_open
#             ):
#                 self.serial_port.close()
#         except Exception:
#             pass

#         self.serial_port = None

#     def destroy_node(self):
#         self.running = False
#         self.close_serial()

#         if self.serial_thread.is_alive():
#             self.serial_thread.join(timeout=1.0)

#         super().destroy_node()


# def main(args=None) -> None:
#     rclpy.init(args=args)

#     node = GpsNode()

#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.destroy_node()

#         if rclpy.ok():
#             rclpy.shutdown()


# if __name__ == '__main__':
#     main()