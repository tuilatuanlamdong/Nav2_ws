# #!/usr/bin/env python3
# import math
# import struct
# import time

# import rclpy
# from rclpy.node import Node
# from sensor_msgs.msg import Imu, MagneticField
# import serial


# G = 9.80665
# YAW_OFFSET_DEG = 0.0


# def crc16_modbus(data: bytes) -> bytes:
#     crc = 0xFFFF
#     for b in data:
#         crc ^= b
#         for _ in range(8):
#             if crc & 0x0001:
#                 crc = (crc >> 1) ^ 0xA001
#             else:
#                 crc >>= 1
#     return struct.pack('<H', crc)


# def u16_to_i16(value: int) -> int:
#     return value - 65536 if value >= 32768 else value


# def euler_to_quaternion(roll: float, pitch: float, yaw: float):
#     cr = math.cos(roll * 0.5)
#     sr = math.sin(roll * 0.5)
#     cp = math.cos(pitch * 0.5)
#     sp = math.sin(pitch * 0.5)
#     cy = math.cos(yaw * 0.5)
#     sy = math.sin(yaw * 0.5)

#     qx = sr * cp * cy - cr * sp * sy
#     qy = cr * sp * cy + sr * cp * sy
#     qz = cr * cp * sy - sr * sp * cy
#     qw = cr * cp * cy + sr * sp * sy
#     return qx, qy, qz, qw


# class HWT901B485Node(Node):
#     def __init__(self):
#         super().__init__('hwt901b_485_node')

#         self.declare_parameter('port', '/dev/ttyUSB1')
#         self.declare_parameter('baudrate', 115200)
#         self.declare_parameter('address', 0x50)
#         self.declare_parameter('output_rate_hz', 50.0)
#         self.declare_parameter('frame_id', 'imu_link')
#         self.declare_parameter('publish_mag', False)
#         self.declare_parameter('debug', False)
  

#         self.port = self.get_parameter('port').value
#         self.baudrate = int(self.get_parameter('baudrate').value)
#         self.address = int(self.get_parameter('address').value)
#         self.output_rate_hz = float(self.get_parameter('output_rate_hz').value)
#         self.frame_id = self.get_parameter('frame_id').value
#         self.publish_mag = bool(self.get_parameter('publish_mag').value)
#         self.debug = bool(self.get_parameter('debug').value)
      
#         if self.output_rate_hz <= 0.0:
#             raise ValueError('output_rate_hz must be > 0')

#         self.ser = serial.Serial(
#             port=self.port,
#             baudrate=self.baudrate,
#             bytesize=serial.EIGHTBITS,
#             parity=serial.PARITY_NONE,
#             stopbits=serial.STOPBITS_ONE,
#             timeout=min(0.05, max(0.005, 0.5 / self.output_rate_hz)),
#         )

#         self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
#         self.mag_pub = self.create_publisher(MagneticField, 'imu/mag', 10) if self.publish_mag else None

#         self.timer = self.create_timer(1.0 / self.output_rate_hz, self.timer_callback)
#         self.last_warn_time = 0.0

#         self.get_logger().info(
#             f'HWT901B RS485 node started | port={self.port}, baudrate={self.baudrate}, '
#             f'address=0x{self.address:02X}, output_rate_hz={self.output_rate_hz}'
#         )

#     def read_registers(self, start_reg: int, num_regs: int):
#         request = bytes([
#             self.address,
#             0x03,
#             (start_reg >> 8) & 0xFF,
#             start_reg & 0xFF,
#             (num_regs >> 8) & 0xFF,
#             num_regs & 0xFF,
#         ])
#         request += crc16_modbus(request)

#         try:
#             self.ser.reset_input_buffer()
#             self.ser.write(request)
#             response_len = 5 + 2 * num_regs
#             resp = self.ser.read(response_len)
#         except serial.SerialException as exc:
#             self.get_logger().error(f'Serial error: {exc}')
#             return None

#         if self.debug:
#             self.get_logger().info(f'TX: {request.hex(" ")} | RX: {resp.hex(" ")}')

#         if len(resp) != response_len:
#             return None
#         if resp[0] != self.address or resp[1] != 0x03:
#             return None
#         if resp[2] != 2 * num_regs:
#             return None
#         if crc16_modbus(resp[:-2]) != resp[-2:]:
#             return None

#         payload = resp[3:-2]
#         regs = []
#         for i in range(0, len(payload), 2):
#             regs.append((payload[i] << 8) | payload[i + 1])
#         return regs

#     def warn_throttled(self, msg: str):
#         now = time.time()
#         if now - self.last_warn_time > 2.0:
#             self.get_logger().warning(msg)
#             self.last_warn_time = now

#     def timer_callback(self):
#         # HWT901B Modbus common register map:
#         # 0x34-0x36: acceleration X/Y/Z
#         # 0x37-0x39: angular velocity X/Y/Z
#         # 0x3D-0x3F: roll/pitch/yaw angle
#         # Read 12 regs from 0x34 to include 0x3D-0x3F.
#         regs = self.read_registers(start_reg=0x34, num_regs=12)
#         if regs is None:
#             self.warn_throttled('No valid Modbus response. Check A/B, power, baudrate, address.')
#             return

#         ax_raw = u16_to_i16(regs[0])
#         ay_raw = u16_to_i16(regs[1])
#         az_raw = u16_to_i16(regs[2])

#         gx_raw = u16_to_i16(regs[3])
#         gy_raw = u16_to_i16(regs[4])
#         gz_raw = u16_to_i16(regs[5])

#         # regs[6], regs[7], regs[8] may be magnetic field depending on firmware.
#         roll_raw = u16_to_i16(regs[9])
#         pitch_raw = u16_to_i16(regs[10])
#         yaw_raw = u16_to_i16(regs[11])

#         ax = ax_raw / 32768.0 * 16.0 * G
#         ay = ay_raw / 32768.0 * 16.0 * G
#         az = az_raw / 32768.0 * 16.0 * G

#         gx = math.radians(gx_raw / 32768.0 * 2000.0)
#         gy = math.radians(gy_raw / 32768.0 * 2000.0)
#         gz = math.radians(gz_raw / 32768.0 * 2000.0)

#         roll = math.radians(roll_raw / 32768.0 * 180.0)
#         pitch = math.radians(pitch_raw / 32768.0 * 180.0)
#         yaw = math.radians(yaw_raw / 32768.0 * 180.0)
#         yaw -= math.radians(YAW_OFFSET_DEG)
#         yaw = math.atan2(math.sin(yaw), math.cos(yaw))
#         qx, qy, qz, qw = euler_to_quaternion(roll, pitch, yaw)

#         msg = Imu()
#         msg.header.stamp = self.get_clock().now().to_msg()
#         msg.header.frame_id = self.frame_id

#         msg.orientation.x = qx
#         msg.orientation.y = qy
#         msg.orientation.z = qz
#         msg.orientation.w = qw

#         msg.angular_velocity.x = gx
#         msg.angular_velocity.y = gy
#         msg.angular_velocity.z = gz

#         msg.linear_acceleration.x = ax
#         msg.linear_acceleration.y = ay
#         msg.linear_acceleration.z = az

#         # Unknown covariance: set to -1 for orientation if you do not want EKF to use it.
#         # Here we publish orientation from sensor, so leave covariance as zeros by default.
#         self.imu_pub.publish(msg)

#         if self.publish_mag and self.mag_pub is not None:
#             mx_raw = u16_to_i16(regs[6])
#             my_raw = u16_to_i16(regs[7])
#             mz_raw = u16_to_i16(regs[8])
#             mag = MagneticField()
#             mag.header = msg.header
#             # WIT magnetic raw scale is firmware-dependent. Publish raw as microtesla approximation.
#             mag.magnetic_field.x = mx_raw * 1e-6
#             mag.magnetic_field.y = my_raw * 1e-6
#             mag.magnetic_field.z = mz_raw * 1e-6
#             self.mag_pub.publish(mag)


# def main(args=None):
#     rclpy.init(args=args)
#     node = HWT901B485Node()

#     try:
#         rclpy.spin(node)

#     except KeyboardInterrupt:
#         pass

#     finally:
#         if hasattr(node, 'ser') and node.ser.is_open:
#             node.ser.close()

#         node.destroy_node()

#         if rclpy.ok():
#             rclpy.shutdown()


# if __name__ == '__main__':
#     main()




#!/usr/bin/env python3

import math
import struct
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField
import serial


G = 9.80665

# Góc bù cố định giữa hướng IMU và hướng đầu robot.
# Không phải sai số ±10 độ và không phải covariance.
YAW_OFFSET_DEG = -10.0


def crc16_modbus(data: bytes) -> bytes:
    crc = 0xFFFF

    for b in data:
        crc ^= b

        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1

    return struct.pack('<H', crc)


def u16_to_i16(value: int) -> int:
    return value - 65536 if value >= 32768 else value


def euler_to_quaternion(
    roll: float,
    pitch: float,
    yaw: float
):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)

    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)

    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy

    return qx, qy, qz, qw


class HWT901B485Node(Node):

    def __init__(self):
        super().__init__('hwt901b_485_node')

        self.declare_parameter('port', '/dev/ttyUSB1')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('address', 0x50)
        self.declare_parameter('output_rate_hz', 50.0)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('publish_mag', False)
        self.declare_parameter('debug', False)

        self.port = self.get_parameter('port').value
        self.baudrate = int(
            self.get_parameter('baudrate').value
        )
        self.address = int(
            self.get_parameter('address').value
        )
        self.output_rate_hz = float(
            self.get_parameter('output_rate_hz').value
        )
        self.frame_id = self.get_parameter('frame_id').value
        self.publish_mag = bool(
            self.get_parameter('publish_mag').value
        )
        self.debug = bool(
            self.get_parameter('debug').value
        )

        if self.output_rate_hz <= 0.0:
            raise ValueError('output_rate_hz must be > 0')

        self.ser = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=min(
                0.05,
                max(0.005, 0.5 / self.output_rate_hz)
            ),
        )

        self.imu_pub = self.create_publisher(
            Imu,
            'imu/data_raw',
            10
        )

        self.mag_pub = (
            self.create_publisher(
                MagneticField,
                'imu/mag',
                10
            )
            if self.publish_mag
            else None
        )

        self.timer = self.create_timer(
            1.0 / self.output_rate_hz,
            self.timer_callback
        )

        self.last_warn_time = 0.0

        self.get_logger().info(
            f'HWT901B RS485 node started | '
            f'port={self.port}, '
            f'baudrate={self.baudrate}, '
            f'address=0x{self.address:02X}, '
            f'output_rate_hz={self.output_rate_hz}'
        )

    def read_registers(
        self,
        start_reg: int,
        num_regs: int
    ):
        request = bytes([
            self.address,
            0x03,
            (start_reg >> 8) & 0xFF,
            start_reg & 0xFF,
            (num_regs >> 8) & 0xFF,
            num_regs & 0xFF,
        ])

        request += crc16_modbus(request)

        try:
            self.ser.reset_input_buffer()
            self.ser.write(request)

            response_len = 5 + 2 * num_regs
            resp = self.ser.read(response_len)

        except serial.SerialException as exc:
            self.get_logger().error(
                f'Serial error: {exc}'
            )
            return None

        if self.debug:
            self.get_logger().info(
                f'TX: {request.hex(" ")} | '
                f'RX: {resp.hex(" ")}'
            )

        if len(resp) != response_len:
            return None

        if resp[0] != self.address or resp[1] != 0x03:
            return None

        if resp[2] != 2 * num_regs:
            return None

        if crc16_modbus(resp[:-2]) != resp[-2:]:
            return None

        payload = resp[3:-2]
        regs = []

        for i in range(0, len(payload), 2):
            regs.append(
                (payload[i] << 8) | payload[i + 1]
            )

        return regs

    def warn_throttled(self, msg: str):
        now = time.time()

        if now - self.last_warn_time > 2.0:
            self.get_logger().warning(msg)
            self.last_warn_time = now

    def timer_callback(self):
        # HWT901B Modbus common register map:
        # 0x34-0x36: acceleration X/Y/Z
        # 0x37-0x39: angular velocity X/Y/Z
        # 0x3A-0x3C: magnetic field X/Y/Z
        # 0x3D-0x3F: roll/pitch/yaw
        regs = self.read_registers(
            start_reg=0x34,
            num_regs=12
        )

        if regs is None:
            self.warn_throttled(
                'No valid Modbus response. '
                'Check A/B, power, baudrate, address.'
            )
            return

        ax_raw = u16_to_i16(regs[0])
        ay_raw = u16_to_i16(regs[1])
        az_raw = u16_to_i16(regs[2])

        gx_raw = u16_to_i16(regs[3])
        gy_raw = u16_to_i16(regs[4])
        gz_raw = u16_to_i16(regs[5])

        # regs[6], regs[7], regs[8]:
        # magnetic field tùy firmware.
        roll_raw = u16_to_i16(regs[9])
        pitch_raw = u16_to_i16(regs[10])
        yaw_raw = u16_to_i16(regs[11])

        # Gia tốc: raw -> m/s²
        ax = ax_raw / 32768.0 * 16.0 * G
        ay = ay_raw / 32768.0 * 16.0 * G
        az = az_raw / 32768.0 * 16.0 * G

        # Tốc độ góc: raw -> rad/s
        gx = math.radians(
            gx_raw / 32768.0 * 2000.0
        )
        gy = math.radians(
            gy_raw / 32768.0 * 2000.0
        )
        gz = math.radians(
            gz_raw / 32768.0 * 2000.0
        )

        # Góc Euler: raw -> radian
        roll = math.radians(
            roll_raw / 32768.0 * 180.0
        )
        pitch = math.radians(
            pitch_raw / 32768.0 * 180.0
        )
        yaw = math.radians(
            yaw_raw / 32768.0 * 180.0
        )

        # Bù lệch cố định 10 độ.
        yaw -= math.radians(YAW_OFFSET_DEG)

        # Chuẩn hóa yaw về khoảng [-pi, pi].
        yaw = math.atan2(
            math.sin(yaw),
            math.cos(yaw)
        )

        qx, qy, qz, qw = euler_to_quaternion(
            roll,
            pitch,
            yaw
        )

        msg = Imu()

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )
        msg.header.frame_id = self.frame_id

        msg.orientation.x = qx
        msg.orientation.y = qy
        msg.orientation.z = qz
        msg.orientation.w = qw

        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz

        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az

        # =====================================================
        # PHẦN ĐƯỢC THÊM: COVARIANCE IMU
        #
        # EKF của bạn hiện dùng:
        #   orientation yaw
        #   angular_velocity.z
        #
        # Các giá trị dưới đây là giá trị khởi đầu để test.
        # Sau đó cần đo dữ liệu đứng yên để tính lại chính xác.
        # =====================================================

        # Orientation covariance:
        # phần tử 0: roll
        # phần tử 4: pitch
        # phần tử 8: yaw
        msg.orientation_covariance = [
            0.05, 0.0, 0.0,
            0.0, 0.05, 0.0,
            0.0, 0.0, 0.03,
        ]

        # Angular velocity covariance:
        # phần tử 0: gyro X
        # phần tử 4: gyro Y
        # phần tử 8: gyro Z
        msg.angular_velocity_covariance = [
            0.02, 0.0, 0.0,
            0.0, 0.02, 0.0,
            0.0, 0.0, 0.01,
        ]

        # Linear acceleration covariance.
        # EKF hiện chưa sử dụng ax, ay, az.
        msg.linear_acceleration_covariance = [
            0.20, 0.0, 0.0,
            0.0, 0.20, 0.0,
            0.0, 0.0, 0.30,
        ]

        self.imu_pub.publish(msg)

        if self.publish_mag and self.mag_pub is not None:
            mx_raw = u16_to_i16(regs[6])
            my_raw = u16_to_i16(regs[7])
            mz_raw = u16_to_i16(regs[8])

            mag = MagneticField()
            mag.header = msg.header

            # Tỉ lệ từ trường phụ thuộc firmware.
            mag.magnetic_field.x = mx_raw * 1e-6
            mag.magnetic_field.y = my_raw * 1e-6
            mag.magnetic_field.z = mz_raw * 1e-6

            self.mag_pub.publish(mag)


def main(args=None):
    rclpy.init(args=args)

    node = HWT901B485Node()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if hasattr(node, 'ser') and node.ser.is_open:
            node.ser.close()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
