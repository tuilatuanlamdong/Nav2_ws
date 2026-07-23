# hwt901b_485_ros2

ROS 2 Python driver for WITMotion HWT901B RS485 Modbus IMU via USB-RS485 adapter.

## Parameters

- `port`: default `/dev/ttyUSB0`
- `baudrate`: default `9600`
- `address`: default `80` decimal = `0x50`
- `output_rate_hz`: polling/output frequency, default `50.0`
- `frame_id`: default `imu_link`
- `publish_mag`: default `false`
- `debug`: print TX/RX hex, default `false`

## Build

```bash
cd ~/ros2_ws/src
cp -r /path/to/hwt901b_485_ros2 .
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select hwt901b_485_ros2
source install/setup.bash
```

If pyserial is missing:

```bash
sudo apt install python3-serial
# or
pip install pyserial
```

## Run

```bash
ros2 launch hwt901b_485_ros2 hwt901b_485.launch.py port:=/dev/ttyUSB0 baudrate:=9600 address:=80 output_rate_hz:=50
```

For 100 Hz:

```bash
ros2 launch hwt901b_485_ros2 hwt901b_485.launch.py port:=/dev/ttyUSB0 baudrate:=115200 address:=80 output_rate_hz:=100
```

## Check

```bash
ros2 topic echo /imu/data_raw
ros2 topic hz /imu/data_raw
```

## Wiring

```text
USB-RS485 A  -> HWT901B A
USB-RS485 B  -> HWT901B B
USB-RS485 GND -> HWT901B GND
External V+  -> HWT901B VCC
External GND -> HWT901B GND
```

If no data: swap A/B, check external power, check baudrate, try `address:=1`.
