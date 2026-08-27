# foot_sensor_driver

ROS 2 driver for the 86-byte ESP32 foot-sensor serial protocol. The same
executable is launched once per foot, keeping serial reconnection, packet-loss
tracking, and diagnostics independent.

## Build

```bash
cd /workspaces/ResearchFall2026
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --base-paths foot_sensor_driver --packages-select foot_sensor_driver
source install/setup.bash
```

## Stable left and right USB names

Add the NUC user to `dialout`. Connect one ESP32 at a time and obtain its unique
serial number:

```bash
udevadm info --query=property --name=/dev/ttyACM0 | grep ID_SERIAL_SHORT
```

Create `/etc/udev/rules.d/99-foot-sensors.rules`, using the serial numbers identified for these two boards:

```text
SUBSYSTEM=="tty", ATTRS{serial}=="D0:CF:13:1D:80:48", SYMLINK+="foot_sensor_left", GROUP="dialout", MODE="0660"
SUBSYSTEM=="tty", ATTRS{serial}=="80:B5:4E:E3:21:BC", SYMLINK+="foot_sensor_right", GROUP="dialout", MODE="0660"
```

Using the unique serial number is important: vendor/product IDs are identical
for both boards and cannot prevent left/right swapping. If the boards expose no
unique serial number, use `ID_PATH`/`ID_PATH_TAG` to bind each physical NUC USB
port instead.

Reload the rules and reconnect both boards:

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
ls -l /dev/foot_sensor_left /dev/foot_sensor_right
```

## Run both feet

```bash
ros2 launch foot_sensor_driver foot_sensor_driver.launch.py
```

The launch file starts:

```text
/left/foot_sensor_driver   /dev/foot_sensor_left   /left/foot_sensors/data
/right/foot_sensor_driver  /dev/foot_sensor_right  /right/foot_sensors/data
```

Ports can be overridden without editing the launch file:

```bash
ros2 launch foot_sensor_driver foot_sensor_driver.launch.py \
  left_port:=/dev/ttyACM0 right_port:=/dev/ttyACM1
```

Check and record both feet with the robot topics:

```bash
ros2 topic hz /left/foot_sensors/data
ros2 topic hz /right/foot_sensors/data
ros2 topic echo /left/foot_sensors/data --once
ros2 bag record -a
```

`header.stamp` is the NUC ROS receipt time. `device_timestamp_us` is that
ESP32's monotonic acquisition timestamp, and `sequence` exposes dropped frames.

## Health and automatic recovery

Both instances publish standard, independently named status entries on
`/diagnostics`:

```bash
ros2 topic echo /diagnostics
```

Expected names are `/left/foot_sensor_driver/serial`,
`/left/foot_sensor_driver/sensors`, and their `/right/...` equivalents. They
report a missing USB device, an open port with no valid frames, stale data, CRC
errors, I2C controllers, multiplexers, valid sensor count, and missing sensor
IDs.

Each node continuously retries its own USB device. The ESP32 firmware rechecks
missing multiplexers and sensor channels every two seconds, so reconnecting one
foot does not require restarting either driver or disturb the other foot.
