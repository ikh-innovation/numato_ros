
Add the following line to the ```/etc/udev/rules.d/99-custom.rules```

```sh
SUBSYSTEM=="tty",ACTION=="add", ATTRS{idVendor}=="2a19", ATTRS{idProduct}=="0802", MODE="0777", ENV{ID_MM_DEVICE_IGNORE}="1", SYMLINK+="ttyNUMATO"
```
For Ubuntu 18 based systems, also edit the file ```/lib/systemd/system/ModemManager.service``` and change the ```filter-policy``` from ```strict``` to ```default```

```sh
ExecStart=/usr/sbin/ModemManager --filter-policy=default
```

# Numato Driver ROS Node

## Overview

ROS driver for the Numato Lab 32 channel USB GPIO module. It publishes debounced digital inputs
and bumpers, and drives output and constant pins from ROS topics.

A single I/O thread owns the serial port. Every poll cycle it writes the pending outputs, reads
all 32 pins with one `gpio readall` and debounces them. Input topics are published **only while
the input data is valid**: the port is open, a full debounce window has been sampled since the
(re)connection, and the last good read is not older than `~stale_timeout`. While the data is not
valid nothing is published, so consumers never receive stale or default values.

`~serial_port_state` is `True` exactly while the input data is valid (with no inputs configured:
while the port is open). The bumper handler stops the robot when it turns `False`.

Recovery is automatic: after `~max_read_failures` consecutive bad or missing answers, or any port
error, the port is closed and reopened every `~reconnect_period`. Constants and the last
commanded outputs are written again after every reconnection. On shutdown the outputs are set to
their logical `False` (`~reset_outputs_on_shutdown`).

## Requirements

- ROS Melodic (Python 2), `ikh_ros_msgs`, `python-serial`

## Parameters

| Parameter | Default | Description |
|---|---|---|
| `~port` | `/dev/ttyNUMATO` | Serial port |
| `~baudrate` | `9600` | Baud rate (ignored by the USB CDC device) |
| `~timeout` | `0.5` | Maximum time to wait for a complete answer (s) |
| `~poll_rate` | `30.0` | Input poll rate (Hz) |
| `~debounce_time` | `0.06` | A level must hold for this long before it is accepted (s); `0` disables debouncing |
| `~stale_timeout` | `1.0` | Inputs become invalid when the last good read is older than this (s) |
| `~max_read_failures` | `3` | Consecutive failed reads before the port is reopened |
| `~reconnect_period` | `1.0` | Delay between reconnection attempts (s) |
| `~reset_outputs_on_shutdown` | `true` | Set the outputs to logical `False` on shutdown |
| `~inputs`, `~bumper_v2`, `~outputs`, `~constants` | `{}` | Pin configuration, see [config/io.yaml](config/io.yaml) |

The configuration is validated at startup: pins must be integers in `[0, 31]`, `logic` must be
`Normal` or `Inverted`, `rate` must be positive, and a pin can be driven by only one output or
constant. An invalid configuration stops the node with an error.

## Topics

- Inputs (`~inputs`, `ikh_ros_msgs/Labjack_dout`) and bumpers (`~bumper_v2`,
  `ikh_ros_msgs/Bumper_v2`): published as soon as their pins change and otherwise at their
  configured `rate`, while somebody subscribes and the data is valid. `header.stamp` is the time
  of the read the state comes from; `header.frame_id` is the topic name.
- Outputs (`~outputs`, `std_msgs/Bool`): subscribed; the pin is written on the next poll cycle.
- `~serial_port_state` (`std_msgs/Bool`, latched): input data valid.

## Usage

```bash
roslaunch numato_ros numato_ros.launch
```

## Tests

The tests run against a fake Numato served on a pseudo-terminal
([test/fake_numato.py](test/fake_numato.py)), including fault injection (garbage, missing or
malformed answers, slow answers, unplug and replug):

```bash
catkin_make run_tests_numato_ros
```
