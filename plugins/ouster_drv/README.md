# ouster-drv: older Ouster OS1 sensors

Connects LIO-SAM Studio to an OS1 with 16, 32, 64 or 128 channels and firmware 2.0 to 2.3. The driver that comes with ROS 2 Jazzy
(`ros-jazzy-ouster-ros`) refuses these. This plugin uses version 0.13.2 of the same driver, which does not. It is built in its own
folder, `~/ouster_ws`, and a driver installed with apt is neither used nor changed.

## First time

```bash
plugins/ouster_drv/build_driver.sh
```

It downloads and builds the driver, and names the packages to install if some are missing.

## Use

1. Plug in the sensor, switch it on, and give it a minute. The network port needs the setting "Link-Local Only" (IPv4) if the sensor
   is plugged in directly.
2. In Studio, open **Ouster Sensor**, type the serial number from the label, and click **Connect**. A name or an address works too.
3. The window shows the model, the channels and the firmware, which the sensor tells itself, and then how many scans and IMU messages
   come in every second. If nothing comes in, it shows the command that lets the data through the firewall (UDP ports 7502 and 7503).
4. **Record…** opens the recorder with the right topics.

Only one program can receive the sensor's data. If another driver is running, the window says so and does not start a second one.

**Add as lidar profile…** gives this lidar a name in the Settings tab (**Model**): its channels, points per turn, and where the IMU
inside it sits, all as the sensor reports them. **Remove this lidar profile** is in the Settings tab.

**Separate IMU:** tick the box before connecting. The scans are then stamped with this computer's clock, like the data of the other
IMU. Without it they have the sensor's own time, which starts at zero when the sensor is switched on. Type the topic of that IMU in the
recorder.

## Which sensors

| Firmware | |
|---|---|
| older than 2.0 | not supported: Ouster's ROS 2 drivers never did. Ask Ouster's support for an update that fits the sensor |
| 2.0 to 2.3 | this plugin |
| 2.4 and newer | use the driver from apt. This plugin's driver knows firmware up to 3.1, but was not tried with it |

No sensor was connected in the tests. A stand-in answered like one and sent recorded packets, through the driver and into LIO-SAM:

| Channels | Packets | Firmware |
|---|---|---|
| 16 | every fourth channel of a 64-channel OS1, driving | 2.1 |
| 32 | a real OS1-32 (without IMU data), and every second channel of the 64 | 2.1 |
| 64 | a real OS1-64, driving; another one standing still | 2.1; 2.0 |
| 128 | a real OS1-128, three turns repeated | 2.3 |

## Files

| File | |
|---|---|
| `build_driver.sh` | downloads and builds the driver |
| `sensor.py` | asks the sensor what it is, and makes the lidar profile |
| `driver.py` | the driver's settings; starts and stops it; the firewall command |
| `rates.py` | counts what comes in |
| `window.py` | the window |

The profiles are stored by `plugins/params/profiles.py`, in `~/.config/lio-sam-studio/lidars.json`.

Tests: `python3 tests/test_ouster_drv.py`. `tests/ouster_stand_in.py` is the stand-in for a sensor.
