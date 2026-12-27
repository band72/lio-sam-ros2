# ouster-drv: older Ouster OS1 sensors

Connects LIO-SAM Studio to an OS1 with 16, 32, 64 or 128 channels and firmware 2.0 to 2.4. The driver that comes with ROS 2 Jazzy
(`ros-jazzy-ouster-ros`) refuses everything older than 2.4. This plugin uses version 0.13.2 of the same driver, which does not. It is
built in its own folder, `~/ouster_ws`, and a driver installed with apt is neither used nor changed.

## First time

```bash
plugins/ouster_drv/build_driver.sh
```

It downloads and builds the driver, and names the packages to install if some are missing.

## Use

1. Plug in the sensor, switch it on, and give it a minute. The network port needs the setting "Link-Local Only" (IPv4) if the sensor
   is plugged in directly.
2. In Studio, open **Ouster Sensor**, type the serial number from the label, and click **Connect**. A name or an address works too.
   If the serial number is not found, see [below](#the-serial-number-is-not-found).
3. The window shows the model, the channels and the firmware, which the sensor tells itself, and then how many scans and IMU messages
   come in every second: 10 and 100 for a sensor set to 1024x10. The first time this takes about 15 seconds, because the sensor
   restarts with its new settings. If nothing comes in, see [below](#the-sensor-answers-but-no-data-arrives).
4. **Record…** opens the recorder with the right topics.

Only one program can receive the sensor's data. If another driver is running, the window says so and does not start a second one.

**Add as lidar profile…** gives this lidar a name in the Settings tab (**Model**): its channels, points per turn, and where the IMU
inside it sits, all as the sensor reports them. **Remove this lidar profile** is in the Settings tab.

**Separate IMU:** tick the box before connecting. The scans are then stamped with this computer's clock, like the data of the other
IMU. Without it they have the sensor's own time, which starts at zero when the sensor is switched on. Type the topic of that IMU in the
recorder.

Connecting tells the sensor to send its data to this computer. The plugin does not save that on the sensor.

**Settings for mapping:** in a small room, choose **Survey grade** under "Quality preset" in the Settings tab, and save. It keeps the
sensor's own settings and makes the point spacing finer, which matters there. In a 15 second sample from a sensor that was moved about
in a tight place, the path ran off by more than 200 m with the outdoor spacing of `params_ouster64_own_imu.yaml` (0.4, 0.2 and 0.4 m),
and stayed within half a metre with 0.2, 0.1 and 0.2 m. A lidar needs to see walls or objects that are more than a metre away; keep it
clear of your body and of the table.

## If it does not connect

### The serial number is not found

The name that belongs to the serial number is only found if the sensor and this computer have addresses of the same network. A sensor
that was given a fixed address in an earlier setup, such as 192.168.x.x, is not found that way. It still has a second address that
starts with 169.254, and that one works. To find it, put the name of your network port in the first line (`ip -br link` lists them):

```bash
PORT=enp3s0
ping -c 3 ff02::1%$PORT
ip neigh show dev $PORT | grep bc:0f:a7
```

Ouster's hardware addresses start with `bc:0f:a7`. If a line comes out, the sensor is there. Put its address, which starts with `fe80`,
in this command in place of `fe80::...`, and leave the rest as it is:

```bash
curl -g "http://[fe80::...%25$PORT]/api/v1/system/network"
```

The answer has the address after `"link_local"`, such as `169.254.1.2/16`. Type it without the `/16` in the Ouster Sensor window.

If no line comes out: is the sensor switched on, for at least a minute? Does `ip -br link` say `UP` for the port? If it says `DOWN`, it is
the cable or the power.

### The sensor answers, but no data arrives

This is usually the firewall. The log in the window has the command that lets the data in, for the port the sensor is plugged in to:

```bash
sudo ufw allow in on enp3s0 to any port 7502,7503 proto udp
```

The firewall can stay on. The hint can come too early, while the sensor is still restarting: wait 15 seconds before you believe it.

## Which sensors

| Firmware | |
|---|---|
| older than 2.0 | not supported: the driver refuses it. Ask Ouster's support for an update that fits the sensor |
| 2.0 to 2.3 | this plugin |
| 2.4 | this plugin; the driver from apt is made for it too |
| newer | use the driver from apt. This plugin's driver knows firmware up to 3.1, but was not tried with it |

**With a real sensor:** an OS1-64 with firmware 2.4.0, on 27 December 2026. It sent 10 scans and 100 IMU messages every second, and none
were missing in a recording of 15 seconds.

**With recorded packets,** sent through the driver and into LIO-SAM by a stand-in that answers like a sensor:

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
