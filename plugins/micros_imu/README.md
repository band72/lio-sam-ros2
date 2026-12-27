# micros_imu: MicroStrain 3DM-GQ7 and 3DM-GX5-25

Connects LIO-SAM Studio to a MicroStrain IMU, shows whether its data arrives, and records it next to the lidar. A GQ7 also gives its
position, with RTK corrections if you have a service for them. The position is recorded, but LIO-SAM Studio does not use it in the map.

The plugin runs MicroStrain's own ROS 2 driver. Its settings started from
[3dmg-q7-gnss-imu](https://github.com/band72/3dmg-q7-gnss-imu).

- [First time](#first-time)
- [Use](#use): [with an Ouster](#together-with-an-ouster), [RTK corrections](#rtk-corrections), [making the map](#making-the-map)
- [Troubleshooting](#troubleshooting)
- [What was tested](#what-was-tested)

## First time

```bash
sudo apt install ros-jazzy-microstrain-inertial-driver
sudo apt install ros-jazzy-ntrip-client      # only for RTK corrections
```

If the sensor was already plugged in, unplug it and plug it in again: the driver brings the rule that lets you use its USB port.

## Use

1. Plug in the sensor's USB cable. A GQ7 needs its antennas for the position; for the IMU alone it does not.
2. In Studio, open **MicroStrain IMU**. Choose the device and the **IMU rate**: 100, 250 or 500 Hz. LIO-SAM asks for 200 or more.
3. Click **Connect**, and keep the sensor still for a few seconds while it finds out which way is up.
4. The window shows what the sensor is and what comes in every second. For a GQ7, wait for the position before you record.
5. **Record…** opens the recorder with the right topics. Type the lidar's topic, if it is not an Ouster that Studio has connected.

Studio finds the sensor by itself, also if both are plugged in. It remembers what you chose. Its settings are not saved on the sensor: they
are gone when you unplug it.

| Recorded topic | |
|---|---|
| `/ekf/imu/data` | acceleration, rotation and orientation |
| `/gnss_1/llh_position` | GQ7 only: the position of antenna 1, twice a second |

### Together with an Ouster

1. In **Ouster Sensor**, tick **I use a separate IMU** *before* you click Connect. The scans then have the same clock as the IMU.
   Studio warns you when you record without it.
2. Connect both sensors, in any order.
3. Click **Record…** in either window. The recorder has the topics of both.

### RTK corrections

Type the server, the port (mostly 2101), the mountpoint, and the user name and password if the service has them, then click **Connect**.
Leave the server empty to work without corrections.

| Position | Usually within |
|---|---|
| 3D Fix, SBAS | 1 to 3 m |
| RTK Float | some decimetres |
| RTK Fixed | some centimetres |

The login is kept in `~/.config/lio-sam-studio`, in files that only you can read. It is not encrypted. To remove it, empty the fields
and connect once, and delete `micros_corrections.yaml` in that folder.

### Making the map

Choosing the recording in Survey Processing fills in the IMU's topic. A recording does not say how the IMU is mounted, so in the
**Settings** tab choose for **IMU**:

- **Separate IMU, lined up with the lidar**, if both point the same way: x forward, y left, z up. The driver already turns the sensor's own
  axes, of which y points right and z down, so this fits a sensor that lies with its base down and its x arrow forward.
- Otherwise set `extrinsicRot` and `extrinsicRPY`, and in both cases `extrinsicTrans`: where the IMU is, seen from the lidar, in metres.

## Troubleshooting

The log in the window has everything the driver says. Lines with ERROR or FATAL matter; most lines with "does not support" are normal.

### It does not connect

| The window says | What to do |
|---|---|
| No MicroStrain sensor found | Check the cable, and use one that carries data. `lsusb` must show one more line when the sensor is plugged in: `STMicroelectronics Virtual COM Port` or `MicroStrain`. A GQ7 shows two |
| Found a 3DM-GX5-25, not a GQ7 | Choose the other device at the top |
| Another program already uses the sensor | Another Studio, or a driver that was started in a terminal, for example with `start_gq7.sh`. Stop it there. `fuser -v /dev/ttyACM0` tells which program it is |
| Studio is not allowed to use /dev/ttyACM0 | Install the driver, then unplug the sensor and plug it in again. `ls -l /dev/microstrain*` must then list it |
| It does not answer | Unplug it, wait five seconds, plug it in again |
| A program for this is not installed yet | Run the command that the log shows |
| The second USB port of the GQ7 was not found | It takes in the corrections. Unplug the sensor and plug it in again. Without corrections the second port is not needed |
| The driver stopped by itself | The last lines of the log say why. After a loose cable, just connect again |

### Connected, but something is wrong

| The window says | What to do |
|---|---|
| The sensor is getting ready | Normal for about two seconds. If it stays, put the sensor down and keep it still, then disconnect and connect |
| The driver runs, but no data arrives | Disconnect, unplug the sensor, plug it in again, connect |
| No data for … seconds | The cable is loose, or the computer went to sleep. Recording goes on, but with a gap that LIO-SAM cannot bridge: record again |
| The orientation is …° off from gravity | Leave the sensor still for ten seconds. If it stays, turn off `imuHasOrientation` in the Settings tab when you make the map. LIO-SAM then works with acceleration and rotation alone |

### The position

| The window says | What to do |
|---|---|
| No position yet | The antenna must see the sky. Check that its plug is screwed tight. The first time can take some minutes |
| Position stays at 3D Fix, though corrections arrive | Give it a few minutes under open sky, away from walls and trees. The base station should not be further than about 30 km |
| Position stays at RTK Float | The same. A metal plate under the antenna helps |
| Corrections: none yet | Many servers wait until they know where the sensor is, so wait for the position first |
| Corrections: stopped | The log says why, see below. The IMU goes on, and so does a recording |

| The log says | What to do |
|---|---|
| A program for this is not installed yet | Run the command below it in a terminal, then click **Fetch corrections again** |
| Received unauthorized response | The user name or password is wrong |
| Received sourcetable response | The mountpoint is wrong. The operator of the service has a list |
| Unable to connect socket to server | The server or port is wrong, or this computer has no internet connection |

To change the login, disconnect first. **Fetch corrections again** tries once more with the same login. Studio does not do that by itself,
because some services lock out users who keep trying with a wrong password.

### The map is bent or tilted

- **Clocks:** was **I use a separate IMU** ticked when the Ouster was connected?
- **Mounting:** see [Making the map](#making-the-map). With a wrong `extrinsicRot`, the path breaks away as soon as the sensor turns.
- **Recordings of a GQ7 with the topic `/imu/data`,** such as those made with 3dmg-q7-gnss-imu: the orientation in them is the wrong way
  round (see below). Turn off `imuHasOrientation` in the Settings tab.

## Why not /imu/data

The driver has two IMU topics. On a real GQ7 (firmware 1.0.08, driver 4.8.0) that lay still and tilted by 16°, the orientation was compared
with gravity:

| Topic | Off from gravity | |
|---|---|---|
| `/imu/data` | 31° | tilted the wrong way: twice the tilt |
| `/ekf/imu/data` | less than 1° | from the sensor's own filter. This plugin uses it |

The driver takes its clock from the first one, so that has to run too. Without it, two of three messages of the second had the same time
stamp as the one before, at 500 Hz.

## What was tested

**A real 3DM-GQ7** with firmware 1.0.08, on 27 December 2026:

- At 100, 250 and 500 Hz the messages came in evenly, with time steps right to 0.1 ms.
- In a recording of 12 seconds at 250 Hz no message was missing, and the orientation was never more than 0.8° off from gravity.
- The position arrived twice a second, as 3D Fix.
- Corrections went from a make-believe server into the driver, and the sensor's position went back to the server.

**Not tested yet:** a 3DM-GX5-25 with this plugin, RTK Float and RTK Fixed with a real service, and a map from an Ouster together with this
IMU. If you try one of these, watch for the warning about gravity in the window.

## Files

| File | |
|---|---|
| `sensor.py` | finds the sensor and asks it what it is |
| `driver.py` | settings and commands for the driver and the corrections, and the login |
| `arrivals.py` | counts what comes in, and compares the orientation with gravity |
| `window.py` | the window |

Tests: `python3 tests/test_micros_imu.py`, with a make-believe sensor (`tests/micros_stand_in.py`).
