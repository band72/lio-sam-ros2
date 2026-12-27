# params: the Settings tab

LIO-SAM's settings as a form. The sensors are drop-downs at the top; every setting is below, with what it does, its unit and the
values that can work. It edits the file chosen under **Configuration**. **Start SLAM** uses the values as shown, saved or not, and
each map keeps a copy (`params.yaml` in its folder).

| File | |
|---|---|
| `sensors.py` | the lidars and IMUs in the drop-downs, and the settings each stands for |
| `profiles.py` | the lidar profiles that were added in Studio |
| `detect.py` | finds out from a recording which lidar and IMU it has |
| `settings.py` | the settings, their limits, the presets, and which settings are left out and why |
| `params_file.py` | reads and changes a settings file; comments and all other lines stay as they are |
| `tab.py` | the form |

## Sensors

| Lidar | Read from | Checked on |
|---|---|---|
| Velodyne | PointCloud2 with `ring` and `time` | a real VLP-16 recording |
| Ouster | PointCloud2 with `ring` and `t` | a real 64-channel recording |
| Livox | PointCloud2 with `line` and `timestamp`. Its own `CustomMsg` format is converted first, by `scripts/convert_livox_bag.py` | made-up data only |

Choosing a recording fills in the lidar, its size, the topics, and whether the IMU measures orientation and reports g. A recording
does **not** say how a separate IMU is mounted: set `extrinsicTrans`, `extrinsicRot` and `extrinsicRPY` yourself if it is not lined
up with the lidar. The mounting of the IMUs inside Ouster and Livox lidars is known, except its position in the Livox HAP.

To add your own lidar, connect it in Studio's **Ouster Sensor** window and click **Add as lidar profile…** (see
[ouster_drv](../ouster_drv/README.md)). It is then in the **Model** list, until you remove it there. To add a model for everyone, add a line to
`LIDARS` in `sensors.py`.

## Presets

**Quality preset** fills in the tuning from `params_survey_grade.yaml`, `params_med_accuracy_slow.yaml` or
`params_med_accuracy_fast.yaml`, and leaves the sensors alone. **As last built** puts back everything
in the chosen file as it was when LIO-SAM was built.

ROS 2 refuses `1000` where it expects `1000.0`, and LIO-SAM then stops. The form always writes numbers the right way.

Tests: `python3 tests/test_params.py` (the window tests need a display) and `python3 tests/test_detect.py` (needs ROS 2).
