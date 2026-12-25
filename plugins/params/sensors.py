"""The lidars and IMUs that can be chosen, and the settings each one stands for."""
from .settings import IDENTITY, SETTINGS

OTHER = "Other"
MAKES = {"Velodyne": "velodyne", "Ouster": "ouster", "Livox": "livox"}  # shown -> `sensor` in the settings file


def _lidar(channels, columns, nearest):
    return {"N_SCAN": channels, "Horizon_SCAN": columns, "lidarMinRange": nearest}


# Livox: lines, and the most points on one line in a scan. Values from lio-sam-offline's plugins/sensors.
LIDARS = {
    "velodyne": {"VLP-16": _lidar(16, 1800, 1.0), "HDL-32E or VLP-32C": _lidar(32, 1800, 1.0), "VLS-128": _lidar(128, 1800, 1.0)},
    "ouster": {f"{n} channels, {c} per turn": _lidar(n, c, 1.0) for n in (16, 32, 64, 128) for c in (512, 1024, 2048)},
    "livox": {"Mid-360": _lidar(4, 6000, 0.5), "Avia": _lidar(6, 6000, 1.0), "HAP": _lidar(6, 9000, 1.0)},
}
# What the makes' own drivers call their topics
TOPICS = {"velodyne": ("/velodyne_points", "/imu/data"), "ouster": ("/ouster/points", "/ouster/imu"),
          "livox": ("/livox/lidar", "/livox/imu")}


def _imu(orientation, in_g=False, trans=(0.0, 0.0, 0.0), rot=IDENTITY):
    return {"imuHasOrientation": orientation, "imuAccelerationInG": in_g, "extrinsicTrans": trans,
            "extrinsicRot": rot, "extrinsicRPY": IDENTITY}


SEPARATE = "Separate IMU, lined up with the lidar"
OWN_MOUNTING = "Separate IMU, other mounting (set it below)"
HALF_TURN = (-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0)
IMUS = {
    "velodyne": {},  # none inside
    "ouster": {"Inside the Ouster (points in os_lidar)": _imu(False, trans=(-0.006, 0.012, -0.029), rot=HALF_TURN),
               "Inside the Ouster (points in os_sensor)": _imu(False, trans=(0.006, -0.012, 0.008))},
    "livox": {"Inside the Mid-360": _imu(False, True, (0.011, 0.02329, -0.04412)),
              "Inside the Avia": _imu(False, True, (-0.04165, -0.02326, 0.0284)),
              "Inside the HAP (position not known)": _imu(False, True)},
}


def imu_choices(sensor):
    return {**IMUS.get(sensor, {}), SEPARATE: _imu(True)}


def same(values, wanted):
    return all(values.get(k) == v for k, v in wanted.items())


def lidar_name(values):
    """The model these settings are for. The nearest point is a matter of taste, so it does not count."""
    for name, model in LIDARS.get(values["sensor"], {}).items():
        if same(values, {k: v for k, v in model.items() if k != "lidarMinRange"}):
            return name
    return OTHER


def imu_name(values):
    return next((name for name, imu in imu_choices(values["sensor"]).items() if same(values, imu)), OWN_MOUNTING)


def for_recording(found, saved):
    """The settings for a recording: `found` is from detect.py, `saved` the values in the settings file."""
    values = {k: found[k] for k in ("sensor", "N_SCAN", "Horizon_SCAN", "pointCloudTopic", "imuTopic") if found.get(k)}
    sensor = values.get("sensor")
    if sensor and sensor != saved.get("sensor"):
        values["lidarMinRange"] = next(iter(LIDARS[sensor].values()))["lidarMinRange"]
    if found.get("imuTopic"):
        inside = IMUS.get(sensor, {})
        if not found["orientation"] and inside:
            names = list(inside)
            if sensor == "ouster":
                name = names["os_sensor" in found.get("frame", "")]
            else:
                name = names[0] if found.get("N_SCAN") == 4 else names[1]
            values.update(inside[name], imuAccelerationInG=found["in_g"])
        else:
            values.update(imuHasOrientation=found["orientation"], imuAccelerationInG=found["in_g"])
            mounting = {k: saved.get(k) for k in ("extrinsicTrans", "extrinsicRot")}
            if any(same(mounting, {k: imu[k] for k in mounting}) for m in IMUS.values() for imu in m.values()):
                values.update({k: _imu(True)[k] for k in ("extrinsicTrans", "extrinsicRot", "extrinsicRPY")})
    assert set(values) <= set(SETTINGS)
    return values


def describe(found):
    """One or two lines for the user."""
    make = next((k for k, v in MAKES.items() if v == found.get("sensor")), None)
    lines = []
    if make:
        size = f"{found['N_SCAN']} lines" if make == "Livox" else f"{found['N_SCAN']} channels, {found['Horizon_SCAN']} per turn"
        imu = "no IMU" if not found.get("imuTopic") else \
            "IMU with orientation" if found["orientation"] else "IMU without orientation"
        lines.append(f"{make}, {size}. {imu}.")
    return " ".join(lines + found.get("notes", []))
