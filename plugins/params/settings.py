"""LIO-SAM's settings that can be tuned: what each does, and which values can work. No window here."""
import math
import re
from dataclasses import dataclass


@dataclass(frozen=True)
class Setting:
    name: str         # as in the settings file
    default: object   # what LIO-SAM-V2 uses when the file does not have it; its type is the setting's type
    unit: str
    help: str
    low: float = None
    high: float = None
    above: bool = False  # `low` itself is not allowed
    choices: tuple = ()      # the only values
    common: tuple = ()       # offered, but others can be typed
    hardware: bool = False  # describes the equipment, so a preset leaves it alone


@dataclass(frozen=True)
class Group:
    title: str
    settings: tuple
    note: str = ""


IDENTITY = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
S = Setting

GROUPS = (
    Group("Lidar", (
        S("sensor", "ouster", "", "Format of the points", choices=("velodyne", "ouster", "livox"), hardware=True),
        S("N_SCAN", 64, "", "Channels. Livox: lines, 4 for the Mid-360 and 6 for the Avia and HAP", 1, 1024, common=(16, 32, 64, 128), hardware=True),
        S("Horizon_SCAN", 512, "", "Points per turn and channel. Velodyne 1800; Ouster 512, 1024 or 2048; Livox: most points on a line in one scan", 1, 65536,
          common=(512, 1024, 1800, 2048, 6000), hardware=True),
        S("pointCloudTopic", "points", "", "Name of the lidar topic in the recording", hardware=True),
    ), "Describes your equipment. Presets do not change it."),
    Group("IMU", (
        S("imuTopic", "imu/data", "", "Name of the IMU topic in the recording", hardware=True),
        S("imuHasOrientation", True, "", "Off for a 6-axis IMU, such as the one inside an Ouster", hardware=True),
        S("imuAccelerationInG", False, "", "On for the IMU inside a Livox, which reports g instead of m/s²", hardware=True),
        S("extrinsicTrans", (0.0, 0.0, 0.0), "m", "Where the IMU is, seen from the lidar: x, y, z", hardware=True),
        S("extrinsicRot", IDENTITY, "", "Turns acceleration and rotation from the IMU's axes to the lidar's", hardware=True),
        S("extrinsicRPY", IDENTITY, "", "Turns the IMU's orientation to the lidar's axes", hardware=True),
    ), "Describes your equipment. Presets do not change it."),
    Group("Point spacing (voxel filters)", (
        S("odometrySurfLeafSize", 0.4, "m", "Thins the surface points of each scan. 0.4 outdoors, 0.2 indoors", 0, above=True),
        S("mappingCornerLeafSize", 0.2, "m", "Thins the edge points in the map. 0.2 outdoors, 0.1 indoors", 0, above=True),
        S("mappingSurfLeafSize", 0.4, "m", "Thins the surface points in the map. 0.4 outdoors, 0.2 indoors", 0, above=True),
    ), "Smaller keeps more points: more detail, but slower."),
    Group("Lidar range", (
        S("lidarMinRange", 5.5, "m", "Ignores closer points, such as the vehicle or the operator", 0),
        S("lidarMaxRange", 1000.0, "m", "Ignores points further away, which are less accurate", 0, above=True),
    )),
    Group("Edges and surfaces", (
        S("edgeThreshold", 1.0, "", "Roughness above which a point counts as an edge", 0),
        S("surfThreshold", 0.1, "", "Almost no effect: every point that is not an edge is used", 0, above=True),
        S("edgeFeatureMinValidNum", 10, "", "A scan with fewer edge points is not matched to the map", 0),
        S("surfFeatureMinValidNum", 100, "", "A scan with fewer surface points is not matched to the map", 0),
    )),
    Group("Keyframes and matching", (
        S("surroundingkeyframeAddingDistThreshold", 1.0, "m", "Keeps a scan after moving this far. Smaller: denser map, slower", 0),
        S("surroundingkeyframeAddingAngleThreshold", 0.2, "rad", "Keeps a scan after turning this much", 0),
        S("surroundingKeyframeDensity", 2.0, "m", "Spacing of the earlier scans that a new scan is matched to", 0, above=True),
        S("surroundingKeyframeSearchRadius", 50.0, "m", "Matches a scan to earlier ones within this distance", 0, above=True),
        S("surroundingKeyframeSize", 50, "", "Changes nothing: LIO-SAM-V2 reads it but does not use it", 1),
    )),
    Group("Loop closure", (
        S("loopClosureEnableFlag", True, "", "Corrects drift when the path returns to an earlier place"),
        S("loopClosureFrequency", 1.0, "Hz", "How often to look for a loop, in time on this PC, not in the recording", 0, above=True),
        S("historyKeyframeSearchRadius", 15.0, "m", "Looks for earlier places within this distance. Must be more than the drift", 0, above=True),
        S("historyKeyframeSearchTimeDiff", 30.0, "s", "An earlier place must be at least this much older", 0),
        S("historyKeyframeSearchNum", 25, "", "Scans before and after the earlier place to match with", 0),
        S("historyKeyframeFitnessScore", 0.3, "", "Accepts a loop only below this misfit. Smaller is stricter", 0, above=True),
    )),
    Group("Motion limits", (
        S("z_tollerance", 1000.0, "m", "Keeps the height within this of the start. 1000 is no limit", 0, above=True),
        S("rotation_tollerance", 1000.0, "rad", "Keeps roll and pitch within this. 1000 is no limit", 0, above=True),
    ), "For a robot on a flat floor."),
    Group("IMU noise", (
        S("imuAccNoise", 9e-4, "m/s²", "Accelerometer noise", 0, above=True),
        S("imuGyrNoise", 1.6e-4, "rad/s", "Gyroscope noise", 0, above=True),
        S("imuAccBiasN", 5e-4, "", "How fast the accelerometer's bias drifts", 0, above=True),
        S("imuGyrBiasN", 7e-5, "", "How fast the gyroscope's bias drifts", 0, above=True),
        S("imuGravity", 9.80511, "m/s²", "Gravity where the recording was made", 9.7, 9.9),
        S("imuRPYWeight", 0.01, "", "How much roll and pitch follow the IMU: 0 not at all, 1 fully", 0, 1),
        S("useImuHeadingInitialization", False, "", "Starts the map with the IMU's heading instead of zero"),
    )),
    Group("Speed", (
        S("numberOfCores", 4, "", "Processor cores for matching", 1, 256),
        S("mappingProcessInterval", 0.15, "s", "Least time between two mapped scans. 0 maps every scan", 0),
        S("downsampleRate", 1, "", "Uses every n-th channel of the lidar. 1 uses all; 2 is faster with 64 or more", 1),
    )),
    Group("GPS and landmarks", (
        S("useGpsElevation", False, "", "Also uses the height from GPS"),
        S("gpsCovThreshold", 2.0, "m²", "Ignores GPS positions with a larger variance", 0, above=True),
        S("poseCovThreshold", 25.0, "m²", "Uses GPS only when the path is less certain than this", 0),
        S("gpsSampleDistance", 5.0, "m", "Least distance between two GPS positions", 0),
        S("landmarkVariance", 0.0001, "m²", "Variance given to a landmark. Smaller counts more", 0, above=True),
    ), "No effect in LIO-SAM Studio: it gives LIO-SAM only the lidar and the IMU."),
    Group("Display in RViz", (
        S("globalMapVisualizationSearchRadius", 1000.0, "m", "Shows the map within this distance", 0, above=True),
        S("globalMapVisualizationPoseDensity", 10.0, "m", "Spacing of the scans shown", 0, above=True),
        S("globalMapVisualizationLeafSize", 1.0, "m", "Spacing of the points shown", 0, above=True),
    ), "Does not change the saved map."),
)
SETTINGS = {s.name: s for g in GROUPS for s in g.settings}

# In the settings file but not in the form: Studio needs them as they are, or saving with them is not safe.
NOT_SHOWN = {
    "use_sim_time": "always on while a recording is played",
    "odomTopic": "a name used between LIO-SAM's own programs",
    "gpsTopic": "Studio gives LIO-SAM no GPS",
    "lidarFrame": "RViz looks for this name",
    "baselinkFrame": "RViz looks for this name",
    "odometryFrame": "RViz looks for this name",
    "mapFrame": "RViz looks for this name",
    "savePCD": "deletes the folder in savePCDDirectory when LIO-SAM stops; Studio saves maps itself",
    "savePCDDirectory": "see savePCD",
}

PRESETS = (  # name, settings file it comes from
    ("Survey grade", "params_survey_grade.yaml"),
    ("Medium accuracy, slow", "params_med_accuracy_slow.yaml"),
    ("Medium accuracy, fast", "params_med_accuracy_fast.yaml"),
)


def parse(setting, text):
    """The value of `text` (one string, or a list of them for a list). Raises ValueError saying what is wrong."""
    kind = type(setting.default)
    if kind is tuple:
        if len(text) != len(setting.default):
            raise ValueError(f"{setting.name} needs {len(setting.default)} numbers")
        value = tuple(_number(setting.name, t) for t in text)
        if len(value) == 9:
            _check_rotation(setting.name, value)
        return value
    text = text.strip()
    if kind is bool:
        if text.lower() not in ("true", "false", "yes", "no", "on", "off"):
            raise ValueError(f"{setting.name} must be true or false")
        return text.lower() in ("true", "yes", "on")
    if kind is str:
        if setting.choices:
            if text not in setting.choices:
                raise ValueError(f"{setting.name} must be {', '.join(setting.choices[:-1])} or {setting.choices[-1]}")
        elif not re.fullmatch(r"/?[A-Za-z_]\w*(/[A-Za-z_]\w*)*", text, re.ASCII):
            raise ValueError(f"{setting.name} must be a topic name, such as /points_raw")
        return text
    value = _number(setting.name, text)
    if kind is int:
        if value != int(value):
            raise ValueError(f"{setting.name} must be a whole number")
        value = int(value)
    if setting.low is not None and (value < setting.low or (setting.above and value == setting.low)):
        raise ValueError(f"{setting.name} must be {'more than' if setting.above else 'at least'} {setting.low:g}")
    if setting.high is not None and value > setting.high:
        raise ValueError(f"{setting.name} must be at most {setting.high:g}")
    return value


def check_together(values):
    """Raises ValueError for values that are fine alone but not together."""
    if values["lidarMinRange"] >= values["lidarMaxRange"]:
        raise ValueError("lidarMinRange must be less than lidarMaxRange")
    if values["downsampleRate"] > values["N_SCAN"]:
        raise ValueError("downsampleRate must not be more than N_SCAN")


def show(value):
    """The value as text for the form (a list of texts for a list)."""
    if isinstance(value, tuple):
        return [show(v) for v in value]
    if isinstance(value, bool):
        return "true" if value else "false"
    return f"{value:.10g}" if isinstance(value, float) else str(value)


def _number(name, text):
    try:
        value = float(text)
    except ValueError:
        raise ValueError(f"{name}: '{text}' is not a number") from None
    if not math.isfinite(value):
        raise ValueError(f"{name}: '{text}' is not a number")
    return value


def _check_rotation(name, m):
    rows = m[0:3], m[3:6], m[6:9]
    dot = lambda a, b: sum(x * y for x, y in zip(a, b))
    if any(abs(dot(rows[i], rows[j]) - (i == j)) > 0.01 for i in range(3) for j in range(i, 3)):
        raise ValueError(f"{name} is not a rotation: each row must have length 1 and be square to the others")
    (a, b, c), (d, e, f), (g, h, i) = rows
    if a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g) < 0:
        raise ValueError(f"{name} mirrors instead of rotating: change the signs of one row")
