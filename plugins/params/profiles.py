"""The lidars in the Model drop-down: those of sensors.py, and the profiles that were added in Studio.

A profile is a name for one lidar: its size, nearest point, and where the IMU inside it sits. They are in lidars.json, in Studio's
folder for settings.
"""
import json
import os
from pathlib import Path

from .sensors import LIDARS, same
from .settings import SETTINGS, check_together, parse, show

OTHER = "Other"
LIDAR = "N_SCAN", "Horizon_SCAN", "lidarMinRange"
IMU = "imuHasOrientation", "imuAccelerationInG", "extrinsicTrans", "extrinsicRot", "extrinsicRPY"


def _path():
    return Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "lio-sam-studio" / "lidars.json"


def _checked(values):
    """The values as LIO-SAM needs them. Raises ValueError, KeyError or TypeError if they cannot work."""
    values = {name: tuple(values[name]) if isinstance(SETTINGS[name].default, tuple) else values[name] for name in ("sensor", *LIDAR, *IMU)}
    values = {name: parse(SETTINGS[name], show(value)) for name, value in values.items()}
    check_together({**{name: setting.default for name, setting in SETTINGS.items()}, **values})
    return values


def _read():
    """What is in the file. Raises ValueError if it is damaged."""
    try:
        found = json.loads(_path().read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {}
    except (OSError, ValueError) as e:
        raise ValueError(f"The lidar profiles in {_path()} cannot be read: {e}") from e
    if not isinstance(found, dict):
        raise ValueError(f"The lidar profiles in {_path()} cannot be read.")
    return found


def _write(found):
    path = _path()
    path.parent.mkdir(parents=True, exist_ok=True)
    new = path.with_suffix(".new")
    new.write_text(json.dumps(found, indent=1, ensure_ascii=False), encoding="utf-8")
    os.replace(new, path)


def load():
    """{name: settings} of the profiles that can be used."""
    try:
        found = _read()
    except ValueError:
        return {}
    good = {}
    for name, values in found.items():
        try:
            good[name] = _checked(values)
        except (ValueError, KeyError, TypeError):
            pass
    return good


def add(name, values):
    """Adds a profile, or replaces the one with this name. Raises ValueError, in words for the user."""
    name = name.strip()
    if not name:
        raise ValueError("A lidar profile needs a name.")
    if name == OTHER or any(name in models for models in LIDARS.values()):
        raise ValueError(f"{name} is already in the list of lidars. Choose another name.")
    _write({**_read(), name: _checked(values)})


def remove(name):
    found = _read()
    if found.pop(name, None) is not None:
        _write(found)


def models(sensor):
    """{name: settings} of the lidars of this make, the added ones first."""
    added = {name: {k: v for k, v in values.items() if k != "sensor"} for name, values in load().items() if values["sensor"] == sensor}
    return {**added, **LIDARS.get(sensor, {})}


def lidar_name(values, shown=""):
    """The model these settings are for; `shown` if it is one of several. The nearest point is a matter of taste, and another IMU
    does not make it another lidar, so neither counts."""
    fitting = [name for name, model in models(values["sensor"]).items() if same(values, {k: model[k] for k in LIDAR[:2]})]
    return shown if shown in fitting else fitting[0] if fitting else OTHER
