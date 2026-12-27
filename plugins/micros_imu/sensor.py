"""Finds a MicroStrain sensor among the USB devices and asks it what it is, without changing anything on it. No window here.

It is asked in MicroStrain's own protocol, MIP: "get device information" is command 0x03 of the base commands.
"""
import errno
import os
import re
import select
import struct
import time
import tty
from dataclasses import dataclass
from pathlib import Path

TTYS = Path("/sys/class/tty")
ANSWER = 1.0    # seconds a sensor has to answer
PATIENCE = 5.0  # seconds to wait for a port that a driver is just leaving
QUESTION = bytes.fromhex("75650102 0203 e2c8")
MADE_BY = "microstrain"


class SensorError(Exception):
    """Why no sensor can be used, in words for the user."""


@dataclass(frozen=True)
class Port:
    path: str
    serial: str  # of the sensor, as its USB plug says it


@dataclass(frozen=True)
class Sensor:
    port: str
    model: str
    serial: str
    firmware: str
    aux: str = ""  # the second port of a GQ7, for corrections

    def describe(self):
        return f"{self.model}, serial number {self.serial}, firmware {self.firmware}."


def ports():
    """The serial ports of all MicroStrain sensors that are plugged in."""
    found = []
    for name in sorted(p.name for p in TTYS.iterdir()):
        device = (TTYS / name / "device").resolve().parent  # the port belongs to an interface of a USB device
        try:
            maker, serial = ((device / what).read_text(errors="replace").strip() for what in ("manufacturer", "serial"))
        except OSError:
            continue
        if MADE_BY in maker.lower():
            number = re.search(r"\d{4}\.\d+", serial)
            found.append(Port(f"/dev/{name}", number.group() if number else serial))
    return found


def _open(path):
    end = time.monotonic() + PATIENCE
    while True:
        try:
            return os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as e:
            if e.errno == errno.EBUSY:
                if time.monotonic() < end:
                    time.sleep(0.2)
                    continue
                raise SensorError(f"Another program already uses the sensor at {path}. Close it, then connect again.") from e
            if e.errno == errno.EACCES:
                raise SensorError(f"Studio is not allowed to use {path}. The driver's package has the rule that allows it: "
                                  "install it, unplug the sensor and plug it in again.") from e
            raise SensorError(f"The sensor at {path} cannot be opened: {e.strerror or e}") from e


def _whole(packet):
    first = second = 0
    for byte in packet[:-2]:
        first = (first + byte) % 256
        second = (second + first) % 256
    return packet[-2:] == bytes([first, second])


def _description(data):
    """(model, serial number, firmware) from what a sensor sent, which can have measurements before and after. None if not there."""
    for start in (m.start() for m in re.finditer(rb"\x75\x65\x01", data)):
        packet = data[start:start + data[start + 3] + 6] if len(data) > start + 3 else b""
        if len(packet) < 6 or len(packet) < packet[3] + 6 or not _whole(packet):
            continue
        fields = packet[4:-2]
        while len(fields) >= 2 and fields[0] >= 2:
            if fields[1] == 0x81 and fields[0] >= 84:
                version, model, _, serial = struct.unpack_from(">H16s16s16s", fields, 2)
                model, serial = (t.decode("ascii", "replace").strip(" \0") for t in (model, serial))
                return model, serial, f"{version // 1000}.{version // 100 % 10}.{version % 100:02}"
            fields = fields[fields[0]:]
    return None


def ask(path):
    """(model, serial number, firmware) of the sensor at this port, or None if it does not answer. Raises SensorError."""
    port = _open(path)
    try:
        tty.setraw(port)
        os.write(port, QUESTION)
        data, end = b"", time.monotonic() + ANSWER
        while time.monotonic() < end:
            if select.select([port], [], [], 0.05)[0]:
                data += os.read(port, 4096)
                found = _description(data)
                if found:
                    return found
    except OSError as e:
        raise SensorError(f"The sensor at {path} was unplugged, or its cable is loose: {e.strerror or e}") from e
    finally:
        os.close(port)
    return None


def find(kind):
    """The sensor of this kind, "GQ7" or "GX5". Raises SensorError."""
    said, trouble = {}, None
    for port in ports():
        try:
            said[port] = ask(port.path)
        except SensorError as e:  # perhaps it is not the one that is wanted
            said[port], trouble = None, trouble or e
    if not said:
        raise SensorError("No MicroStrain sensor found. Is its USB cable plugged in at both ends?")
    main = {port: s for port, s in said.items() if s and not s[0].endswith("-GNSS")}  # a GQ7's second port calls itself 3DM-GQ7-GNSS
    for port, (model, serial, firmware) in main.items():
        if kind in model:
            second = [p for p, s in said.items() if p != port and (s[1] == serial if s else p.serial == serial)]
            return Sensor(port.path, model, serial, firmware, second[0].path if second and kind == "GQ7" else "")
    if trouble:
        raise trouble
    if main:
        raise SensorError(f"Found a {' and a '.join(s[0] for s in main.values())}, not a {kind}. Choose the other device above.")
    raise SensorError(f"A MicroStrain sensor is plugged in at {', '.join(p.path for p in said)}, but it does not answer. "
                      "Unplug it, plug it in again, and give it a few seconds.")
