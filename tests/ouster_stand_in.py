"""Stands in for an older Ouster sensor: answers what the driver and plugins/ouster_drv ask of a real one.

The questions and answers are those in the code of Ouster's own client (ouster_client/src/sensor_http*.cpp and sensor_tcp_imp.cpp):
firmware 2.0 answers on a TCP port, 2.1 under /cmd/, and 2.2 and newer under /metadata/.
"""
import copy
import json
import socketserver
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote_plus, urlsplit

SECTIONS = ("sensor_info", "beam_intrinsics", "imu_intrinsics", "lidar_intrinsics", "lidar_data_format", "calibration_status")


def describe(channels=64, firmware="2.1.1", mode="1024x10", serial="991900000001"):
    """What a sensor says about itself, with evenly spread beams."""
    columns = int(mode.split("x")[0])
    return {
        "sensor_info": {"prod_line": f"OS-1-{channels}", "prod_sn": serial, "prod_pn": "840-101396-03", "build_rev": f"v{firmware}",
                        "image_rev": f"ousteros-image-prod-aries-v{firmware}+20210618064309", "build_date": "2021-06-18T06:44:07Z",
                        "base_pn": "", "base_sn": "", "proto_rev": "v1.1.1", "status": "RUNNING"},
        "beam_intrinsics": {"beam_altitude_angles": [16.6 - 33.2 * k / (channels - 1) for k in range(channels)],
                            "beam_azimuth_angles": [(3.0, 0.9, -1.2, -3.3)[k % 4] for k in range(channels)], "lidar_origin_to_beam_origin_mm": 12.163},
        "imu_intrinsics": {"imu_to_sensor_transform": [1, 0, 0, 6.253, 0, 1, 0, -11.775, 0, 0, 1, 7.645, 0, 0, 0, 1]},
        "lidar_intrinsics": {"lidar_to_sensor_transform": [-1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1, 36.18, 0, 0, 0, 1]},
        "lidar_data_format": {"column_window": [0, columns - 1], "columns_per_frame": columns, "columns_per_packet": 16,
                              "pixel_shift_by_row": [0] * channels, "pixels_per_column": channels},
        "calibration_status": {"reflectivity": {"timestamp": "", "valid": False}},
        "config_params": {"auto_start_flag": 1, "azimuth_window": [0, 360000], "lidar_mode": mode, "operating_mode": "NORMAL",
                          "phase_lock_enable": False, "phase_lock_offset": 0, "timestamp_mode": "TIME_FROM_INTERNAL_OSC",
                          "udp_dest": "", "udp_ip": "", "udp_port_imu": 7503, "udp_port_lidar": 7502},
    }


class StandIn:
    """with StandIn(describe(32)) as sensor: ... sensor.host is its address, sensor.active the settings it was given."""

    def __init__(self, description=None, address="127.0.0.1", port=0, tcp_port=0, started=None):
        self.said = copy.deepcopy(description or describe())
        self.active = self.said.pop("config_params")
        self.staged = dict(self.active)
        self.started = started  # called with the settings, each time the sensor starts anew
        self.asked = []
        major, minor = (int(v) for v in self.said["sensor_info"]["build_rev"].lstrip("v").split(".")[:2])
        self.firmware = major, minor
        self.servers = [_Web((address, port), _HttpAnswers)]
        if self.firmware < (2, 1):
            self.servers.append(_Lines((address, tcp_port), _TcpAnswers))
        self.host = "%s:%d" % self.servers[0].server_address[:2]
        self.tcp_port = self.servers[-1].server_address[1]

    def __enter__(self):
        for server in self.servers:
            server.sensor = self
            threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start()
        return self

    def __exit__(self, *_):
        for server in self.servers:
            server.shutdown()
            server.server_close()

    def command(self, name, args, client):
        """The answer, or None for a command this firmware does not have."""
        self.asked.append(name)
        if name == "get_config_param":
            return json.dumps(self.active if args == "active" else self.staged)
        if name == "set_config_param":
            self.staged.update(json.loads(args.split(None, 1)[1]))
        elif name == "set_udp_dest_auto":
            self.staged.update(udp_dest=client, udp_ip=client)
        elif name == "reinitialize":
            self.active = dict(self.staged)
            if self.started:
                self.started(dict(self.active))
        elif name.startswith("get_") and name[4:] in self.said:
            return json.dumps(self.said[name[4:]])
        else:
            return None
        return name


class _Web(ThreadingHTTPServer):
    daemon_threads = True


class _Lines(socketserver.ThreadingTCPServer):
    allow_reuse_address = daemon_threads = True


class _HttpAnswers(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def do_GET(self):
        url, sensor = urlsplit(self.path), self.server.sensor
        text = self.answer(sensor, url.path.strip("/").removeprefix("api/v1/"), unquote_plus(url.query).removeprefix("args="))
        self.send_response(404 if text is None else 200)
        self.end_headers()
        self.wfile.write((text or "").encode())

    def answer(self, sensor, path, args):
        if path == "system/firmware":
            sensor.asked.append("firmware")
            return json.dumps({"fw": sensor.said["sensor_info"]["image_rev"]})
        if sensor.firmware < (2, 1):
            return None
        kind, _, name = path.removeprefix("sensor/").partition("/")
        if kind == "metadata" and sensor.firmware >= (2, 2):
            sensor.asked.append(name or "metadata")
            return json.dumps(sensor.said[name] if name else {**sensor.said, "config_params": sensor.active})
        if kind != "cmd" or (name[4:] in SECTIONS and sensor.firmware >= (2, 2)):
            return None
        said = sensor.command(name, args, self.client_address[0])
        if name == "set_config_param" or (name == "set_udp_dest_auto" and sensor.firmware < (2, 3)):
            return '"set_config_param"'
        return "{}" if said == name else said


class _TcpAnswers(socketserver.StreamRequestHandler):
    def handle(self):
        for line in self.rfile:
            name, _, args = line.decode().strip().partition(" ")
            text = self.server.sensor.command(name, args, self.client_address[0])
            self.wfile.write((("error: Command not recognized." if text is None else text) + "\n").encode())
