"""Tests of plugins/micros_imu, with tests/micros_stand_in.py in place of a sensor. The window tests need a display.

usage: python3 tests/test_micros_imu.py
"""
import errno
import gc
import json
import os
import queue
import stat
import sys
import tempfile
import threading
import time
import tkinter as tk
import tkinter.font
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import yaml

try:
    import rclpy
    from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
except ImportError:
    rclpy = None

REPO = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(REPO), str(REPO / "app"), str(REPO / "tests")]
from micros_stand_in import StandIn  # noqa: E402
from plugins.micros_imu import arrivals, driver, sensor, window  # noqa: E402
from plugins.programs import Program  # noqa: E402


def display():
    try:
        tk.Tk().destroy()
        return True
    except tk.TclError:
        return False


def tearDownModule():
    gc.collect()  # the last test's window, before other tests start threads


class SensorTest(unittest.TestCase):
    def plug_in(self, *stand_ins):
        """The ports of these sensors are all that is found."""
        for stand_in in stand_ins:
            self.enterContext(stand_in)
        ports = [sensor.Port(s.port, s.serial) for s in stand_ins]
        mock.patch.object(sensor, "ports", return_value=ports).start()
        mock.patch.object(sensor, "ANSWER", 0.3).start()  # seconds
        mock.patch.object(sensor, "PATIENCE", 0.3).start()
        self.addCleanup(mock.patch.stopall)
        return stand_ins

    def test_a_sensor_says_what_it_is(self):
        gx5, = self.plug_in(StandIn("3DM-GX5-25", "6253.000001", 1176))
        found = sensor.find("GX5")
        self.assertEqual((found.port, found.aux, found.model, found.serial, found.firmware),
                         (gx5.port, "", "3DM-GX5-25", "6253.000001", "1.1.76"))
        self.assertEqual(found.describe(), "3DM-GX5-25, serial number 6253.000001, firmware 1.1.76.")
        self.assertEqual(set(gx5.asked), {(1, 3)})  # it is only asked, nothing is changed

    def test_also_while_it_is_sending(self):
        self.plug_in(StandIn("3DM-GX5-25", sending=True))
        self.assertEqual(sensor.find("GX5").model, "3DM-GX5-25")

    def test_each_of_two_sensors_is_found(self):
        aux, gx5, main = self.plug_in(StandIn("3DM-GQ7-GNSS", "6284.000002"), StandIn("3DM-GX5-25", "6253.000001"),
                                      StandIn("3DM-GQ7", "6284.000002"))
        self.assertEqual(sensor.find("GX5").port, gx5.port)
        gq7 = sensor.find("GQ7")
        self.assertEqual((gq7.port, gq7.aux), (main.port, aux.port))

    def test_the_second_port_of_a_gq7_can_be_silent(self):
        """It is once it handles corrections."""
        aux, main, gx5 = self.plug_in(StandIn("3DM-GQ7-GNSS", "6284.000002", silent=True), StandIn("3DM-GQ7", "6284.000002"),
                                      StandIn("3DM-GX5-25", "6253.000001", silent=True))
        self.assertEqual(sensor.find("GQ7").aux, aux.port)

    def test_the_second_port_of_another_gq7_is_not_used(self):
        self.plug_in(StandIn("3DM-GQ7-GNSS", "6284.000003"), StandIn("3DM-GQ7", "6284.000002"))
        self.assertEqual(sensor.find("GQ7").aux, "")

    def test_the_other_sensor_is_plugged_in(self):
        self.plug_in(StandIn("3DM-GX5-25"))
        with self.assertRaisesRegex(sensor.SensorError, "3DM-GX5-25.*not a GQ7"):
            sensor.find("GQ7")

    def test_nothing_is_plugged_in(self):
        self.plug_in()
        with self.assertRaisesRegex(sensor.SensorError, "USB"):
            sensor.find("GX5")

    def test_no_answer(self):
        self.plug_in(StandIn(silent=True))
        with self.assertRaisesRegex(sensor.SensorError, "does not answer"):
            sensor.find("GX5")

    def test_another_program_has_the_port(self):
        self.plug_in(StandIn())
        for error, said in ((errno.EBUSY, "Another program"), (errno.EACCES, "not allowed")):
            with mock.patch.object(sensor.os, "open", side_effect=OSError(error, "")), \
                    self.assertRaisesRegex(sensor.SensorError, said):
                sensor.find("GX5")

    def test_the_other_sensor_is_in_use(self):
        gx5, gq7 = self.plug_in(StandIn("3DM-GX5-25", "6253.000001"), StandIn("3DM-GQ7", "6284.000002"))
        really = os.open

        def one_is_busy(path, flags):
            if path == gx5.port:
                raise OSError(errno.EBUSY, "")
            return really(path, flags)
        with mock.patch.object(sensor.os, "open", side_effect=one_is_busy):
            self.assertEqual(sensor.find("GQ7").port, gq7.port)
            with self.assertRaisesRegex(sensor.SensorError, "Another program"):
                sensor.find("GX5")

    def test_waits_for_a_driver_that_is_just_stopping(self):
        self.plug_in(StandIn())
        mock.patch.object(sensor, "PATIENCE", 5).start()
        really, busy = os.open, [OSError(errno.EBUSY, "")] * 3
        with mock.patch.object(sensor.os, "open", side_effect=lambda *a: (_ for _ in ()).throw(busy.pop()) if busy else really(*a)):
            self.assertEqual(sensor.find("GX5").model, "3DM-GX5-25")

    def test_only_ports_of_microstrain_are_touched(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        system = Path(folder.name)
        for tty, maker, serial in (("ttyACM0", "Lord Microstrain", "0000_6284.000002"), ("ttyACM2", "Arduino", "123"),
                                   ("ttyACM1", "Lord Microstrain", "2-00_6284.000002"), ("ttyACM3", "MicroStrain, Inc.", "6300.000004")):
            interface = system / "devices" / tty / "1-1:1.0"
            (interface / "tty" / tty).mkdir(parents=True)
            (interface.parent / "manufacturer").write_text(maker + "\n")
            (interface.parent / "serial").write_text(serial + "\n")
            (system / "class" / tty).mkdir(parents=True)
            (system / "class" / tty / "device").symlink_to(interface)
        (system / "class" / "tty0").mkdir()  # a console, not a device
        with mock.patch.object(sensor, "TTYS", system / "class"):
            self.assertEqual(sensor.ports(), [sensor.Port("/dev/ttyACM0", "6284.000002"), sensor.Port("/dev/ttyACM1", "6284.000002"),
                                              sensor.Port("/dev/ttyACM3", "6300.000004")])


GX5 = sensor.Sensor("/dev/ttyACM0", "3DM-GX5-25", "6253.000001", "1.1.76")
GQ7 = sensor.Sensor("/dev/ttyACM1", "3DM-GQ7", "6284.000002", "1.0.08", "/dev/ttyACM2")
LOGIN = {"host": "caster.example.com", "port": 2101, "mountpoint": "NEAR", "username": "12345", "password": 'se"cret: #1'}


class Home(unittest.TestCase):
    """With its own settings folder, and make-believe ROS packages."""

    def setUp(self):
        # Python ends at once if the window of an earlier test is cleaned up in a thread. So that is done here, and no thread is left
        # behind when this test's own window becomes garbage.
        gc.collect()
        self.addCleanup(self.wait_for_threads, threading.enumerate())
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.home = Path(folder.name)
        mock.patch.dict(os.environ, {"XDG_CONFIG_HOME": str(self.home / "settings"), "AMENT_PREFIX_PATH": str(self.home / "ros"),
                                     "ROS_DISTRO": "jazzy"}).start()
        self.addCleanup(mock.patch.stopall)

    def wait_for_threads(self, before):
        for thread in threading.enumerate():
            if thread not in before:
                thread.join(10)
                self.assertFalse(thread.is_alive(), thread)

    def install(self, *packages):
        for package in packages:
            (self.home / "ros" / "share" / package).mkdir(parents=True)
            (self.home / "ros" / "share" / package / "package.xml").touch()


class DriverTest(Home):
    def values(self, path):
        return yaml.safe_load(Path(path).read_text())["/**"]["ros__parameters"]

    def test_settings_for_the_imu(self):
        self.assertEqual(self.values(driver.write_settings(GX5, 500, False)), {
            "port": "/dev/ttyACM0", "baudrate": 115200, "set_baud": False, "save_settings": False,
            "timestamp_source": 2, "use_enu_frame": True, "tf_mode": 0,  # UTC, like the computer's clock; and z up, as LIO-SAM needs it
            "filter_imu_data_rate": 500, "filter_use_compensated_accel": True,  # with gravity
            "imu_data_rate": 100,  # the driver takes the time from these: without them, messages of the filter share a time stamp
            "imu_data_raw_rate": 0, "imu_mag_data_rate": 0, "imu_pressure_data_rate": 0,
            "filter_odometry_earth_data_rate": 0, "filter_odometry_map_data_rate": 0,
            "rtk_dongle_enable": False, "ntrip_interface_enable": False, "nmea_message_config": False})

    def test_settings_for_the_gq7(self):
        plain = self.values(driver.write_settings(GQ7, 250, False))
        self.assertEqual((plain["rtk_dongle_enable"], plain["ntrip_interface_enable"], plain["nmea_message_config"]), (True, False, False))
        self.assertNotIn("aux_port", plain)
        self.assertEqual((plain["gnss1_antenna_offset_source"], plain["gnss2_antenna_offset_source"]), (0, 0))  # as the sensor has them
        corrected = self.values(driver.write_settings(GQ7, 250, True))
        self.assertEqual({k: v for k, v in corrected.items() if plain.get(k) != v}, {
            "aux_port": "/dev/ttyACM2", "aux_baudrate": 921600, "ntrip_interface_enable": True,
            "nmea_message_config": True, "gnss1_nmea_gga_data_rate": 1, "gnss1_nmea_talker_id": 1})

    def test_corrections_need_the_second_port(self):
        with self.assertRaisesRegex(sensor.SensorError, "second"):
            driver.write_settings(sensor.Sensor("/dev/ttyACM1", "3DM-GQ7", "6284.000002", "1.0.08"), 250, True)

    def test_settings_for_the_corrections(self):
        values = self.values(driver.write_corrections(LOGIN))
        self.assertEqual({k: values[k] for k in LOGIN}, LOGIN)
        self.assertEqual((values["authenticate"], values["rtcm_message_package"]), (True, "rtcm_msgs"))
        self.assertIs(self.values(driver.write_corrections({**LOGIN, "username": "", "password": ""}))["authenticate"], False)

    def test_only_the_user_can_read_the_login(self):
        old = self.home / "settings" / "lio-sam-studio"
        old.mkdir(parents=True)
        for name in ("micros_imu.json", "micros_corrections.yaml"):
            (old / name).touch(0o644)
        driver.remember("GQ7", 250, LOGIN)
        for path in (old / "micros_imu.json", Path(driver.write_corrections(LOGIN))):
            self.assertIn("se", path.read_text())
            self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o600, path)
        self.assertFalse([p for p in old.iterdir() if p.name.endswith(".new")])

    def test_the_choices_are_remembered(self):
        empty = {"host": "", "port": 2101, "mountpoint": "", "username": "", "password": ""}
        self.assertEqual(driver.remembered(), ("GQ7", 250, empty))
        driver.remember("GX5", 500, LOGIN)
        self.assertEqual(driver.remembered(), ("GX5", 500, LOGIN))
        for damaged in ("{", "[]", '{"kind": "printer", "rate": 7, "login": {"port": "x", "host": 3}}'):
            (self.home / "settings" / "lio-sam-studio" / "micros_imu.json").write_text(damaged)
            self.assertEqual(driver.remembered(), ("GQ7", 250, empty), damaged)

    def test_a_login_is_checked(self):
        self.assertIsNone(driver.checked_login("", "2101", "", "", ""))  # no corrections wanted
        self.assertEqual(driver.checked_login(" caster.example.com ", " 2101 ", " /NEAR", "12345", 'se"cret: #1'), LOGIN)
        for typed, said in ((("a.com", "x", "NEAR", "", ""), "port"), (("a.com", "70000", "NEAR", "", ""), "port"),
                            (("a.com", "2101", "", "", ""), "mountpoint"), (("a.com", "2101", "NEAR", "me", ""), "password"),
                            (("a.com", "2101", "NEAR", "", "secret"), "user name")):
            with self.subTest(typed=typed), self.assertRaisesRegex(ValueError, said):
                driver.checked_login(*typed)
        pasted = driver.checked_login("http://a.com:2102/NEAR", "2101", "NEAR", "", "")
        self.assertEqual((pasted["host"], pasted["port"]), ("a.com", 2102))

    def test_says_how_to_get_the_packages(self):
        with self.assertRaisesRegex(driver.PackageMissing, "sudo apt install ros-jazzy-microstrain-inertial-driver"):
            driver.driver_command("x.yaml")
        with self.assertRaisesRegex(driver.PackageMissing, "sudo apt install ros-jazzy-ntrip-client"):
            driver.corrections_command("x.yaml")

    def test_commands(self):
        self.install("microstrain_inertial_driver", "ntrip_client")
        self.assertEqual(driver.driver_command("/a b/x.yaml"),
                         ["ros2", "launch", "microstrain_inertial_driver", "microstrain_launch.py", "params_file:=/a b/x.yaml"])
        self.assertEqual(driver.corrections_command("/a b/x.yaml"),
                         ["ros2", "run", "ntrip_client", "ntrip_ros.py", "--ros-args", "--params-file", "/a b/x.yaml"])


def measured(accel=(0.0, 0.0, 9.8), orientation=(0.0, 0.0, 0.0, 1.0), gyro=(0.0, 0.0, 0.0)):
    return SimpleNamespace(linear_acceleration=SimpleNamespace(**dict(zip("xyz", accel))),
                           angular_velocity=SimpleNamespace(**dict(zip("xyz", gyro))),
                           orientation=SimpleNamespace(**dict(zip("xyzw", orientation))))


# A real GQ7, tilted and lying still: gravity as it felt it, and its orientation from the filter
TILTED, ORIENTATION = (1.155, -2.377, 9.436), (-0.045, -0.128, 0.700, 0.701)
# and from the driver's /imu/data, which has it the wrong way round
WRONG = (0.016, 0.135, 0.525, 0.840)


class ArrivalsTest(unittest.TestCase):
    def setUp(self):
        self.heard = {}
        node = SimpleNamespace(create_subscription=lambda kind, topic, heard, *_, **__: self.heard.update({topic: heard}))
        self.arrivals = arrivals.Arrivals(node, lambda name: name, lambda raw, _: raw)

    def second(self, *names):
        said = self.arrivals.second()
        return tuple(said[name] for name in names)

    def fix(self, status, accuracy=2.0):
        self.heard[driver.POSITION](SimpleNamespace(status=SimpleNamespace(status=status), position_covariance=[accuracy ** 2] + [0] * 8))

    def test_what_came_in(self):
        self.assertEqual(self.arrivals.second(), {"imu": 0, "ready": False, "tilt": None, "corrections": 0, "position": None,
                                                  "accuracy": None})
        for _ in range(250):
            self.heard[driver.IMU](measured())
        self.heard["/rtcm"](None)
        self.fix(2, 0.014)
        self.assertEqual(self.arrivals.second(), {"imu": 250, "ready": True, "tilt": 0.0, "corrections": 1, "position": "RTK",
                                                  "accuracy": 0.014})
        self.heard["/ekf/status"](SimpleNamespace(gnss_state="RTK Float"))  # says it more precisely
        self.assertEqual(self.second("imu", "corrections", "position", "accuracy"), (0, 0, "RTK Float", 0.014))

    def test_not_ready_while_the_filter_starts(self):
        """It sends zeros for about two seconds."""
        self.heard[driver.IMU](measured(accel=(0.0, 0.0, 0.0)))
        self.assertEqual(self.second("imu", "ready", "tilt"), (1, False, None))

    def test_the_orientation_is_compared_with_gravity(self):
        for orientation, low, high in ((ORIENTATION, 0, 0.5), (WRONG, 30, 32)):
            self.heard[driver.IMU](measured(TILTED, orientation))
            tilt, = self.second("tilt")
            self.assertTrue(low <= tilt <= high, tilt)

    def test_not_while_it_is_moved(self):
        """Then it feels more than gravity."""
        for moved in ({"accel": (5.0, 0.0, 9.8)}, {"gyro": (0.0, 0.5, 0.0)}):
            self.heard[driver.IMU](measured(**moved))
            self.assertEqual(self.second("ready", "tilt"), (True, None))

    def test_the_position_is_forgotten_when_none_comes_any_more(self):
        self.fix(0)
        for _ in range(arrivals.OLD):
            self.assertEqual(self.second("position"), ("3D Fix",))
        self.assertEqual(self.second("position"), (None,))

    def test_no_position_has_no_accuracy(self):
        for status in (-1, -2):  # -2: not known yet, the first message of a real GQ7
            self.fix(status, 4000000.0)
            self.assertEqual(self.second("position", "accuracy"), ("No Fix", None))

    def test_works_without_the_message_types_of_the_gq7(self):
        def types(name):
            if not name.startswith("sensor_msgs"):
                raise ModuleNotFoundError(name)
        self.heard.clear()
        node = SimpleNamespace(create_subscription=lambda _, topic, heard, *__, **___: self.heard.update({topic: heard}))
        arrivals.Arrivals(node, types, None)
        self.assertEqual(set(self.heard), {driver.IMU, driver.POSITION})

    @unittest.skipUnless(rclpy, "no ROS 2 environment")
    def test_counts_real_messages(self):
        lines = queue.Queue()
        with mock.patch.dict(os.environ, {"ROS_DOMAIN_ID": "88"}):
            program = Program(driver.ARRIVALS, lines.put, lambda: None)
            self.addCleanup(program.stop)
            context = rclpy.Context()
            rclpy.init(context=context)
        self.addCleanup(rclpy.shutdown, context=context)
        node = rclpy.create_node("sensor", context=context)
        # It can see the program before the program can receive. So it keeps all messages, and sends again what was missed.
        imu, position = node.create_publisher(Imu, driver.IMU, 1000), node.create_publisher(NavSatFix, driver.POSITION, 10)
        end = time.time() + 15
        while time.time() < end and not (imu.get_subscription_count() and position.get_subscription_count()):
            time.sleep(0.05)
        level = Imu()
        level.linear_acceleration.z, level.orientation.w = 9.8, 1.0
        for k in range(500):
            imu.publish(level)
            if k % 250 == 0:
                position.publish(NavSatFix(status=NavSatStatus(status=0), position_covariance=[0.25] + [0.0] * 8))
            time.sleep(0.002)
        time.sleep(2.5)
        seen = [json.loads(lines.get()) for _ in range(lines.qsize())]
        self.assertEqual(sum(s["imu"] for s in seen), 500, seen)
        self.assertIn(("3D Fix", 0.5, True, 0.0), [(s["position"], s["accuracy"], s["ready"], s["tilt"]) for s in seen])


def arrived(imu=250, corrections=0, position=None, accuracy=None, ready=True, tilt=0.1):
    return {"imu": imu, "ready": ready and imu > 0, "tilt": tilt, "corrections": corrections, "position": position, "accuracy": accuracy}


class Windows(Home):
    """With a display, a make-believe `ros2`, and sensors on make-believe ports."""

    def setUp(self):
        super().setUp()
        mock.patch.object(driver, "ARRIVALS", ["sleep", "100"]).start()  # no ROS 2 needed: the tests say what arrives
        self.ros2('echo "started $*"; sleep 100 & wait')
        self.root = tk.Tk()
        self.addCleanup(lambda: self.alive() and self.root.destroy())

    def alive(self):
        try:
            return bool(self.root.winfo_exists())
        except tk.TclError:
            return False

    def ros2(self, script):
        """What `ros2` does; $2 is the package."""
        folder = self.home / "bin"
        folder.mkdir(exist_ok=True)
        (folder / "ros2").write_text(f"#!/bin/bash\n{script}\n")
        (folder / "ros2").chmod(0o755)
        if str(folder) not in os.environ["PATH"]:
            mock.patch.dict(os.environ, {"PATH": f"{folder}:{os.environ['PATH']}"}).start()

    def wait(self, what, seconds=8):
        end = time.time() + seconds
        while time.time() < end:
            self.root.update()
            if what():
                return
            time.sleep(0.02)
        self.fail(f"waited {seconds} s; the window says: {self.said()}")

    def said(self):
        return f'{self.window.about["text"]} | {self.window.data["text"]} | {self.window.console.get("1.0", tk.END)}'

    def state(self, widget):
        return str(widget["state"])

    def connect(self, found=GX5, wait="started launch"):
        """found: the sensor that is plugged in, or the reason why none can be used."""
        self.window.kind_var.set(next(label for kind, label in window.KINDS.items() if kind in getattr(found, "model", "GX5")))
        with mock.patch.object(window, "find", side_effect=[found]) as find:
            self.window.btn_connect.invoke()
            self.wait(lambda: find.called)
        if wait:
            self.wait(lambda: wait in self.said())

    def type_login(self, **login):
        for name, value in {**LOGIN, **login}.items():
            self.window.fields[name].set(value)


@unittest.skipUnless(display(), "no display")
class WindowTest(Windows):
    def setUp(self):
        super().setUp()
        self.recorded = []
        self.window = self.open()
        self.install("microstrain_inertial_driver", "ntrip_client")

    def open(self):
        opened = window.MicrosWindow(tk.Toplevel(self.root), lambda *topics: self.recorded.append(topics))
        self.addCleanup(opened.disconnect)
        return opened

    def test_connects_and_starts_the_driver(self):
        self.window.rate_var.set("500")
        self.connect()
        self.assertEqual(self.window.about["text"], GX5.describe())
        self.assertIn("started launch microstrain_inertial_driver", self.said())
        self.assertNotIn("ntrip", self.said())
        self.assertIn("filter_imu_data_rate: 500", (self.home / "settings/lio-sam-studio/micros_driver.yaml").read_text())
        self.assertEqual([self.state(w) for w in (self.window.btn_connect, self.window.btn_disconnect, self.window.btn_record)],
                         ["disabled", "normal", "disabled"])
        self.window.btn_disconnect.invoke()
        self.assertFalse(self.window.busy())
        self.assertEqual([self.state(w) for w in (self.window.btn_connect, self.window.btn_disconnect)], ["normal", "disabled"])

    def test_a_real_search(self):
        """All the way from the click to the stand-in's port."""
        stand_in = self.enterContext(StandIn("3DM-GX5-25", "6253.000001"))
        self.window.kind_var.set(window.KINDS["GX5"])
        with mock.patch.object(sensor, "ports", return_value=[sensor.Port(stand_in.port, stand_in.serial)]):
            self.window.btn_connect.invoke()
            self.wait(lambda: "started launch" in self.said())
        self.assertIn("6253.000001", self.window.about["text"])

    def test_everything_fits_in_the_window(self):
        for size in (10, 16):  # letters are wider on other computers
            tkinter.font.nametofont("TkDefaultFont", self.root).configure(size=size)
            opened = self.open().root
            self.root.update()
            self.assertLessEqual(opened.winfo_reqwidth(), opened.winfo_width(), size)

    def test_no_sensor(self):
        self.connect(sensor.SensorError("No MicroStrain sensor found."), "No MicroStrain")
        self.assertFalse(self.window.busy())
        self.assertEqual(self.state(self.window.btn_connect), "normal")

    def test_says_how_to_get_the_driver(self):
        with mock.patch.dict(os.environ, {"AMENT_PREFIX_PATH": ""}):
            self.connect(wait="sudo apt install ros-jazzy-microstrain-inertial-driver")
        self.assertFalse(self.window.busy())

    def test_a_driver_that_gives_up(self):
        self.ros2('echo "Failed to configure node"; exit 1')
        self.connect(wait="by itself")
        self.assertIn("Failed to configure node", self.said())
        self.assertFalse(self.window.busy())

    def test_the_login_is_only_for_the_gq7(self):
        states = []
        for kind in ("GQ7", "GX5"):
            self.window.kind_var.set(window.KINDS[kind])
            self.root.update()
            states.append({self.state(entry) for entry in self.window.entries})
        self.assertEqual(states, [{"normal"}, {"disabled"}])
        self.assertEqual(str(self.window.entries[-1]["show"]), "•")  # the password

    def test_tells_what_arrives(self):
        self.connect()
        self.window.arrived(arrived(250))
        self.assertEqual(self.window.data["text"], "Receiving 250 IMU messages a second.")
        self.assertEqual(self.state(self.window.btn_record), "normal")
        self.window.btn_record.invoke()
        self.assertEqual(self.recorded, [("/ekf/imu/data", ())])

    def test_nothing_is_recorded_while_the_filter_starts(self):
        self.connect()
        self.window.arrived(arrived(250, ready=False, tilt=None))
        self.assertEqual(self.window.data["text"], "The sensor is getting ready. Keep it still…")
        self.assertEqual(self.state(self.window.btn_record), "disabled")

    def test_warns_when_the_orientation_does_not_match_gravity(self):
        self.connect()
        for tilt in (31.0, None, 31.0, 0.1, *[31.0] * (window.WRONG - 1)):  # None: it is moved, so nobody knows
            self.window.arrived(arrived(tilt=tilt))
            self.assertNotIn("gravity", self.window.data["text"])
        self.window.arrived(arrived(tilt=31.2))
        self.assertIn("31° off from gravity", self.window.data["text"])
        self.assertIn("imuHasOrientation", self.window.data["text"])
        self.window.arrived(arrived(tilt=None))
        self.assertIn("gravity", self.window.data["text"])
        self.window.arrived(arrived(tilt=0.2))
        self.assertNotIn("gravity", self.window.data["text"])

    def test_a_gq7_also_has_a_position(self):
        self.connect(GQ7)
        self.assertNotIn("ntrip", self.said())  # no server was typed
        for position, accuracy, said in (("No Fix", None, "No position yet. The antenna must see the sky."),
                                         (None, None, "No position yet. The antenna must see the sky."),
                                         ("3D Fix", 1.84, "Position: 3D Fix, within 1.8 m."),
                                         ("RTK Fixed", 0.014, "Position: RTK Fixed, within 0.014 m.")):
            self.window.arrived(arrived(250, 0, position, accuracy))
            self.assertEqual(self.window.data["text"].splitlines(), ["Receiving 250 IMU messages a second.", said, "Corrections: off."])
        self.window.btn_record.invoke()
        self.assertEqual(self.recorded, [("/ekf/imu/data", ("/gnss_1/llh_position",))])

    def test_corrections(self):
        self.type_login()
        self.connect(GQ7, "started run ntrip_client")
        self.window.arrived(arrived(250, 0))
        self.assertIn("Corrections: none yet.", self.window.data["text"])
        self.window.arrived(arrived(250, 5))
        self.assertIn("Corrections: arriving.", self.window.data["text"])
        for _ in range(window.PAUSE):  # some servers send only every few seconds
            self.window.arrived(arrived(250, 0))
        self.assertIn("Corrections: arriving.", self.window.data["text"])
        self.window.arrived(arrived(250, 0))
        self.assertIn(f"Corrections: none for {window.PAUSE + 1} seconds.", self.window.data["text"])
        self.assertNotIn(LOGIN["password"], self.said())

    def test_the_imu_goes_on_when_the_corrections_end(self):
        """The server is not asked again by itself: with a wrong password, some would lock the user out."""
        self.ros2('echo "started $*"; [ $2 = ntrip_client ] && { echo "Unable to connect"; exit 1; }; sleep 100 & wait')
        self.type_login()
        self.connect(GQ7, "Unable to connect")
        self.wait(lambda: self.state(self.window.btn_again) == "normal")
        self.window.arrived(arrived(250))
        self.assertIn("Corrections: stopped. The log below says why.", self.window.data["text"])
        self.assertTrue(self.window.busy())
        self.assertEqual(self.said().count("Unable to connect"), 1)
        self.ros2('echo "started $*"; sleep 100 & wait')
        self.window.btn_again.invoke()
        self.assertEqual(self.state(self.window.btn_again), "disabled")
        self.wait(lambda: self.said().count("started run ntrip_client") == 2)
        self.assertEqual(self.said().count("started launch"), 1)

    def test_without_the_program_for_corrections_the_imu_still_works(self):
        (self.home / "ros/share/ntrip_client/package.xml").unlink()
        self.type_login()
        self.connect(GQ7, "sudo apt install ros-jazzy-ntrip-client")
        self.wait(lambda: "started launch" in self.said())
        self.assertTrue(self.window.busy())

    def test_a_login_that_cannot_work(self):
        self.type_login(mountpoint="")
        self.window.kind_var.set(window.KINDS["GQ7"])
        with mock.patch.object(window, "find") as find:
            self.window.btn_connect.invoke()
            find.assert_not_called()
        self.assertIn("mountpoint", self.window.about["text"])
        self.connect(GX5)  # which does not need it

    def test_no_data(self):
        self.connect()
        for _ in range(window.QUIET - 1):
            self.window.arrived(arrived(0))
        self.assertIn("Starting", self.window.data["text"])
        self.window.arrived(arrived(0))
        self.assertIn("no data arrives", self.window.data["text"])
        self.window.arrived(arrived(250))
        self.assertIn("Receiving 250", self.window.data["text"])
        self.window.arrived(arrived(0))  # the cable came loose
        self.assertIn("No data for 1 second", self.window.data["text"])
        self.assertEqual(self.state(self.window.btn_record), "disabled")

    def test_the_choices_are_filled_in_next_time(self):
        self.type_login()
        self.window.rate_var.set("100")
        self.connect(GQ7)
        again = self.open()
        self.assertEqual({name: str(value) for name, value in LOGIN.items()}, {name: field.get() for name, field in again.fields.items()})
        self.assertEqual((again.kind_var.get(), again.rate_var.get()), (window.KINDS["GQ7"], "100"))

    def test_disconnecting_while_it_is_still_looking(self):
        answer = threading.Event()
        self.addCleanup(answer.set)
        with mock.patch.object(window, "find", side_effect=lambda _: answer.wait(5) and GX5):
            self.window.btn_connect.invoke()
            self.window.btn_disconnect.invoke()
            answer.set()
            time.sleep(0.3)
        self.root.update()
        self.assertFalse(self.window.busy())
        self.assertNotIn("started", self.said())


@unittest.skipUnless(display(), "no display")
class StudioTest(Windows):
    def setUp(self):
        super().setUp()
        with mock.patch.dict(os.environ, {"HOME": str(self.home)}):
            import lio_sam_studio
        self.box = mock.patch.object(lio_sam_studio, "messagebox").start()
        mock.patch.object(lio_sam_studio.RecorderGUI, "refresh_topics").start()
        self.hub = lio_sam_studio.StudioHub(self.root)
        self.install("microstrain_inertial_driver")
        title = next(label for card in self.root.winfo_children() for label in card.winfo_children()
                     if label.winfo_class() == "Label" and label["text"] == "MicroStrain IMU")
        self.root.update()
        title.event_generate("<Button-1>")
        self.window = self.hub.windows["micros"][1]
        self.addCleanup(lambda: self.window.busy() and self.window.disconnect())

    def recorder(self):
        recorder = self.hub.windows["record"][1]
        return recorder.lidar_var.get(), recorder.imu_var.get(), recorder.more_var.get()

    def ouster(self, connected=True, computer_clock=True):
        self.hub.open_ouster()
        app = self.hub.windows["ouster"][1]
        app.clock_var.set(computer_clock)
        if connected:
            app.driver = mock.Mock()
        return app

    def test_all_cards_fit_in_the_window(self):
        self.root.update()
        self.assertLessEqual(self.root.winfo_reqheight(), self.root.winfo_height())

    def test_record_alone(self):
        self.connect(GX5)
        self.window.arrived(arrived())
        self.window.btn_record.invoke()
        self.assertEqual(self.recorder(), ("/points_raw", "/ekf/imu/data", ""))  # which lidar, only the user knows
        self.box.showwarning.assert_not_called()

    def test_record_with_the_ouster_from_either_window(self):
        ouster = self.ouster()
        self.connect(GQ7)
        self.window.arrived(arrived())
        for button in (self.window.btn_record, ouster.btn_record):
            button.configure(state=tk.NORMAL)
            button.invoke()
            self.assertEqual(self.recorder(), ("/ouster/points", "/ekf/imu/data", "/gnss_1/llh_position"))
            recorder = self.hub.windows["record"][1]
            for field in (recorder.lidar_var, recorder.imu_var, recorder.more_var):
                field.set("")
        self.box.showwarning.assert_not_called()

    def test_warns_when_the_scans_have_another_clock(self):
        self.ouster(computer_clock=False)
        self.connect(GX5)
        self.window.arrived(arrived())
        self.window.btn_record.invoke()
        self.assertIn("I use a separate IMU", self.box.showwarning.call_args.args[1])

    def test_an_ouster_that_is_not_connected_does_not_matter(self):
        self.ouster(connected=False, computer_clock=False)
        self.connect(GX5)
        self.window.arrived(arrived())
        self.window.btn_record.invoke()
        self.assertEqual(self.recorder()[0], "/points_raw")
        self.box.showwarning.assert_not_called()

    def test_the_position_is_recorded_too(self):
        self.connect(GQ7)
        self.window.arrived(arrived())
        self.window.btn_record.invoke()
        recorder = self.hub.windows["record"][1]
        recorder.bag_name_var.set(str(self.home / "a bag"))
        self.ros2(f'printf "%s|" "$@" > "{self.home}/new"; mv "{self.home}/new" "{self.home}/asked"')
        recorder.root = mock.Mock()  # its thread reports there, and that needs a running main loop
        recorder.start_recording()
        self.wait((self.home / "asked").exists)
        self.assertEqual((self.home / "asked").read_text(),
                         f"bag|record|/points_raw|/ekf/imu/data|/gnss_1/llh_position|-o|{self.home}/a bag|")

    def test_closing_asks_while_the_sensor_is_connected_and_stops_the_driver(self):
        self.connect(GX5)
        program = self.window.driver
        self.box.askyesno.return_value = False
        self.hub.close_tool("micros")
        self.hub.quit()
        self.assertTrue(self.alive() and "micros" in self.hub.windows and program.running)
        self.box.askyesno.return_value = True
        self.hub.close_tool("micros")
        self.assertNotIn("micros", self.hub.windows)
        end = time.time() + 5
        while program.running and time.time() < end:
            time.sleep(0.05)
        self.assertFalse(program.running)


if __name__ == "__main__":
    unittest.main()
