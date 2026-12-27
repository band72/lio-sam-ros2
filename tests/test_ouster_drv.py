"""Tests of plugins/ouster_drv, with tests/ouster_stand_in.py in place of a sensor. The window tests need a display.

usage: python3 tests/test_ouster_drv.py
"""
import gc
import os
import queue
import socket
import subprocess
import sys
import tempfile
import threading
import time
import tkinter as tk
import tkinter.font
import unittest
from pathlib import Path
from unittest import mock

import yaml

try:
    import rclpy
    from sensor_msgs.msg import Imu, PointCloud2
except ImportError:
    rclpy = None

REPO = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(REPO), str(REPO / "app"), str(REPO / "tests")]
from ouster_stand_in import StandIn, describe  # noqa: E402
from plugins.ouster_drv import driver, sensor, window  # noqa: E402
from plugins.params import profiles, sensors  # noqa: E402
from plugins.programs import Program  # noqa: E402


def display():
    try:
        tk.Tk().destroy()
        return True
    except tk.TclError:
        return False


def gone(pid, seconds=5):
    """Waits until the process has ended."""
    end = time.time() + seconds
    while time.time() < end:
        try:
            if Path(f"/proc/{pid}/stat").read_text().rsplit(")")[-1].split()[0] == "Z":  # ended, not yet collected
                return True
        except (FileNotFoundError, ProcessLookupError):
            return True
        time.sleep(0.05)
    return False


def tearDownModule():
    gc.collect()  # the last test's window, before other tests start threads


class Home(unittest.TestCase):
    """With its own settings folder, and a make-believe driver in place of the built one."""

    def setUp(self):
        # Python ends at once if the window of an earlier test is cleaned up in a thread. So that is done here, and no thread is left
        # behind when this test's own window becomes garbage.
        gc.collect()
        self.addCleanup(self.wait_for_threads, threading.enumerate())
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.home = Path(folder.name)
        mock.patch.dict(os.environ, {"XDG_CONFIG_HOME": str(self.home / "settings")}).start()
        mock.patch.object(driver, "WORKSPACE", self.home / "ouster ws").start()
        self.addCleanup(mock.patch.stopall)

    def wait_for_threads(self, before):
        for thread in threading.enumerate():
            if thread not in before:
                thread.join(10)
                self.assertFalse(thread.is_alive(), thread)

    def build(self, script='echo "started $*"; sleep 100 & echo "child $!"; wait'):
        """`script` runs as `ros2` once the driver's setup file was read."""
        install, programs = driver.WORKSPACE / "install", self.home / "bin"
        (install / "ouster_ros").mkdir(parents=True)
        programs.mkdir()
        (programs / "ros2").write_text(f"#!/bin/bash\n{script}\n")
        (programs / "ros2").chmod(0o755)
        (install / "setup.bash").write_text(f'PATH="{programs}:$PATH"\n')


class SensorTest(unittest.TestCase):
    def ask(self, description):
        with StandIn(description) as stand_in, mock.patch.object(sensor, "TCP_PORT", stand_in.tcp_port):
            return sensor.ask(stand_in.host)

    def test_a_serial_number_stands_for_the_names_a_sensor_can_have(self):
        self.assertEqual(sensor.names(" 991900000001 "), ["os-991900000001.local", "os1-991900000001.local"])
        self.assertEqual(sensor.names("http://169.254.3.4/"), ["169.254.3.4"])
        with self.assertRaisesRegex(sensor.SensorError, "serial number"):
            sensor.names("  ")

    def test_every_size_with_every_older_firmware(self):
        for firmware in ("2.0.0", "2.1.1", "2.2.1", "2.3.0"):
            for channels in (16, 32, 64, 128):
                with self.subTest(firmware=firmware, channels=channels):
                    found = self.ask(describe(channels, firmware, "2048x10"))
                    self.assertEqual((found.model, found.channels, found.columns, found.mode, found.firmware, found.serial),
                                     (f"OS-1-{channels}", channels, 2048, "2048x10", firmware, "991900000001"))

    def test_the_channels_are_counted_not_read_from_the_name(self):
        said = describe(32)
        said["sensor_info"]["prod_line"] = "OS-1-GEN1"
        self.assertEqual(self.ask(said).channels, 32)

    def test_firmware_the_driver_refuses(self):
        with self.assertRaisesRegex(sensor.SensorError, r"1\.13\.0.*2\.0 or newer"):
            self.ask(describe(16, "1.13.0"))

    def test_a_sensor_that_does_not_run_says_so(self):
        said = describe()
        self.assertNotIn("WARMUP", self.ask(said).describe())
        said["sensor_info"]["status"] = "WARMUP"
        self.assertIn("WARMUP", self.ask(said).describe())

    def test_the_second_name_is_tried(self):
        with StandIn() as stand_in, mock.patch.object(sensor, "names", return_value=["no-such-sensor.invalid", stand_in.host]):
            self.assertEqual(sensor.ask("991900000001").host, stand_in.host)

    def test_nothing_there(self):
        with mock.patch.object(socket, "getaddrinfo", side_effect=socket.gaierror), \
                self.assertRaisesRegex(sensor.SensorError, "os-991900000001.local or os1-991900000001.local.*plugged in"):
            sensor.ask("991900000001")
        with socket.socket() as closed:  # taken, but nobody listens
            closed.bind(("127.0.0.1", 0))
            with self.assertRaisesRegex(sensor.SensorError, "does not answer"):
                sensor.ask("127.0.0.1:%d" % closed.getsockname()[1])

    def test_something_else_answers(self):
        said = describe()
        said["sensor_info"]["image_rev"] = "a printer"
        with self.assertRaisesRegex(sensor.SensorError, "not an Ouster"):
            self.ask(said)

    def test_lidar_profile_has_the_size_and_the_imu_of_this_sensor(self):
        profile = self.ask(describe(32, mode="512x20")).profile()
        self.assertEqual((profile["sensor"], profile["N_SCAN"], profile["Horizon_SCAN"]), ("ouster", 32, 512))
        inside = sensors.IMUS["ouster"]["Inside the Ouster (points in os_lidar)"]
        self.assertEqual({k: profile[k] for k in inside}, inside)

    def test_lidar_profile_follows_an_imu_that_sits_elsewhere(self):
        said = describe()
        said["imu_intrinsics"]["imu_to_sensor_transform"] = [0, -1, 0, 10, 1, 0, 0, 20, 0, 0, 1, 40, 0, 0, 0, 1]
        profile = self.ask(said).profile()
        self.assertEqual(profile["extrinsicTrans"], (-0.01, -0.02, 0.004))
        self.assertEqual(profile["extrinsicRot"], (0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0))


class DriverTest(Home):
    def settings(self, *args):
        return yaml.safe_load(Path(driver.write_settings(*args)).read_text())["/**"]["ros__parameters"]

    def test_settings_for_the_driver(self):
        values = self.settings("os1-991900000001.local")
        self.assertEqual((values["sensor_hostname"], values["lidar_port"], values["imu_port"]), ("os1-991900000001.local", 7502, 7503))
        self.assertEqual((values["proc_mask"], values["point_cloud_frame"]), ("IMU|PCL", "os_lidar"))
        self.assertIs(values["use_system_default_qos"], True)  # or the recording can lose scans
        self.assertEqual(values["timestamp_mode"], "")         # as the sensor has it
        self.assertTrue(values["metadata"].startswith(str(self.home)))  # not in the folder Studio was started from

    def test_a_separate_imu_needs_the_computers_clock(self):
        self.assertEqual(self.settings("a", True)["timestamp_mode"], "TIME_FROM_ROS_TIME")

    def test_the_last_sensor_is_remembered(self):
        self.assertEqual(driver.last_sensor(), "")
        for host in ("os-991900000001.local", 'odd "name": #1'):
            self.assertEqual(self.settings(host)["sensor_hostname"], host)
            self.assertEqual(driver.last_sensor(), host)

    def test_says_how_to_get_the_driver(self):
        with self.assertRaisesRegex(driver.DriverMissing, "build_driver.sh"):
            driver.command("settings.yaml")

    def test_the_driver_is_started_from_its_own_folder_and_all_of_it_is_stopped(self):
        self.build()
        lines, ended = queue.Queue(), queue.Queue()
        program = Program(driver.command("/a b/settings.yaml"), lines.put, lambda: ended.put(True))
        self.assertEqual(lines.get(timeout=5), "started launch ouster_ros driver.launch.py params_file:=/a b/settings.yaml viz:=false")
        child = int(lines.get(timeout=5).split()[1])
        self.assertTrue(program.running)
        program.stop()
        ended.get(timeout=5)
        self.assertFalse(program.running)
        self.assertTrue(gone(child))
        program.stop()  # nothing left to stop: no error

    def test_the_driver_does_not_outlive_studio(self):
        """Left behind, it would share the data with the next one."""
        self.build()
        studio = subprocess.Popen([sys.executable, "-c", f"""if True:
            import sys, threading
            from pathlib import Path
            sys.path.insert(0, {str(REPO)!r})
            from plugins.ouster_drv import driver
            from plugins.programs import Program
            driver.WORKSPACE = Path({str(driver.WORKSPACE)!r})
            Program(driver.command("x"), lambda line: print(line, flush=True), lambda: None)
            threading.Event().wait()"""], stdout=subprocess.PIPE, text=True)
        with studio:
            child = next(int(line.split()[1]) for line in studio.stdout if line.startswith("child"))
            self.assertFalse(gone(child, 0.5))
            studio.kill()
        self.assertTrue(gone(child))

    def test_notices_when_another_program_gets_the_data(self):
        self.assertTrue(driver.ports_free())
        for family, address in ((socket.AF_INET, "0.0.0.0"), (socket.AF_INET6, "::")):
            with socket.socket(family, socket.SOCK_DGRAM) as other:
                other.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)  # as the driver does
                other.bind((address, driver.PORTS[1]))
                self.assertFalse(driver.ports_free(0.2))

    def test_a_driver_that_gives_up_is_noticed(self):
        self.build('echo "Failed to initialize client"; exit 1')
        lines, ended = queue.Queue(), queue.Queue()
        program = Program(driver.command("x"), lines.put, lambda: ended.put(True))
        ended.get(timeout=5)
        self.assertEqual((lines.get(), program.running), ("Failed to initialize client", False))

    def test_firewall_command_is_for_the_port_the_sensor_is_plugged_in_to(self):
        route = subprocess.CompletedProcess([], 0, "169.254.9.9 dev enp3s0 src 169.254.1.1 uid 1000 \\    cache \n")
        with mock.patch.object(driver.subprocess, "run", return_value=route):
            self.assertEqual(driver.firewall_command("127.0.0.1:80"),
                             "sudo ufw allow in on enp3s0 to any port 7502,7503 proto udp")
        with mock.patch.object(driver.subprocess, "run", side_effect=FileNotFoundError):
            self.assertEqual(driver.firewall_command("127.0.0.1"), "sudo ufw allow 7502,7503/udp")


@unittest.skipUnless(rclpy, "no ROS 2 environment")
class RatesTest(unittest.TestCase):
    def test_counts_scans_and_imu_messages(self):
        lines = queue.Queue()
        with mock.patch.dict(os.environ, {"ROS_DOMAIN_ID": "87"}):
            program = Program(driver.RATES, lines.put, lambda: None)
            self.addCleanup(program.stop)
            context = rclpy.Context()
            rclpy.init(context=context)
        self.addCleanup(rclpy.shutdown, context=context)
        node = rclpy.create_node("sensor", context=context)
        # as the driver sends them with the settings of write_settings
        scans, imu = node.create_publisher(PointCloud2, "/ouster/points", 10), node.create_publisher(Imu, "/ouster/imu", 10)
        end = time.time() + 15
        while time.time() < end and not (scans.get_subscription_count() and imu.get_subscription_count()):
            time.sleep(0.05)
        scan = PointCloud2(height=128, width=1024, point_step=48, data=bytes(128 * 1024 * 48))  # the largest, 6 MB
        for _ in range(30):
            scans.publish(scan)
            for _ in range(5):
                imu.publish(Imu())
                time.sleep(0.02)
        time.sleep(2.5)  # nothing is sent: that must be told too
        seen = [tuple(int(v) for v in lines.get().split()) for _ in range(lines.qsize())]
        self.assertEqual([sum(column) for column in zip(*seen)], [30, 150], seen)
        self.assertEqual(seen[-1], (0, 0))


@unittest.skipUnless(display(), "no display")
class WindowTest(Home):
    def setUp(self):
        super().setUp()
        self.recorded = []
        self.box = mock.patch.object(window, "messagebox").start()
        self.ask_name = mock.patch.object(window.simpledialog, "askstring").start()
        mock.patch.object(driver, "RATES", ["sleep", "100"]).start()  # no ROS 2 needed: the tests say what arrives
        self.root = tk.Tk()
        self.addCleanup(self.root.destroy)
        self.window = self.open()

    def open(self):
        opened = window.OusterWindow(tk.Toplevel(self.root), lambda *topics: self.recorded.append(topics))
        self.addCleanup(opened.disconnect)
        return opened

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

    def connect(self, description=None):
        stand_in = StandIn(description)
        self.enterContext(stand_in)
        self.window.sensor_var.set(stand_in.host)
        self.window.btn_connect.invoke()
        self.assertEqual(str(self.window.btn_connect["state"]), "disabled")
        return stand_in

    def test_everything_fits_in_the_window(self):
        for size in (10, 16):  # letters are wider on other computers
            tkinter.font.nametofont("TkDefaultFont", self.root).configure(size=size)
            opened = self.open().root
            self.root.update()
            self.assertLessEqual(opened.winfo_reqwidth(), opened.winfo_width(), size)

    def test_connects_and_starts_the_driver(self):
        self.build()
        self.connect(describe(32))
        self.wait(lambda: "started launch ouster_ros" in self.said())
        self.assertEqual(self.window.about["text"], "OS-1-32, 32 channels, 1024x10, firmware 2.1.1.")
        self.assertTrue(self.window.busy())
        self.assertEqual(str(self.window.btn_disconnect["state"]), "normal")
        self.window.btn_disconnect.invoke()
        self.wait(lambda: not self.window.busy())
        self.assertEqual([str(b["state"]) for b in (self.window.btn_connect, self.window.btn_disconnect)], ["normal", "disabled"])
        self.assertNotIn("by itself", self.said())

    def test_a_sensor_that_cannot_be_used(self):
        self.build()
        self.connect(describe(16, "1.13.0"))
        self.wait(lambda: "2.0 or newer" in self.window.about["text"])
        self.assertFalse(self.window.busy())
        self.assertEqual(str(self.window.btn_connect["state"]), "normal")
        self.assertEqual(str(self.window.btn_profile["state"]), "disabled")

    def test_without_the_driver_it_says_how_to_get_it(self):
        self.connect()
        self.wait(lambda: "build_driver.sh" in self.said())
        self.assertFalse(self.window.busy())
        self.assertEqual(str(self.window.btn_profile["state"]), "normal")  # the sensor did answer

    def test_a_driver_that_gives_up(self):
        self.build('echo "Failed to initialize client"; exit 1')
        self.connect()
        self.wait(lambda: "by itself" in self.window.data["text"])
        self.assertIn("Failed to initialize client", self.said())
        self.assertFalse(self.window.busy())
        self.assertEqual(str(self.window.btn_connect["state"]), "normal")

    def test_tells_what_arrives(self):
        self.build()
        self.connect()
        self.wait(lambda: "started launch" in self.said())
        self.assertEqual(str(self.window.btn_record["state"]), "disabled")
        self.window.arrived(10, 100)
        self.assertEqual(self.window.data["text"], "Receiving 10 scans and 100 IMU messages a second.")
        self.assertEqual(str(self.window.btn_record["state"]), "normal")
        self.window.arrived(10, 0)
        self.assertEqual(self.window.data["text"], "Receiving 10 scans a second, but no IMU data.")

    def test_a_firewall_that_keeps_the_data_out(self):
        self.build()
        self.connect()
        self.wait(lambda: "started launch" in self.said())
        for _ in range(window.QUIET - 1):
            self.window.arrived(0, 0)
        self.assertNotIn("firewall", self.said())
        self.window.arrived(0, 0)
        self.window.arrived(0, 0)
        self.assertIn("firewall", self.window.data["text"])
        self.assertEqual(self.window.console.get("1.0", tk.END).count("sudo ufw allow"), 1)  # there it can be copied
        self.window.arrived(10, 100)
        self.assertIn("Receiving 10", self.window.data["text"])

    def test_does_not_share_the_data_with_another_driver(self):
        self.build()
        with mock.patch.object(driver, "ports_free", return_value=False):
            self.connect()
            self.wait(lambda: "already" in self.window.data["text"])
        self.assertIn("pkill", self.said())
        self.assertFalse(self.window.busy())
        self.assertNotIn("started launch", self.said())

    def test_the_recorder_gets_the_topics(self):
        self.build()
        self.connect()
        self.wait(lambda: "started launch" in self.said())
        self.window.arrived(10, 100)
        self.window.btn_record.invoke()
        self.window.clock_var.set(True)
        self.window.btn_record.invoke()
        self.assertEqual(self.recorded, [("/ouster/points", "/ouster/imu"), ("/ouster/points", None)])

    def test_a_separate_imu_changes_the_drivers_clock(self):
        self.build("cat ${4#params_file:=}")
        self.window.clock_var.set(True)
        self.connect()
        self.wait(lambda: "TIME_FROM_ROS_TIME" in self.said())

    def test_adds_a_lidar_profile_with_what_the_sensor_said(self):
        self.assertEqual(str(self.window.btn_profile["state"]), "disabled")
        self.build()
        self.connect(describe(128, mode="2048x10"))
        self.wait(lambda: "started launch" in self.said())
        self.ask_name.return_value = None  # cancelled
        self.window.btn_profile.invoke()
        self.assertEqual(profiles.load(), {})
        self.assertEqual(self.ask_name.call_args.kwargs["initialvalue"], "OS-1-128 2048x10")
        self.ask_name.return_value = "roof"
        self.window.btn_profile.invoke()
        found = profiles.load()["roof"]
        self.assertEqual((found["N_SCAN"], found["Horizon_SCAN"], found["imuHasOrientation"]), (128, 2048, False))
        self.assertIn("roof", self.said())
        self.box.askyesno.return_value = False  # there is one already
        with mock.patch.object(profiles, "add") as add:
            self.window.btn_profile.invoke()
            add.assert_not_called()
        self.ask_name.return_value = "VLP-16"
        self.window.btn_profile.invoke()
        self.box.showerror.assert_called_once()

    def test_the_last_sensor_is_filled_in(self):
        self.assertEqual(self.window.sensor_var.get(), "")
        driver.write_settings("os-991900000001.local")
        self.assertEqual(self.open().sensor_var.get(), "os-991900000001.local")

    def test_disconnecting_while_it_is_still_looking(self):
        self.build()
        self.connect()
        self.window.disconnect()
        self.wait(lambda: str(self.window.btn_connect["state"]) == "normal")
        time.sleep(0.5)
        self.root.update()
        self.assertFalse(self.window.busy())
        self.assertNotIn("started launch", self.said())


@unittest.skipUnless(display(), "no display")
class StudioTest(Home):
    def setUp(self):
        super().setUp()
        with mock.patch.dict(os.environ, {"HOME": str(self.home)}):
            import lio_sam_studio
        self.box = mock.patch.object(lio_sam_studio, "messagebox").start()
        mock.patch.object(lio_sam_studio.RecorderGUI, "refresh_topics").start()
        mock.patch.object(driver, "RATES", ["sleep", "100"]).start()
        self.root = tk.Tk()
        self.addCleanup(lambda: self.alive() and self.root.destroy())
        self.hub = lio_sam_studio.StudioHub(self.root)

    def alive(self):
        try:
            return bool(self.root.winfo_exists())
        except tk.TclError:
            return False

    def open(self):
        """By a click on the card, as a user does."""
        title = next(label for card in self.root.winfo_children() for label in card.winfo_children()
                     if label.winfo_class() == "Label" and label["text"] == "Ouster Sensor")
        self.root.update()
        title.event_generate("<Button-1>")
        return self.hub.windows["ouster"][1]

    def connect(self):
        self.build()
        app = self.open()
        self.addCleanup(lambda: app.driver and app.driver.stop())
        app.sensor_var.set(self.enterContext(StandIn()).host)
        app.btn_connect.invoke()
        end = time.time() + 8
        while not app.busy() and time.time() < end:
            self.root.update()
            time.sleep(0.02)
        self.assertTrue(app.busy())
        return app, app.driver

    def test_all_cards_fit_in_the_window(self):
        self.root.update()
        self.assertLessEqual(self.root.winfo_reqheight(), self.root.winfo_height())

    def test_record_opens_the_recorder_with_the_topics(self):
        app = self.open()
        app.arrived(10, 100)
        app.btn_record.invoke()
        recorder = self.hub.windows["record"][1]
        self.assertEqual((recorder.lidar_var.get(), recorder.imu_var.get()), ("/ouster/points", "/ouster/imu"))
        recorder.imu_var.set("/imu/data")
        app.clock_var.set(True)
        app.btn_record.invoke()  # a separate IMU: only the user knows its topic
        self.assertEqual((recorder.lidar_var.get(), recorder.imu_var.get()), ("/ouster/points", "/imu/data"))

    def test_closing_asks_while_the_sensor_is_connected_and_stops_the_driver(self):
        _, program = self.connect()
        self.box.askyesno.return_value = False
        self.hub.close_tool("ouster")
        self.hub.quit()
        self.assertTrue(self.alive() and "ouster" in self.hub.windows and program.running)
        self.assertIn("the sensor", self.box.askyesno.call_args.args[1])
        self.box.askyesno.return_value = True
        self.hub.close_tool("ouster")
        self.assertNotIn("ouster", self.hub.windows)
        end = time.time() + 5
        while program.running and time.time() < end:
            time.sleep(0.05)
        self.assertFalse(program.running)


if __name__ == "__main__":
    unittest.main()
