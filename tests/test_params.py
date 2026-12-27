"""Tests of plugins/params. The window tests need a display and are skipped without one.

usage: python3 tests/test_params.py
"""
import os
import re
import shutil
import sys
import tempfile
import tkinter as tk
import unittest
from pathlib import Path
from unittest import mock

import yaml

REPO = UPSTREAM = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))
from plugins.params import profiles, sensors  # noqa: E402
from plugins.params import tab as tab_module  # noqa: E402
from plugins.params.params_file import ParamsError, ParamsFile  # noqa: E402
from plugins.params.settings import NOT_SHOWN, PRESETS, SETTINGS, check_together, parse, show  # noqa: E402

# A copy of the settings files, with a params.yaml that is always the same: the user may have edited the real one.
_copy = tempfile.TemporaryDirectory()
CONFIG = Path(_copy.name)
for f in (REPO / "config").glob("params*.yaml"):
    shutil.copy(f, CONFIG)
shutil.copy(CONFIG / "params_survey_grade.yaml", CONFIG / "params.yaml")
FILES = sorted(CONFIG.glob("params*.yaml"))


def setUpModule():
    home = tempfile.TemporaryDirectory()  # not the lidar profiles of whoever runs the tests
    unittest.addModuleCleanup(home.cleanup)
    unittest.enterModuleContext(mock.patch.dict(os.environ, {"XDG_CONFIG_HOME": home.name}))


def load(path):
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))["/**"]["ros__parameters"]


class Folder(unittest.TestCase):
    def setUp(self):
        self.dir = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.dir)
        for f in FILES:
            shutil.copy(f, self.dir)
        self.path = self.dir / "params.yaml"


def lidar_profile(**changes):
    """As plugins/ouster_drv makes them, with an IMU that is not where it usually is."""
    return {"sensor": "ouster", "N_SCAN": 32, "Horizon_SCAN": 1024, "lidarMinRange": 1.0, "imuHasOrientation": False,
            "imuAccelerationInG": False, "extrinsicTrans": (0.01, 0.02, 0.03), "extrinsicRot": sensors.HALF_TURN,
            "extrinsicRPY": sensors.IDENTITY, **changes}


class ProfilesTest(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / "lio-sam-studio" / "lidars.json"
        self.enterContext(mock.patch.dict(os.environ, {"XDG_CONFIG_HOME": folder.name}))

    def test_added_profiles_are_kept_and_can_be_removed(self):
        self.assertEqual(profiles.load(), {})
        profiles.add("roof", lidar_profile())
        profiles.add("van", lidar_profile(N_SCAN=16))
        self.assertEqual(profiles.load(), {"roof": lidar_profile(), "van": lidar_profile(N_SCAN=16)})
        profiles.add("roof", lidar_profile(N_SCAN=128))
        profiles.remove("van")
        self.assertEqual(profiles.load(), {"roof": lidar_profile(N_SCAN=128)})

    def test_a_name_that_is_taken_or_empty_is_refused(self):
        for name in ("64 channels, 1024 per turn", "VLP-16", profiles.OTHER, "", "  "):
            with self.assertRaises(ValueError, msg=name):
                profiles.add(name, lidar_profile())
        self.assertFalse(self.path.exists())

    def test_values_that_cannot_work_are_refused(self):
        with self.assertRaisesRegex(ValueError, "N_SCAN"):
            profiles.add("roof", lidar_profile(N_SCAN=0))
        self.assertFalse(self.path.exists())

    def test_a_damaged_file_does_no_harm(self):
        profiles.add("roof", lidar_profile())
        good = self.path.read_text()
        self.path.write_text(good[:40])
        self.assertEqual(profiles.load(), {})
        with self.assertRaisesRegex(ValueError, "lidars.json"):  # not written over: it may hold more profiles
            profiles.add("van", lidar_profile())
        self.assertEqual(self.path.read_text(), good[:40])
        self.path.write_text(good.replace('"N_SCAN": 32', '"N_SCAN": "many"'))
        self.assertEqual(profiles.load(), {})

    def test_profiles_come_first_and_only_for_their_make(self):
        profiles.add("roof", lidar_profile())
        self.assertEqual(list(profiles.models("ouster"))[:2], ["roof", next(iter(sensors.LIDARS["ouster"]))])
        self.assertEqual(profiles.models("velodyne"), sensors.LIDARS["velodyne"])
        self.assertEqual(profiles.models(None), {})

    def test_the_name_goes_by_the_lidar(self):
        """Another IMU or nearest point does not make it another lidar."""
        profiles.add("roof", lidar_profile())
        profiles.add("van", lidar_profile())
        values = {"sensor": "ouster", "N_SCAN": 32, "Horizon_SCAN": 1024, "imuHasOrientation": True}
        self.assertEqual(profiles.lidar_name(values), "roof")
        self.assertEqual(profiles.lidar_name(values, "van"), "van")
        self.assertEqual(profiles.lidar_name({**values, "N_SCAN": 64}, "van"), "64 channels, 1024 per turn")


class SettingsTest(unittest.TestCase):
    def test_every_setting_in_the_files_is_in_the_form_or_explained(self):
        self.assertGreaterEqual(len(FILES), 5)
        for f in FILES:
            self.assertEqual(set(load(f)) - set(SETTINGS) - set(NOT_SHOWN), set(), f.name)

    def test_defaults_and_types_are_those_of_lio_sam(self):
        source = UPSTREAM / "include/lio_sam/utility.hpp"
        code = dict(re.findall(r'declare_parameter\("(\w+)", ([^)]+)\)', source.read_text()))
        for name, setting in SETTINGS.items():
            text, kind = code[name], type(setting.default)
            if kind is tuple:
                continue
            self.assertEqual({"true": True, "false": False}.get(text, kind(text.strip('"'))) if kind is not int else int(text),
                             setting.default, name)
            if kind is not str:
                self.assertEqual("." in text or "e-" in text, kind is float, name)

    def test_ousters_own_imu_goes_with_the_drivers_topics(self):
        """scripts/convert_ros1_bag.py writes /points_raw and /imu_correct, but with another IMU."""
        values = load(CONFIG / "params_ouster64_own_imu.yaml")
        self.assertEqual((values["pointCloudTopic"], values["imuTopic"]), sensors.TOPICS["ouster"])

    def test_installed_files_are_valid(self):
        for f in FILES:
            values = {n: ParamsFile(f).value(n) for n in SETTINGS}
            check_together(values)
            self.assertEqual(ParamsFile(f).refused(), [])

    def test_values_that_cannot_work(self):
        for name, text, says in (
                ("mappingSurfLeafSize", "0", "more than 0"), ("numberOfCores", "2.5", "whole"), ("N_SCAN", "0", "at least 1"),
                ("lidarMaxRange", "far", "not a number"), ("lidarMaxRange", "nan", "not a number"), ("imuGravity", "-9.8", "at least"),
                ("imuRPYWeight", "1.5", "at most 1"), ("sensor", "riegl", "velodyne, ouster or livox"), ("imuTopic", 'a"b', "topic"),
                ("imuTopic", "", "topic"), ("extrinsicTrans", ["1", "2"], "3 numbers"),
                ("extrinsicRot", "1 0 0 0 1 0 0 0 2".split(), "not a rotation"),
                ("extrinsicRot", "1 0 0 0 1 0 0 0 -1".split(), "mirrors")):
            with self.assertRaisesRegex(ValueError, says, msg=f"{name} {text}"):
                parse(SETTINGS[name], text)
        self.assertEqual(parse(SETTINGS["extrinsicRot"], "-1 0 0 0 1 0 0 0 -1".split())[0], -1)

    def test_shown_values_read_back_the_same(self):
        for f in FILES:
            for name, setting in SETTINGS.items():
                value = ParamsFile(f).value(name)
                self.assertEqual(parse(setting, show(value)), value, name)


class ParamsFileTest(Folder):
    def test_only_the_changed_value_changes(self):
        before = self.path.read_text().splitlines()
        ParamsFile(self.path).save({"mappingSurfLeafSize": 0.35})
        after = self.path.read_text().splitlines()
        different = [(a, b) for a, b in zip(before, after) if a != b]
        self.assertEqual(len(before), len(after))
        self.assertEqual(len(different), 1)
        self.assertRegex(different[0][1], r"^    mappingSurfLeafSize: 0\.35 +# default: 0\.4 - outdoor")
        self.assertEqual([p.name for p in self.dir.iterdir() if p.name.startswith(".")], [])

    def test_every_setting_can_be_changed(self):
        new = {}
        for name, s in SETTINGS.items():
            if type(s.default) is bool:
                new[name] = not ParamsFile(self.path).value(name)
            elif s.choices:
                new[name] = "ouster"
            elif type(s.default) is str:
                new[name] = "/other/topic"
            elif type(s.default) is tuple:
                new[name] = (0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)[:len(s.default)]
            else:
                new[name] = type(s.default)(7)
        for f in FILES:
            path = self.dir / f.name
            other = {k: v for k, v in load(path).items() if k not in SETTINGS}
            ParamsFile(path).save(new)
            saved = load(path)
            for name, value in new.items():
                got = tuple(saved[name]) if isinstance(value, tuple) else saved[name]
                self.assertEqual(got, value, name)
                self.assertIs(type(got), type(value), name)
            self.assertEqual({k: v for k, v in saved.items() if k not in SETTINGS}, other)
            self.assertEqual(path.read_text().count("#"), f.read_text().count("#"))

    def test_numbers_keep_the_point_ros_needs(self):
        for value in (1000.0, 1e-5, 1e20, 0.1, -3.0):
            ParamsFile(self.path).save({"lidarMaxRange": value})
            got = load(self.path)["lidarMaxRange"]
            self.assertIsInstance(got, float)
            self.assertEqual(got, value)
            self.assertIn(".", ParamsFile(self.path).texts("lidarMaxRange"))

    def test_finds_numbers_that_ros_refuses(self):
        text = self.path.read_text().replace("lidarMaxRange: 1000.0", "lidarMaxRange: 80").replace("N_SCAN: 16", "N_SCAN: 16.0")
        self.path.write_text(text.replace("extrinsicTrans:  [ 0.0,", "extrinsicTrans:  [ 0,"))
        f = ParamsFile(self.path)
        self.assertEqual(sorted(f.refused()), ["N_SCAN", "extrinsicTrans", "lidarMaxRange"])
        f.save({n: f.value(n) for n in f.refused()})
        self.assertEqual(ParamsFile(self.path).refused(), [])
        self.assertEqual(ParamsFile(self.path).value("lidarMaxRange"), 80)

    def test_settings_missing_from_the_file_are_added(self):
        for end in ("", "\n"):
            path = self.dir / "params_survey_grade.yaml"
            path.write_text((CONFIG / path.name).read_text().rstrip("\n") + end)
            self.assertEqual(ParamsFile(path).value("gpsSampleDistance"), 5.0)
            ParamsFile(path).save({"gpsSampleDistance": 8.0, "landmarkVariance": 0.5})
            self.assertEqual((load(path)["gpsSampleDistance"], load(path)["landmarkVariance"]), (8.0, 0.5))

    def test_windows_line_endings_and_byte_order_mark(self):
        self.path.write_bytes(b"\xef\xbb\xbf" + self.path.read_bytes().replace(b"\n", b"\r\n"))
        lines = self.path.read_bytes().count(b"\r\n")
        ParamsFile(self.path).save({"extrinsicRot": (0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0), "z_tollerance": 2.0})
        data = self.path.read_bytes()
        self.assertEqual((data.count(b"\r\n"), data.count(b"\n")), (lines, lines))
        self.assertEqual(load(self.path)["extrinsicRot"][1], -1.0)

    def test_empty_value(self):
        self.path.write_text(self.path.read_text().replace("N_SCAN: 16 ", "N_SCAN: "))
        with self.assertRaises(ValueError):
            ParamsFile(self.path).value("N_SCAN")
        ParamsFile(self.path).save({"N_SCAN": 32})
        self.assertEqual(load(self.path)["N_SCAN"], 32)

    def test_files_that_are_not_settings(self):
        for text in ("", "a: 1", "/**:\n  ros__parameters:\n", "a: [", "/**:\n  ros__parameters:\n    N_SCAN: 1\n    N_SCAN: 2\n"):
            self.path.write_text(text)
            with self.assertRaises(ParamsError):
                ParamsFile(self.path)
        with self.assertRaises(ParamsError):
            ParamsFile(self.dir / "none.yaml")


def display():
    try:
        tk.Tk().destroy()
        return True
    except tk.TclError:
        return False


@unittest.skipUnless(display(), "no display")
class TabBase(Folder):
    def setUp(self):
        super().setUp()
        self.root = tk.Tk()
        self.root.withdraw()
        self.addCleanup(self.root.destroy)
        self.config = tk.StringVar(self.root, "params.yaml")
        self.added = []
        self.tab = tab_module.AdvancedTab(self.root, self.config, str(self.dir), str(CONFIG), self.added.append)
        self.tab.pack()
        self.box = mock.patch.object(tab_module, "messagebox").start()
        self.addCleanup(mock.patch.stopall)

    def set(self, name, text):
        self.tab.vars[name].set(text)

    def state(self, button):
        return str(button["state"])


class TabTest(TabBase):
    def test_change_and_save(self):
        self.assertEqual(self.state(self.tab.btn_save), "disabled")
        self.set("mappingSurfLeafSize", "0.35")
        self.assertEqual(self.tab.edited(), ["mappingSurfLeafSize"])
        self.assertIn("Not saved", self.tab.status["text"])
        self.assertEqual(load(self.path)["mappingSurfLeafSize"], 0.2)
        self.tab.btn_save.invoke()
        self.assertEqual(load(self.path)["mappingSurfLeafSize"], 0.35)
        self.assertEqual(self.tab.edited(), [])

    def test_wrong_value_cannot_be_saved(self):
        self.set("lidarMaxRange", "0.5")
        self.assertIn("less than lidarMaxRange", self.tab.status["text"])
        self.assertEqual(self.state(self.tab.btn_save), "disabled")
        self.assertFalse(self.tab.save())
        self.tab.btn_undo.invoke()
        self.assertEqual(self.tab.edited(), [])

    def test_presets_leave_the_equipment_alone(self):
        self.config.set("params_ouster64.yaml")
        self.set("imuTopic", "/mine/imu")
        self.tab.use_preset("Medium accuracy, fast")
        self.assertTrue(self.tab.save())
        saved, fast = load(self.dir / "params_ouster64.yaml"), load(CONFIG / "params_med_accuracy_fast.yaml")
        self.assertEqual((saved["N_SCAN"], saved["sensor"], saved["imuTopic"]), (64, "ouster", "/mine/imu"))
        for name in SETTINGS:
            if not SETTINGS[name].hardware and name in fast:
                self.assertEqual(saved[name], fast[name], name)
        self.tab.use_preset(tab_module.ORIGINAL)
        self.tab.save()
        self.assertEqual(load(self.dir / "params_ouster64.yaml"), load(CONFIG / "params_ouster64.yaml"))
        self.assertEqual({f for _, f in PRESETS} - {f.name for f in FILES}, set())

    def test_save_as(self):
        self.set("z_tollerance", "2")
        with mock.patch.object(tab_module.simpledialog, "askstring", return_value="garage"):
            self.tab.save_as()
        self.assertEqual((self.added, self.config.get()), (["params_garage.yaml"], "params_garage.yaml"))
        self.assertEqual(load(self.dir / "params_garage.yaml")["z_tollerance"], 2.0)
        self.assertEqual(self.path.read_text(), (CONFIG / "params.yaml").read_text())
        for bad in ("garage", "../x", "a b"):
            with mock.patch.object(tab_module.simpledialog, "askstring", return_value=bad):
                self.tab.save_as()
        self.assertEqual((self.box.showerror.call_count, len(self.added)), (3, 1))

    def test_choosing_another_file_asks_first(self):
        for answer, chosen, value in ((None, "params.yaml", 0.2), (False, "params_ouster64.yaml", 0.2)):
            self.config.set("params.yaml")
            self.set("mappingSurfLeafSize", "0.35")
            self.box.askyesnocancel.return_value = answer
            self.config.set("params_ouster64.yaml")
            self.assertEqual((self.config.get(), self.tab.name), (chosen, chosen))
            self.assertEqual(load(self.path)["mappingSurfLeafSize"], value)
        self.config.set("params.yaml")
        self.set("mappingSurfLeafSize", "0.35")
        self.box.askyesnocancel.return_value = True
        self.config.set("params_ouster64.yaml")
        self.assertEqual((self.tab.name, self.tab.vars["N_SCAN"].get()), ("params_ouster64.yaml", "64"))
        self.assertEqual(load(self.path)["mappingSurfLeafSize"], 0.35)

    def test_text_for_a_run_has_unsaved_changes(self):
        self.assertEqual(self.tab.current_text(), self.path.read_text())
        self.set("lidarMaxRange", "80")
        self.assertIn("lidarMaxRange: 80.0 ", self.tab.current_text())
        self.assertEqual(load(self.path)["lidarMaxRange"], 1000.0)
        self.set("lidarMaxRange", "-1")
        with self.assertRaises(ValueError):
            self.tab.current_text()
        self.path.write_text("nothing")
        self.tab.refresh()
        with self.assertRaises(ParamsError):
            self.tab.current_text()

    def test_change_made_elsewhere_is_kept(self):
        self.set("numberOfCores", "8")
        self.path.write_text(self.path.read_text().replace("N_SCAN: 16", "N_SCAN: 32"))
        self.tab.refresh()
        self.assertEqual(self.tab.edited(), ["numberOfCores"])
        self.path.write_text(self.path.read_text().replace("imuGravity: 9.80511", "imuGravity: 9.81"))
        self.tab.save()
        saved = load(self.path)
        self.assertEqual((saved["N_SCAN"], saved["numberOfCores"], saved["imuGravity"]), (32, 8, 9.81))

    def test_broken_files(self):
        text = self.path.read_text()
        self.path.write_text(text.replace("lidarMaxRange: 1000.0", "lidarMaxRange: 80"))
        self.tab.refresh()
        self.assertIn("ROS 2 refuses", self.tab.status["text"])
        self.tab.btn_save.invoke()
        self.assertEqual(ParamsFile(self.path).refused(), [])
        for broken, says in (("nothing", "not a LIO-SAM"), (text.replace("N_SCAN: 16", "N_SCAN: [16]"), "wrong form"),
                             (text.replace("N_SCAN: 16", "N_SCAN: many"), "not a number")):
            self.path.write_text(broken)
            self.tab.refresh()
            self.assertIn(says, self.tab.status["text"])
            self.assertEqual(self.state(self.tab.btn_save), "disabled")
            self.assertEqual(self.path.read_text(), broken)
        self.path.write_text(text)
        self.tab.refresh()
        self.assertEqual(self.tab.edited(), [])


OUSTER = {"clouds": ["/points_raw"], "imus": ["/imu_correct", "/other"], "notes": [], "sensor": "ouster", "N_SCAN": 64,
          "Horizon_SCAN": 1024, "pointCloudTopic": "/points_raw", "frame": "os_sensor", "orientation": True, "in_g": False,
          "imuTopic": "/imu_correct"}


@unittest.skipUnless(display(), "no display")
class SensorsInTabTest(TabBase):
    def shown(self, *names):
        return [self.tab._shown(n) for n in names]

    def boxes(self):
        return self.tab.make.get(), self.tab.model.get(), self.tab.imu.get()

    def choose(self, box, value):
        box.set(value)
        {self.tab.make: self.tab._make_chosen, self.tab.model: self.tab._model_chosen, self.tab.imu: self.tab._imu_chosen}[box]()

    def test_boxes_follow_the_file_and_fields(self):
        self.assertEqual(self.boxes(), ("Velodyne", "VLP-16", sensors.SEPARATE))
        self.set("N_SCAN", "20")
        self.assertEqual(self.tab.model.get(), profiles.OTHER)
        self.tab.vars["extrinsicTrans"][0].set("1")
        self.assertEqual(self.tab.imu.get(), sensors.OWN_MOUNTING)
        self.config.set("params_ouster64_own_imu.yaml")
        self.box.askyesnocancel.return_value = False
        self.config.set("params_ouster64_own_imu.yaml")
        self.assertEqual(self.boxes(), ("Ouster", "64 channels, 1024 per turn", "Inside the Ouster (points in os_lidar)"))

    def test_choosing_every_sensor_gives_values_that_work(self):
        for make in sensors.MAKES:
            self.choose(self.tab.make, make)
            for model in sensors.LIDARS[sensors.MAKES[make]]:
                self.choose(self.tab.model, model)
                for imu in sensors.imu_choices(sensors.MAKES[make]):
                    self.choose(self.tab.imu, imu)
                    self.assertEqual(self.boxes(), (make, model, imu))
                    self.tab.values()
        self.assertEqual(self.shown("sensor", "imuAccelerationInG", "pointCloudTopic"), ["livox", "false", "/livox/lidar"])
        self.assertTrue(self.tab.save())
        self.assertEqual(load(self.path)["sensor"], "livox")

    def test_a_lidar_profile_can_be_chosen_and_removed(self):
        self.choose(self.tab.make, "Ouster")
        self.addCleanup(profiles.remove, "roof")
        profiles.add("roof", lidar_profile())  # while the tab is open
        self.tab.tk.call(self.tab.model["postcommand"])
        self.assertIn("roof", self.tab.model["values"])
        self.assertFalse(self.tab.btn_remove.winfo_manager())
        self.choose(self.tab.model, "roof")
        self.assertEqual(self.boxes(), ("Ouster", "roof", sensors.OWN_MOUNTING))
        self.assertEqual(self.shown("N_SCAN", "Horizon_SCAN", "extrinsicTrans"), ["32", "1024", ["0.01", "0.02", "0.03"]])
        self.box.askyesno.return_value = False
        self.tab.btn_remove.invoke()
        self.assertIn("roof", profiles.load())
        self.box.askyesno.return_value = True
        self.tab.btn_remove.invoke()
        self.assertEqual((profiles.load(), self.tab.model.get()), ({}, "32 channels, 1024 per turn"))
        self.assertNotIn("roof", self.tab.model["values"])
        self.assertFalse(self.tab.btn_remove.winfo_manager())

    def test_a_lidar_profile_leaves_a_separate_imu_alone(self):
        self.addCleanup(profiles.remove, "roof")
        profiles.add("roof", lidar_profile(N_SCAN=64))
        self.tab.set_recording(OUSTER)
        before = self.shown("imuHasOrientation", "extrinsicTrans", "extrinsicRot")
        self.choose(self.tab.model, "roof")
        self.assertEqual(self.shown("imuHasOrientation", "extrinsicTrans", "extrinsicRot"), before)
        self.assertEqual(self.boxes(), ("Ouster", "roof", sensors.SEPARATE))
        self.tab.set_recording({**OUSTER, "orientation": False, "frame": "os_lidar"})
        self.choose(self.tab.model, "roof")
        self.assertEqual(self.shown("extrinsicTrans"), [["0.01", "0.02", "0.03"]])

    def test_recording_decides_the_sensors(self):
        self.tab.set_recording(OUSTER)
        self.assertEqual(self.boxes(), ("Ouster", "64 channels, 1024 per turn", sensors.SEPARATE))
        self.assertIn("Ouster, 64 channels", self.tab.recording["text"])
        self.assertEqual(self.tab.mismatch(), "")
        self.assertTrue(self.tab.may_leave())  # nothing the user has to save
        self.box.askyesnocancel.assert_not_called()
        self.config.set("params_survey_grade.yaml")  # another file: still the same recording
        self.assertEqual(self.shown("sensor", "N_SCAN", "mappingSurfLeafSize"), ["ouster", "64", "0.2"])
        self.box.askyesnocancel.assert_not_called()
        self.tab.undo()
        self.assertEqual(self.shown("sensor"), ["ouster"])
        self.assertEqual(yaml.safe_load(self.tab.current_text())["/**"]["ros__parameters"]["sensor"], "ouster")
        self.tab.set_recording(None)
        self.assertEqual((self.shown("sensor", "N_SCAN"), self.tab.edited()), (["velodyne", "16"], []))

    def test_warns_when_settings_do_not_fit(self):
        self.tab.set_recording(OUSTER)
        self.choose(self.tab.make, "Velodyne")
        self.assertIn("lidar: ouster in the recording, velodyne", self.tab.mismatch())
        self.assertEqual(self.shown("pointCloudTopic"), ["/points_raw"])
        self.tab.undo()
        self.set("imuTopic", "/other")  # also in the recording
        self.assertEqual(self.tab.mismatch(), "")
        self.set("imuTopic", "/none")
        self.assertIn("IMU topic", self.tab.mismatch())

    def test_mounting_of_a_separate_imu_is_kept(self):
        self.tab.vars["extrinsicTrans"][2].set("0.3")
        self.tab.save()
        self.tab.set_recording(OUSTER)
        self.assertEqual(self.tab.vars["extrinsicTrans"][2].get(), "0.3")
        inside = {**OUSTER, "orientation": False, "frame": "os_lidar"}
        self.tab.set_recording(inside)
        self.assertEqual(self.tab.imu.get(), "Inside the Ouster (points in os_lidar)")


@unittest.skipUnless(display(), "no display")
class StudioTest(Folder):
    """The whole app, in a folder laid out as in the image."""

    def setUp(self):
        super().setUp()
        self.app_dir = self.dir / "app folder"
        shutil.copytree(UPSTREAM / "app", self.app_dir / "app")
        shutil.copytree(CONFIG, self.app_dir / "config")
        self.path = self.app_dir / "config" / "params.yaml"
        shutil.copytree(REPO / "plugins", self.app_dir / "plugins")
        for name in ("lio_sam_gui.py", "lio_sam_record_gui.py", "file_picker.py", "log_filter.py", "studio_style.py"):
            shutil.copy(UPSTREAM / name, self.app_dir)
        self.bag = self.dir / "bag"
        self.bag.mkdir()

    def open(self):
        for name in ("lio_sam_gui", "lio_sam_studio", "lio_sam_record_gui"):
            sys.modules.pop(name, None)
        paths = [str(self.app_dir), str(self.app_dir / "app")]
        with mock.patch.dict(os.environ, {"HOME": str(self.dir)}), \
                mock.patch.object(sys, "path", paths + sys.path):
            import lio_sam_gui
            import lio_sam_studio
        root = tk.Tk()
        self.addCleanup(lambda: self.alive(root) and root.destroy())
        hub = lio_sam_studio.StudioHub(root)
        hub.open_tool("survey", lio_sam_gui.LIOSAMApp)
        app = hub.windows["survey"][1]
        app.run_slam_pipeline = mock.Mock()
        app.read_sensors = mock.Mock()
        app.bag_path_var.set(str(self.bag))
        app._sensors_read(str(self.bag), OUSTER, "")
        self.box = mock.patch.object(lio_sam_gui, "messagebox").start()
        self.hub_box = mock.patch.object(lio_sam_studio, "messagebox").start()
        self.tab_box = mock.patch.object(tab_module, "messagebox").start()
        self.addCleanup(mock.patch.stopall)
        return root, hub, app, Path(lio_sam_gui.RUN_SETTINGS)

    @staticmethod
    def alive(root):
        try:
            return bool(root.winfo_exists())
        except tk.TclError:
            return False

    def test_run_uses_the_values_as_shown(self):
        root, _, app, run = self.open()
        app.settings.vars["lidarMaxRange"].set("nothing")
        app.start_slam()
        self.box.showerror.assert_called_once()
        self.assertFalse(run.exists())
        app.settings.vars["lidarMaxRange"].set("80")
        app.start_slam()
        self.assertEqual((load(run)["lidarMaxRange"], load(self.path)["lidarMaxRange"]), (80.0, 1000.0))
        self.assertIn("params.yaml and the changes", app.console.get("1.0", tk.END))

    def test_closing_asks_about_unsaved_changes(self):
        root, hub, app, _ = self.open()
        app.settings.vars["gpsCovThreshold"].set("3")
        self.tab_box.askyesnocancel.return_value = None
        hub.close_tool("survey")
        hub.quit()
        self.assertTrue(self.alive(root) and "survey" in hub.windows)
        self.tab_box.askyesnocancel.return_value = True
        hub.close_tool("survey")
        self.assertEqual((hub.windows, load(self.path)["gpsCovThreshold"]), ({}, 3.0))

    def test_run_uses_the_sensors_of_the_recording(self):
        _, _, app, run = self.open()
        app.start_slam()
        self.assertEqual((load(run)["sensor"], load(run)["N_SCAN"], load(self.path)["sensor"]), ("ouster", 64, "velodyne"))
        self.assertIn("Lidar: Ouster 64 channels", app.console.get("1.0", tk.END))
        self.box.askyesno.assert_not_called()

    def test_asks_before_a_run_with_the_wrong_sensor(self):
        _, _, app, _ = self.open()
        app.settings.vars["sensor"].set("velodyne")
        self.box.askyesno.return_value = False
        app.start_slam()
        self.box.askyesno.assert_called_once()
        app.run_slam_pipeline.assert_not_called()

    def test_typed_recording_is_read_before_the_run(self):
        _, _, app, _ = self.open()
        other = self.dir / "other"
        other.mkdir()
        app.bag_path_var.set(str(other))
        app.start_slam()
        app.start_slam()  # an impatient second click
        app.read_sensors.assert_called_once_with(str(other))
        app.run_slam_pipeline.assert_not_called()
        app._sensors_read(str(self.bag), OUSTER, "")  # a late answer about another recording
        app.start_slam()
        app._sensors_read(str(other), OUSTER, "")
        self.assertIn("Starting LIO-SAM", app.console.get("1.0", tk.END))

    def test_livox_format_is_converted(self):
        _, _, app, _ = self.open()
        app._convert = mock.Mock()
        app._sensors_read(str(self.bag), {"clouds": [], "imus": [], "notes": ["x"], "convert": "livox"}, "")
        app._convert.assert_called_once_with("convert_livox_bag.py", str(self.bag), str(self.bag) + "_points")

    def test_playback_speed_fits_the_lidar(self):
        _, _, app, _ = self.open()
        self.assertEqual(app.rate_var.get(), "0.2")
        app._sensors_read(str(self.bag), {**OUSTER, "N_SCAN": 16}, "")
        self.assertEqual(app.rate_var.get(), "0.4")
        app.rate_var.set("1")
        app._sensors_read(str(self.bag), OUSTER, "")
        self.assertEqual(app.rate_var.get(), "1")

    def test_unreadable_recording(self):
        _, _, app, _ = self.open()
        app._sensors_read(str(self.bag), None, "broken file")
        self.assertIn("broken file", app.console.get("1.0", tk.END))
        self.assertEqual(app.settings.vars["sensor"].get(), "velodyne")


if __name__ == "__main__":
    unittest.main()
