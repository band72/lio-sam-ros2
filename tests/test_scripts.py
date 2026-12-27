"""Tests of run_survey.sh and record_survey.sh, with a stand-in for the ros2 command that writes down how it is called.

usage: python3 tests/test_scripts.py
"""
import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
ROS2 = '() { printf "%s\\n" "$*" >> "$CALLS"; if [ "$1" = service ]; then echo "lio_sam.srv.SaveMap_Response(success=$SAVED)"; fi; }'


class ScriptTest(unittest.TestCase):
    def setUp(self):
        self.home = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.home)
        self.recording = self.home / "drive one"
        self.recording.mkdir()

    def run_script(self, name, *args, answer="n", saved=True):
        calls = self.home / "calls"
        calls.write_text("")
        env = {**os.environ, "HOME": str(self.home), "CALLS": str(calls), "SAVED": str(saved),
               "BASH_FUNC_ros2%%": ROS2, "BASH_FUNC_sleep%%": "() { :; }"}
        done = subprocess.run([REPO / name, *map(str, args)], env=env, input=answer + "\n", capture_output=True, text=True, timeout=30)
        self.calls = calls.read_text().splitlines()
        return done

    def call(self, start):
        found = [c for c in self.calls if c.startswith(start)]
        self.assertEqual(len(found), 1, f"{start}: {self.calls}")
        return found[0]


class RunSurvey(ScriptTest):
    def run_survey(self, *args, **more):
        return self.run_script("run_survey.sh", *args, **more)

    def test_needs_a_recording_that_exists(self):
        for args in ((), (self.home / "none",)):
            with self.subTest(args=args):
                done = self.run_survey(*args)
                self.assertNotEqual(done.returncode, 0)
                self.assertEqual(self.calls, [])

    def test_unknown_option_is_refused(self):
        self.assertNotEqual(self.run_survey(self.recording, "--rat", "0.1").returncode, 0)
        self.assertEqual(self.calls, [])

    def test_uses_the_settings_in_this_folder(self):
        """Not the copy made when LIO-SAM was built."""
        self.run_survey(self.recording)
        self.assertIn(f"params_file:={REPO}/config/params.yaml", self.call("launch"))

    def test_settings_can_be_chosen(self):
        other = self.home / "other.yaml"
        shutil.copy(REPO / "config" / "params_survey_grade.yaml", other)
        for given, used in (("params_ouster64_outdoor.yaml", REPO / "config" / "params_ouster64_outdoor.yaml"), (other, other)):
            with self.subTest(given=given):
                self.run_survey(self.recording, "--params", given)
                self.assertIn(f"params_file:={used}", self.call("launch"))
        self.assertNotEqual(self.run_survey(self.recording, "--params", "none.yaml").returncode, 0)
        self.assertEqual(self.calls, [])

    def test_speed_suits_the_lidar(self):
        """As LIO-SAM Studio does it."""
        for settings, rate in (("params_survey_grade.yaml", "0.4"), ("params_ouster64_outdoor.yaml", "0.2")):
            with self.subTest(settings=settings):
                self.run_survey(self.recording, "--params", settings)
                self.assertEqual(self.call("bag play"), f"bag play {self.recording} --clock --rate {rate}")

    def test_speed_can_be_chosen(self):
        self.run_survey(self.recording, "--rate", "1")
        self.assertIn("--rate 1", self.call("bag play"))

    def test_landmarks(self):
        self.run_survey(self.recording)
        self.assertIn("use_landmarks:=false", self.call("launch"))
        self.run_survey("--use-landmarks", self.recording)
        self.assertIn("use_landmarks:=true", self.call("launch"))

    def test_saves_inside_the_home_folder(self):
        """LIO-SAM puts the home folder in front of the destination itself."""
        done = self.run_survey(self.recording, answer="y")
        self.assertRegex(self.call("service call"), r"destination: '/Downloads/LIO_SAM_MAP/drive one_\d{8}_\d{6}/'")
        self.assertIn(f"Map saved: {self.home}/Downloads/LIO_SAM_MAP/drive one_", done.stdout)

    def test_map_folder_can_be_chosen(self):
        self.run_survey(self.recording, "--map-dir", self.home / "maps" / "a", answer="y")
        self.assertIn("destination: '/maps/a/'", self.call("service call"))

    def test_map_folder_must_be_inside_the_home_folder(self):
        for folder in ("/tmp/elsewhere", self.home, f"{self.home}/../elsewhere", f"{self.home}/it's"):
            with self.subTest(folder=folder):
                self.assertNotEqual(self.run_survey(self.recording, "--map-dir", folder).returncode, 0)
                self.assertEqual(self.calls, [])

    def test_says_when_the_map_was_not_saved(self):
        done = self.run_survey(self.recording, answer="y", saved=False)
        self.assertNotIn("Map saved", done.stdout)
        self.assertIn("NOT saved", done.stdout)

    def test_does_not_save_unasked(self):
        self.run_survey(self.recording)
        self.assertFalse([c for c in self.calls if c.startswith("service")])


class RecordSurvey(ScriptTest):
    def test_topics_can_be_chosen(self):
        self.run_script("record_survey.sh", "drive", "--lidar", "/ouster/points", "--imu", "/ouster/imu")
        self.assertEqual(self.calls, ["bag record -o drive /ouster/points /ouster/imu"])

    def test_defaults(self):
        self.run_script("record_survey.sh")
        self.assertRegex(self.call("bag record"), r"^bag record -o lio_sam_survey_\d{8}_\d{6} /points_raw /imu_correct$")

    def test_unknown_option_is_refused(self):
        self.assertNotEqual(self.run_script("record_survey.sh", "--lidr", "/a").returncode, 0)
        self.assertEqual(self.calls, [])


if __name__ == "__main__":
    unittest.main()
