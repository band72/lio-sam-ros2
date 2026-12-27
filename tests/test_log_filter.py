"""Tests of log_filter.py. The window tests need a display and are skipped without one.

usage: python3 tests/test_log_filter.py
"""
import sys
import tkinter as tk
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from log_filter import KEEP, LogView, Sorter  # noqa: E402

IMU, PROJECTION, MAPPING = "lio_sam_imuPreintegration", "lio_sam_imageProjection", "lio_sam_mapOptimization"


def said(node, level, text, number=3):
    """A line as ros2 launch prints it."""
    return f"[{node}-{number}] [{level}] [1798220950.927738054] [{node}]: {text}"


SCAN = said(PROJECTION, "INFO", "cloudHandler called")
RESET = said(IMU, "WARN", "Large velocity: x=101.0, y=0.0, z=0.0, norm=101.0, reset IMU-preintegration!")
NO_IMU = said(PROJECTION, "INFO", "Waiting for IMU data ...")
LOOP = said(MAPPING, "WARN", "Loop ICP failed: converged=1, score=0.9 (threshold=0.3)")
EXCEPTION = [said(IMU, "ERROR", "GTSAM optimizer update or calculateEstimate exception:"),
             f"[{IMU}-3] Indeterminant linear system detected while working near variable", f"[{IMU}-3]",
             f"[{IMU}-3] more information.. Resetting parameters."]


class SorterTest(unittest.TestCase):
    def kinds(self, *lines):
        sorter = Sorter()
        return [sorter.sort(line)[0] for line in lines]

    def test_preintegration(self):
        for text in ("Large bias: ba_norm=1.2, bg_norm=0.1, reset IMU-preintegration!", "High predicted velocity: x=31.0"):
            self.assertEqual(self.kinds(said(IMU, "WARN", text)), ["imu"], text)
        self.assertEqual(self.kinds(RESET, f"[ERROR] [{IMU}-3]: process has died [pid 1, exit code -6]"), ["imu", "imu"])
        started_by_hand = "[WARN] [1798220950.927738054] [lio_sam_imu_preintegration]: Large bias: ba_norm=1.2"
        self.assertEqual(self.kinds(started_by_hand), ["imu"])

    def test_missing_data(self):
        for level, text in (("INFO", "Waiting for IMU data ..."), ("WARN", "Missing IMU data: nothing for 0.30 s."),
                            ("WARN", "Missing lidar data: nothing for 0.30 s."),
                            ("WARN", "/points is published best effort, so messages can get lost."),
                            ("WARN", "Point cloud timestamp not available, deskew function disabled"),
                            ("ERROR", "Point cloud ring channel not available, please configure your point cloud data!")):
            self.assertEqual(self.kinds(said(PROJECTION, level, text)), ["missing"], text)

    def test_other_problems(self):
        self.assertEqual(self.kinds(LOOP, "=> ERROR saving map: no answer", "=> Conversion FAILED, see messages above."), ["other"] * 3)
        same_program = said(IMU, "ERROR", "Transform from lidar_link to base_link not found yet: no such frame")
        about_ros = f"[{IMU}-3] [WARN] [1798220943.5] [rcl.logging_rosout]: Publisher already registered for node name: '{IMU}'."
        self.assertEqual(self.kinds(same_program, about_ros), ["other"] * 2)

    def test_the_rest_is_no_problem(self):
        self.assertEqual(self.kinds(SCAN, said(IMU, "INFO", "Optimization result key=12: vel=[3.5, 0.4, -0.05]"), "=> Playing dataset: /a at 0.4x speed",
                                    f"[{MAPPING}-6] Saving map to pcd files ...", ""), [None] * 5)

    def test_an_exception_is_one_problem_of_several_lines(self):
        """Lines of other programs can come in between."""
        sorter = Sorter()
        lines = [EXCEPTION[0], SCAN, *EXCEPTION[1:], said(IMU, "INFO", "Optimization result key=1"), f"[{IMU}-3] text"]
        self.assertEqual([sorter.sort(line) for line in lines],
                         [("imu", True), (None, False), ("imu", False), ("imu", False), ("imu", False), (None, False), (None, False)])


def display():
    try:
        tk.Tk().destroy()
        return True
    except tk.TclError:
        return False


@unittest.skipUnless(display(), "no display")
class ViewTest(unittest.TestCase):
    def setUp(self):
        self.root = tk.Tk()
        self.addCleanup(self.root.destroy)
        self.view = LogView(self.root, height=10)

    def shown(self):
        return self.view.text.get("1.0", "end-1c").splitlines()

    def add(self, *lines):
        for line in lines:
            self.view.add(line)

    def test_shows_everything_at_first(self):
        self.add(SCAN, RESET, NO_IMU)
        self.assertEqual(self.shown(), [SCAN, RESET, NO_IMU])

    def test_filters_can_be_combined(self):
        self.add(SCAN, RESET, LOOP, NO_IMU, *EXCEPTION)
        self.view.checks["imu"].invoke()
        self.assertEqual(self.shown(), [RESET, *EXCEPTION])
        self.view.checks["missing"].invoke()
        self.assertEqual(self.shown(), [RESET, NO_IMU, *EXCEPTION])
        self.view.checks["imu"].invoke()
        self.add(SCAN, RESET, NO_IMU)
        self.assertEqual(self.shown(), [NO_IMU, NO_IMU])
        self.view.checks["missing"].invoke()
        self.assertEqual(self.shown()[-3:], [SCAN, RESET, NO_IMU])

    def test_counts_problems_and_not_lines(self):
        self.add(SCAN, RESET, NO_IMU, *EXCEPTION)
        self.assertEqual([c["text"] for c in self.view.checks.values()], ["IMU preintegration (2)", "Missing data (1)", "Other problems (0)"])
        self.view.restart()
        self.assertEqual([c["text"] for c in self.view.checks.values()], ["IMU preintegration (0)", "Missing data (0)", "Other problems (0)"])
        self.assertIn(RESET, self.shown(), "the log itself stays")

    def test_problems_are_kept_when_older_lines_go(self):
        """A long run writes thousands of lines after a problem."""
        self.add(RESET, *[SCAN] * (KEEP + 10))
        self.assertEqual(len(self.shown()), KEEP)
        self.assertNotIn(RESET, self.shown())
        self.view.checks["imu"].invoke()
        self.assertEqual(self.shown(), [RESET])


if __name__ == "__main__":
    unittest.main()
