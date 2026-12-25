#!/usr/bin/env python3
"""Run with: python3 tests/test_file_picker.py. The window tests need a display and are skipped without one."""
import os
import sys
import tempfile
import tkinter as tk
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import file_picker as fp  # noqa: E402


class PickerTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = self.tmp.name
        fp.STATE = os.path.join(self.dir, ".state", "folders.json")
        for name, size in (("a.bag", 5), ("B.MCAP", 2_500_000), ("empty.db3", 0), ("notes.txt", 3), (".hidden.bag", 1)):
            self.write(name, size)
        os.mkdir(self.path("plain"))
        for name in ("metadata.yaml", "s_0.mcap", "s_1.mcap"):
            self.write(os.path.join("split", name), 4)

    def tearDown(self):
        self.tmp.cleanup()

    def path(self, *names):
        return os.path.join(self.dir, *names)

    def write(self, name, size):
        os.makedirs(os.path.dirname(self.path(name)), exist_ok=True)
        with open(self.path(name), "wb") as f:
            f.write(b"x" * size)

    def names(self, *args, **kwargs):
        return [e["name"] for e in fp.list_folder(self.dir, *args, **kwargs)]

    def test_lists_recordings_and_folders(self):
        self.assertEqual(self.names(fp.RECORDINGS[1]), ["plain", "split", "a.bag", "B.MCAP", "empty.db3"])
        self.assertEqual(self.names(), ["plain", "split", "a.bag", "B.MCAP", "empty.db3", "notes.txt"])
        self.assertIn(".hidden.bag", self.names(hidden=True))
        kinds = {e["name"]: e["kind"] for e in fp.list_folder(self.dir)}
        self.assertEqual(kinds["a.bag"], ".bag – ROS 1 recording")
        self.assertEqual(kinds["B.MCAP"], ".mcap – ROS 2 recording")
        self.assertEqual(kinds["split"], "ROS 2 recording folder")
        self.assertEqual(kinds["notes.txt"], ".txt")

    def test_broken_link_is_left_out(self):
        os.symlink(self.path("gone"), self.path("link.bag"))
        self.assertNotIn("link.bag", self.names())

    def test_advice(self):
        for name, usable, word in (("a.bag", True, "converted"), ("B.MCAP", True, "ROS 2"), ("empty.db3", False, "empty"),
                                   ("notes.txt", False, "Not a recording"), ("split", True, "everything"), ("plain", False, ""),
                                   ("split/s_0.mcap", True, "One of 2"), ("gone.bag", False, "not exist")):
            ok, text = fp.advice(self.path(name))
            self.assertEqual(ok, usable, name)
            self.assertIn(word, text)

    def test_sizes(self):
        self.assertEqual([fp.size_text(n) for n in (0, 999, 1000, 2_500_000, 27_176_333_377)],
                         ["0 B", "999 B", "1 KB", "2.5 MB", "27.2 GB"])

    def test_remembers_the_folder(self):
        self.assertEqual(fp.last_folder("recording", self.dir), self.dir)
        fp.remember_folder("recording", self.path("plain"))
        fp.remember_folder("output", self.path("split"))
        self.assertEqual(fp.last_folder("recording", self.dir), self.path("plain"))
        os.rmdir(self.path("plain"))
        self.assertEqual(fp.last_folder("recording", self.dir), self.dir)
        with open(fp.STATE, "w") as f:
            f.write("[1")
        self.assertEqual(fp.last_folder("output", self.dir), self.dir)

    def window(self, **options):
        try:
            root = tk.Tk()
        except tk.TclError as e:
            self.skipTest(str(e))
        self.addCleanup(root.destroy)
        return fp.Picker(root, "Test", self.dir, **options)

    def select(self, picker, name):
        picker.tree.selection_set(next(i for i, e in picker.entries.items() if e["name"] == name))
        picker.update()

    def test_window_picks_recordings(self):
        p = self.window()
        self.assertTrue(p.ok.instate(["disabled"]))
        self.select(p, "empty.db3")
        self.assertTrue(p.ok.instate(["disabled"]))
        self.select(p, "plain")
        p.accept()  # opens a plain folder
        self.assertEqual(p.folder, self.path("plain"))
        p.go(self.dir)
        self.select(p, "split")
        p.open_selected()  # a double click looks inside
        self.assertEqual(p.folder, self.path("split"))
        p.accept()  # and Open takes the folder itself
        self.assertEqual(p.result, self.path("split"))

    def test_window_picks_a_file(self):
        p = self.window()
        p.sort("size")
        p.sort("size")
        self.assertEqual([e["name"] for e in p.entries.values()][2:], ["B.MCAP", "a.bag", "empty.db3"])
        self.select(p, "a.bag")
        p.open_selected()
        self.assertEqual(p.result, self.path("a.bag"))

    def test_window_picks_a_folder(self):
        p = self.window(choose="folder", filters=(fp.ALL,))
        self.assertIn("notes.txt", [e["name"] for e in p.entries.values()])
        self.select(p, "notes.txt")
        self.assertEqual(p.target()[0], self.dir)  # a file stands for the folder it is in
        self.select(p, "plain")
        p.accept()
        self.assertEqual(p.result, self.path("plain"))


if __name__ == "__main__":
    unittest.main()
