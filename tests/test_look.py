"""Tests that every button in LIO-SAM Studio can be read and has the same calm look. Needs a display.

usage: python3 tests/test_look.py
"""
import colorsys
import os
import shutil
import sys
import tempfile
import tkinter as tk
import unittest
from pathlib import Path
from tkinter import ttk
from unittest import mock

REPO = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(REPO), str(REPO / "app")]
HOME = tempfile.mkdtemp()  # not the real one: the file picker keeps a note in it
unittest.addModuleCleanup(shutil.rmtree, HOME, ignore_errors=True)
with mock.patch.dict(os.environ, {"HOME": HOME}):
    import file_picker
    import lio_sam_gui
    import lio_sam_record_gui
    import lio_sam_studio

READABLE = 4.5  # contrast that WCAG 2 AA asks for text
STATES = {"normal": (), "under the mouse": ("active",), "pressed": ("active", "pressed"), "disabled": ("disabled",)}


def display():
    try:
        tk.Tk().destroy()
        return True
    except tk.TclError:
        return False


def everything(widget):
    yield widget
    for child in widget.winfo_children():
        yield from everything(child)


@unittest.skipUnless(display(), "no display")
class ButtonTest(unittest.TestCase):
    def setUp(self):
        mock.patch.dict(os.environ, {"HOME": HOME, "XDG_CONFIG_HOME": HOME}).start()
        mock.patch.object(lio_sam_record_gui.RecorderGUI, "refresh_topics").start()
        self.addCleanup(mock.patch.stopall)
        self.root = tk.Tk()
        self.addCleanup(self.root.destroy)
        hub = lio_sam_studio.StudioHub(self.root)
        hub.open_tool("survey", lio_sam_gui.LIOSAMApp)
        hub.open_tool("record", lio_sam_record_gui.RecorderGUI)
        hub.open_ouster()
        hub.open_micros()
        self.survey, self.recorder = hub.windows["survey"][1], hub.windows["record"][1]
        self.survey.edit_config()
        file_picker.Picker(self.root, "Choose", str(REPO), choose="folder")
        self.root.update_idletasks()
        self.buttons = [w for w in everything(self.root) if w.winfo_class() in ("Button", "TButton")]
        self.assertGreater(len(self.buttons), 15)

    def rgb(self, color):
        return tuple(v / 65535 for v in self.root.winfo_rgb(color))

    def contrast(self, a, b):
        def light(color):
            r, g, b = (v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4 for v in self.rgb(color))
            return 0.2126 * r + 0.7152 * g + 0.0722 * b
        high, low = sorted((light(a), light(b)), reverse=True)
        return (high + 0.05) / (low + 0.05)

    def colors(self, button, state):
        if isinstance(button, ttk.Button):
            look = ttk.Style(self.root)
            name = str(button["style"]) or "TButton"
            return look.lookup(name, "foreground", STATES[state]), look.lookup(name, "background", STATES[state])
        text = {"disabled": "disabledforeground", "normal": "foreground"}.get(state, "activeforeground")
        return button[text], button["background" if state in ("normal", "disabled") else "activebackground"]

    def test_text_can_be_read(self):
        for button in self.buttons:
            for state in STATES:
                with self.subTest(button=button["text"], state=state):
                    self.assertGreaterEqual(round(self.contrast(*self.colors(button, state)), 2), READABLE)

    def test_no_red_or_blue(self):
        for button in self.buttons:
            for state in STATES:
                hue, _, strong = colorsys.rgb_to_hls(*self.rgb(self.colors(button, state)[1]))
                with self.subTest(button=button["text"], state=state):
                    self.assertFalse(strong > 0.35 and (hue < 0.1 or 0.52 < hue), "a red or blue button")

    def test_words_only(self):
        """Pictures come out in their own colors, or as an empty box."""
        for button in self.buttons:
            with self.subTest(button=button["text"]):
                self.assertFalse([c for c in str(button["text"]) if ord(c) > 0x2190])

    def test_one_main_button_in_a_window(self):
        main = {}
        for button in self.buttons:
            if str(button.cget("style") if isinstance(button, ttk.Button) else "") == "Primary.TButton":
                main.setdefault(str(button.winfo_toplevel()), []).append(button["text"])
        survey = main.pop(str(self.survey.root))
        self.assertEqual(survey, ["Start SLAM", "Save"])  # one on each tab
        self.assertEqual(sorted(main.values()), [["Choose this folder"], ["Connect"], ["Connect"], ["Save"], ["Start Recording"]])

    def test_look_stays_the_same_while_recording(self):
        before = str(self.recorder.btn_record["style"]), str(self.recorder.btn_stop["style"])
        with mock.patch.object(lio_sam_record_gui.threading, "Thread"):
            self.recorder.start_recording()
        self.assertEqual((str(self.recorder.btn_record["state"]), str(self.recorder.btn_stop["state"])), ("disabled", "normal"))
        self.recorder.reset_buttons()
        self.assertEqual((str(self.recorder.btn_record["state"]), str(self.recorder.btn_stop["state"])), ("normal", "disabled"))
        self.assertEqual((str(self.recorder.btn_record["style"]), str(self.recorder.btn_stop["style"])), before)


if __name__ == "__main__":
    unittest.main()
