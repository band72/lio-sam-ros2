"""LIO-SAM Studio's log, which can be narrowed down to the lines that tell of a problem.

LIO-SAM writes several lines for every scan, so a problem is out of sight within a second. See tests/test_log_filter.py.
"""
import re
import tkinter as tk
from collections import deque

import studio_style

KINDS = {"imu": "IMU preintegration", "missing": "Missing data", "other": "Other problems"}
KEEP = 3000  # lines on the screen: more make the window slow

# [program-number] [LEVEL] [time] [program]: text. ros2 launch adds the first part, and leaves out the time in its own lines.
LINE = re.compile(r"(?:\[([^\]]+-\d+)\] ?)?(?:\[([A-Z]+)\] (?:\[[\d.]+\] )?\[([^\]]+)\]: )?(.*)", re.DOTALL)
MISSING = re.compile(r"Waiting for IMU data|Missing (IMU|lidar) data|(timestamp|ring channel) not available|published best effort")


class Sorter:
    def __init__(self):
        self.unfinished = {}  # program: kind of its error message that goes on in the next lines

    def sort(self, line):
        """The kind of problem that a line tells of, or None; and whether it is a new one."""
        program, level, source, text = LINE.match(line).groups()
        if program and not level:
            return self.unfinished.get(program), False
        kind = None
        if MISSING.search(text):
            kind = "missing"
        elif level in ("WARN", "ERROR", "FATAL"):
            preintegration = "imupreintegration" in source.replace("_", "").lower() and not text.startswith("Transform from")
            kind = "imu" if preintegration else "other"
        elif not level and re.match(r"=> .*(ERROR|FAILED|Could not)", text):  # from Studio itself
            kind = "other"
        if program:
            self.unfinished[program] = kind if "exception" in text else None
        return kind, kind is not None


class LogView(tk.Frame):
    def __init__(self, parent, height):
        super().__init__(parent)
        bar = tk.Frame(self)
        bar.pack(fill=tk.X)
        tk.Label(bar, text="Show only:").pack(side=tk.LEFT)
        self.chosen = {kind: tk.BooleanVar(self, False) for kind in KINDS}
        self.checks = {kind: tk.Checkbutton(bar, variable=self.chosen[kind], command=self.refresh) for kind in KINDS}
        for check in self.checks.values():
            check.pack(side=tk.LEFT, padx=(8, 0))
        self.text = studio_style.console(self, height)
        self.text.pack(fill=tk.BOTH, expand=True, pady=(4, 0))
        self.sorter = Sorter()
        self.lines, self.problems = deque(maxlen=KEEP), deque(maxlen=KEEP)
        self.restart()

    def restart(self):
        """Counts from 0 again, for a new run."""
        self.counts = dict.fromkeys(KINDS, 0)
        self.show_counts()

    def show_counts(self):
        for kind, name in KINDS.items():
            self.checks[kind].configure(text=f"{name} ({self.counts[kind]})")

    def wanted(self):
        return {kind for kind, chosen in self.chosen.items() if chosen.get()}

    def add(self, line):
        kind, new = self.sorter.sort(line)
        self.lines.append(line)
        if kind:
            self.problems.append((kind, line))
        if new:
            self.counts[kind] += 1
            self.show_counts()
        wanted = self.wanted()
        if not wanted or kind in wanted:
            self.write(line + "\n")

    def refresh(self):
        wanted = self.wanted()
        lines = [line for kind, line in self.problems if kind in wanted] if wanted else self.lines
        self.text.delete("1.0", tk.END)
        self.write("".join(line + "\n" for line in lines))

    def write(self, text):
        self.text.insert(tk.END, text)
        extra = int(self.text.index("end-1c").split(".")[0]) - 1 - KEEP
        if extra > 0:
            self.text.delete("1.0", f"{extra + 1}.0")
        self.text.see(tk.END)
