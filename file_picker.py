"""Pick a recording or a folder. Unlike Tk's own dialogs it shows every file's type and size, marks the
folders that are ROS 2 recordings, and shows the files inside while a folder is being chosen."""
import json
import os
import time
import tkinter as tk
from tkinter import messagebox, simpledialog, ttk

ROS1, ROS2 = (".bag",), (".mcap", ".db3")
KINDS = {".bag": "ROS 1 recording", ".mcap": "ROS 2 recording", ".db3": "ROS 2 recording"}
RECORDINGS = ("Recordings (.bag, .mcap, .db3)", ROS1 + ROS2)
ROS1_ONLY = ("ROS 1 recordings (.bag)", ROS1)
ROS2_ONLY = ("ROS 2 recordings (.mcap, .db3)", ROS2)
ALL = ("All files", None)
STATE = os.path.join(os.environ.get("XDG_CONFIG_HOME") or os.path.expanduser("~/.config"), "lio-sam-studio", "folders.json")


def extension(name):
    return os.path.splitext(name)[1].lower()


def is_bag_folder(path):
    return os.path.isfile(os.path.join(path, "metadata.yaml"))


def size_text(n):
    for unit in ("B", "KB", "MB", "GB"):
        if n < 1000 or unit == "GB":
            return f"{n:.0f} {unit}" if unit in ("B", "KB") else f"{n:.1f} {unit}"
        n /= 1000


def list_folder(path, extensions=None, hidden=False):
    """The entries as dicts, folders first. extensions=None lists every file. Raises OSError."""
    entries = []
    with os.scandir(path) as found:
        for e in found:
            if e.name.startswith(".") and not hidden:
                continue
            try:
                folder, stat = e.is_dir(), e.stat()
            except OSError:  # a broken link, or a disk that went away
                continue
            if folder:
                bag = is_bag_folder(e.path)
                kind = "ROS 2 recording folder" if bag else "Folder"
            else:
                ext, bag = extension(e.name), False
                if extensions is not None and ext not in extensions:
                    continue
                kind = f"{ext} – {KINDS[ext]}" if ext in KINDS else ext or "File"
            entries.append({"name": e.name, "path": e.path, "folder": folder, "bag": bag, "kind": kind,
                            "size": None if folder else stat.st_size, "time": stat.st_mtime})
    return sorted(entries, key=lambda e: (not e["folder"], e["name"].lower()))


def advice(path):
    """(can be used, what to tell the user) for a recording."""
    if os.path.isdir(path):
        return (True, "ROS 2 recording folder: plays everything in it.") if is_bag_folder(path) else (False, "")
    ext = extension(path)
    if ext not in KINDS:
        return False, "Not a recording. Choose a .bag, .mcap or .db3 file, or a ROS 2 recording folder."
    if not os.path.isfile(path):
        return False, "This file does not exist."
    if os.path.getsize(path) == 0:
        return False, "This file is empty."
    if ext in ROS1:
        return True, "ROS 1 recording: it is converted to ROS 2 first."
    folder = os.path.dirname(path)
    parts = [e for e in list_folder(folder, (ext,)) if not e["folder"] and e["size"]]
    if is_bag_folder(folder) and len(parts) > 1:
        return True, f"One of {len(parts)} parts. To play them all, go up and choose the folder."
    return True, "ROS 2 recording."


def last_folder(purpose, default):
    try:
        with open(STATE) as f:
            path = json.load(f)[purpose]
        if os.path.isdir(path):
            return path
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return default if os.path.isdir(default) else os.path.expanduser("~")


def remember_folder(purpose, path):
    try:
        with open(STATE) as f:
            saved = json.load(f)
    except (OSError, ValueError):
        saved = {}
    saved = saved if isinstance(saved, dict) else {}
    saved[purpose] = path
    try:
        os.makedirs(os.path.dirname(STATE), exist_ok=True)
        with open(STATE, "w") as f:
            json.dump(saved, f, indent=1)
    except OSError:
        pass  # only a convenience


class Picker(tk.Toplevel):
    """choose='recording' returns a file or a ROS 2 recording folder; choose='folder' returns any folder."""

    def __init__(self, parent, title, folder, choose="recording", filters=(RECORDINGS, ROS1_ONLY, ROS2_ONLY, ALL), places=()):
        super().__init__(parent)
        self.title(title)
        self.geometry("900x560")
        self.minsize(640, 360)
        self.transient(parent)
        self.choose, self.filters, self.result = choose, dict(filters), None
        self.entries, self.sort_by, self.descending = {}, "name", False

        top = ttk.Frame(self, padding=(8, 8, 8, 4))
        top.pack(fill=tk.X)
        ttk.Button(top, text="Up", command=lambda: self.go(os.path.dirname(self.folder))).pack(side=tk.LEFT)
        for label, path in (("Home", os.path.expanduser("~")), *places):
            if os.path.isdir(path):
                ttk.Button(top, text=label, command=lambda p=path: self.go(p)).pack(side=tk.LEFT, padx=(4, 0))
        self.path_var = tk.StringVar()
        path_entry = ttk.Entry(top, textvariable=self.path_var)
        path_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(8, 0))
        path_entry.bind("<Return>", self.typed)

        # The bottom rows are packed before the list, so a small window shrinks the list and not the buttons.
        buttons = ttk.Frame(self, padding=(8, 0, 8, 8))
        buttons.pack(side=tk.BOTTOM, fill=tk.X)
        self.info = ttk.Label(self, padding=(10, 4))
        self.info.pack(side=tk.BOTTOM, fill=tk.X)
        self.filter_var = tk.StringVar(value=next(iter(self.filters)))
        ttk.Label(buttons, text="Show:").pack(side=tk.LEFT)
        show = ttk.Combobox(buttons, textvariable=self.filter_var, values=list(self.filters), state="readonly", width=32)
        show.pack(side=tk.LEFT, padx=4)
        show.bind("<<ComboboxSelected>>", lambda _e: self.refresh())
        self.hidden_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(buttons, text="Hidden files", variable=self.hidden_var, command=self.refresh).pack(side=tk.LEFT, padx=6)
        self.ok = ttk.Button(buttons, text="Choose this folder" if choose == "folder" else "Open", style="Primary.TButton", command=self.accept)
        self.ok.pack(side=tk.RIGHT)
        ttk.Button(buttons, text="Cancel", command=self.destroy).pack(side=tk.RIGHT, padx=6)
        if choose == "folder":
            ttk.Button(buttons, text="New folder…", command=self.new_folder).pack(side=tk.RIGHT)

        middle = ttk.Frame(self, padding=(8, 0))
        middle.pack(fill=tk.BOTH, expand=True)
        self.tree = ttk.Treeview(middle, columns=("kind", "size", "time"), selectmode="browse")
        bar = ttk.Scrollbar(middle, command=self.tree.yview)
        self.tree.configure(yscrollcommand=bar.set)
        bar.pack(side=tk.RIGHT, fill=tk.Y)
        self.tree.pack(fill=tk.BOTH, expand=True)
        for column, key, text, width in (("#0", "name", "Name", 400), ("kind", "kind", "Type", 200),
                                         ("size", "size", "Size", 90), ("time", "time", "Changed", 140)):
            self.tree.heading(column, text=text, anchor="w", command=lambda k=key: self.sort(k))
            self.tree.column(column, width=width, stretch=column == "#0", anchor="e" if column == "size" else "w")
        self.tree.tag_configure("recording", foreground="#1b5e20")
        self.tree.tag_configure("unusable", foreground="#8a8a8a")
        self.tree.bind("<<TreeviewSelect>>", lambda _e: self.update_state())
        self.tree.bind("<Double-1>", self.double_click)
        self.tree.bind("<Return>", lambda _e: self.open_selected())
        self.tree.bind("<BackSpace>", lambda _e: self.go(os.path.dirname(self.folder)))
        self.bind("<Escape>", lambda _e: self.destroy())

        self.folder = os.path.expanduser("~")
        self.go(folder)
        self.tree.focus_set()

    def go(self, folder):
        folder = os.path.abspath(os.path.expanduser(folder))
        try:
            os.listdir(folder)
        except OSError as e:
            messagebox.showerror("Cannot open the folder", f"{folder}\n\n{e.strerror}", parent=self)
            self.path_var.set(self.folder)
            return
        self.folder = folder
        self.path_var.set(folder)
        self.refresh()

    def refresh(self):
        try:
            entries = list_folder(self.folder, self.filters[self.filter_var.get()], self.hidden_var.get())
        except OSError as e:
            entries = []
            messagebox.showerror("Cannot open the folder", f"{self.folder}\n\n{e.strerror}", parent=self)
        value = {"name": lambda e: e["name"].lower(), "kind": lambda e: e["kind"],
                 "size": lambda e: e["size"] or 0, "time": lambda e: e["time"]}[self.sort_by]
        entries.sort(key=value, reverse=self.descending)
        entries.sort(key=lambda e: not e["folder"])  # keeps the order within folders and within files
        self.tree.delete(*self.tree.get_children())
        self.entries = {}
        for e in entries:
            recording = e["bag"] or (not e["folder"] and extension(e["name"]) in KINDS and e["size"])
            tag = "recording" if recording else "" if e["folder"] else "unusable"
            item = self.tree.insert("", tk.END, text=("📁 " if e["folder"] else "    ") + e["name"], tags=(tag,), values=(
                e["kind"], "" if e["folder"] else size_text(e["size"]) if e["size"] else "empty",
                time.strftime("%Y-%m-%d %H:%M", time.localtime(e["time"]))))
            self.entries[item] = e
        self.update_state()

    def sort(self, key):
        self.descending = key == self.sort_by and not self.descending
        self.sort_by = key
        self.refresh()

    def selected(self):
        chosen = self.tree.selection()
        return self.entries.get(chosen[0]) if chosen else None

    def target(self):
        """(what the button would return or None, what to tell the user)."""
        e = self.selected()
        if self.choose == "folder":
            path = e["path"] if e and e["folder"] else self.folder
            return path, f"Folder: {path}"
        path = e["path"] if e else self.folder
        usable, text = advice(path)
        if text:
            return (path if usable else None), text
        if e:
            return None, "Folder. Open it to look inside."
        if not any(not x["folder"] or x["bag"] for x in self.entries.values()):
            return None, "No recordings here. Open a folder, or change Show."
        return None, "Choose a recording."

    def update_state(self):
        path, text = self.target()
        e = self.selected()
        self.info.config(text=text)
        self.ok.state(["!disabled" if path or (e and e["folder"]) else "disabled"])

    def double_click(self, event):
        if self.tree.identify_row(event.y):  # not the headings
            self.open_selected()

    def open_selected(self):
        e = self.selected()
        if e and e["folder"]:
            self.go(e["path"])
        elif self.choose == "recording":
            self.accept()

    def typed(self, _event):
        path = os.path.abspath(os.path.expanduser(self.path_var.get().strip()))
        if self.choose == "recording" and os.path.isfile(path):
            usable, text = advice(path)
            if usable:
                self.finish(path)
            else:
                self.info.config(text=text)
        else:
            self.go(path)

    def accept(self):
        path, _ = self.target()
        e = self.selected()
        if path:
            self.finish(path)
        elif e and e["folder"]:
            self.go(e["path"])

    def finish(self, path):
        self.result = path
        self.destroy()

    def new_folder(self):
        name = simpledialog.askstring("New folder", "Name:", parent=self)
        if not name or not name.strip():
            return
        path = os.path.join(self.folder, name.strip())
        try:
            os.mkdir(path)
        except OSError as e:
            messagebox.showerror("Cannot make the folder", f"{path}\n\n{e.strerror}", parent=self)
            return
        self.go(path)


def _run(parent, purpose, title, default, **options):
    picker = Picker(parent, title, last_folder(purpose, default), **options)
    picker.wait_visibility()
    picker.grab_set()
    parent.wait_window(picker)
    if picker.result:
        remember_folder(purpose, picker.folder)
    return picker.result


def pick_recording(parent, default, title="Choose a recording", filters=(RECORDINGS, ROS1_ONLY, ROS2_ONLY, ALL), places=()):
    return _run(parent, "recording", title, default, filters=filters, places=places)


def pick_folder(parent, purpose, default, title="Choose a folder", places=()):
    return _run(parent, purpose, title, default, choose="folder", filters=(ALL, RECORDINGS), places=places)
