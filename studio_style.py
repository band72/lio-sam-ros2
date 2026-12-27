"""The look of LIO-SAM Studio's windows: calm greys, and one dark green button for the main action of a window.

Buttons are ttk.Button; the main one has style="Primary.TButton". tests/test_look.py checks that all of them can be read.
"""
import tkinter as tk
from tkinter import ttk

WINDOW, FIELD, INK, LINE = "#f3f5f6", "#ffffff", "#1f2933", "#b4bdc5"
HOVER, PRESSED, OFF, OFF_INK = "#e6ebee", "#d6dde2", "#e9edef", "#5b6670"
MAIN, MAIN_HOVER, MAIN_PRESSED, CHOSEN = "#00695c", "#00574c", "#00463d", "#cfe5e1"
CONSOLE, CONSOLE_INK = "#1e2329", "#e8eaed"


def apply(window):
    """Call before the widgets of `window` are made. The first window decides for all others of the app."""
    window.configure(background=WINDOW)
    for kind in ("Toplevel", "Frame", "Label", "Labelframe", "Checkbutton", "Canvas"):
        window.option_add(f"*{kind}.background", WINDOW)
    for kind in ("Label", "Labelframe", "Checkbutton", "Entry", "Text"):
        window.option_add(f"*{kind}.foreground", INK)
    window.option_add("*Checkbutton.activeBackground", WINDOW)
    window.option_add("*Checkbutton.highlightThickness", 0)
    for option, color in (("background", FIELD), ("foreground", INK), ("selectBackground", CHOSEN), ("selectForeground", INK)):
        window.option_add(f"*TCombobox*Listbox.{option}", color)

    look = ttk.Style(window)
    look.theme_use("clam")
    look.configure(".", background=WINDOW, foreground=INK, bordercolor=LINE, lightcolor=WINDOW, darkcolor=WINDOW, troughcolor=OFF,
                   fieldbackground=FIELD, focuscolor=MAIN)
    look.configure("TButton", background=FIELD, lightcolor=FIELD, darkcolor=FIELD, padding=(12, 5), width=0)
    look.configure("Primary.TButton", background=MAIN, foreground="#ffffff", bordercolor=MAIN, focuscolor="#ffffff")
    for name, hover, pressed in (("TButton", HOVER, PRESSED), ("Primary.TButton", MAIN_HOVER, MAIN_PRESSED)):
        surface = [("disabled", OFF), ("pressed", pressed), ("active", hover)]
        if name == "Primary.TButton":
            surface.append(("!disabled", MAIN))
        look.map(name, background=surface, lightcolor=surface, darkcolor=surface, foreground=[("disabled", OFF_INK)],
                 bordercolor=[("disabled", OFF)])
    look.configure("TCombobox", background=FIELD, arrowcolor=INK, padding=3)
    look.map("TCombobox", fieldbackground=[("readonly", FIELD)], selectbackground=[("readonly", FIELD)],
             selectforeground=[("readonly", INK)], background=[("active", HOVER)])
    look.configure("TNotebook", tabmargins=(8, 6, 8, 0))
    look.configure("TNotebook.Tab", background=OFF, foreground=OFF_INK, padding=(14, 6))
    look.map("TNotebook.Tab", background=[("selected", WINDOW)], foreground=[("selected", INK)], padding=[("selected", (14, 6))])
    look.configure("Treeview", background=FIELD, rowheight=max(24, _row_height(window)))
    look.map("Treeview", background=[("selected", CHOSEN)], foreground=[("selected", INK)])
    look.configure("Treeview.Heading", background=OFF, padding=(6, 4))
    look.map("Treeview.Heading", background=[("active", HOVER)])


def _row_height(window):
    """Height of a row of text, with some air."""
    return int(window.tk.call("font", "metrics", "TkDefaultFont", "-linespace")) + 6


def console(parent, height):
    """Where the output of programs is shown."""
    return tk.Text(parent, height=height, background=CONSOLE, foreground=CONSOLE_INK, insertbackground=CONSOLE_INK,
                   font="TkFixedFont", padx=10, pady=8, relief=tk.FLAT, highlightthickness=0)
