"""What the windows for sensors share: a report of what happens, and a way for other threads to add to it."""
import queue
import tkinter as tk

import studio_style

LINES = 3000


class SensorWindow:
    """The plugin's window adds its own fields, busy() and disconnect()."""

    def __init__(self, root, title, size):
        self.root = root
        root.title(title)
        root.geometry(size)
        studio_style.apply(root)
        root.configure(padx=10, pady=10)
        self.attempt = 0             # goes up with each Connect and Disconnect: what an older one still reports is ignored
        self.events = queue.Queue()  # (attempt, function, arguments) from other threads: Tk may only be used from this one
        self._handle_events()
        root.bind("<Destroy>", lambda e: root.after_cancel(self.timer) if e.widget is root else None)

    def build_report(self, start):
        """Below the plugin's own fields: what the sensor is, what arrives from it, and the log."""
        self.root.update_idletasks()
        self.root.minsize(self.root.winfo_reqwidth(), 1)  # the fields need more room where letters are wider
        self.about = tk.Label(self.root, anchor="w", justify=tk.LEFT, font=("TkDefaultFont", 11, "bold"), text=start)
        self.data = tk.Label(self.root, anchor="w", justify=tk.LEFT)
        for label in (self.about, self.data):
            label.pack(fill=tk.X, pady=(0, 4))
            label.bind("<Configure>", lambda e: e.widget.configure(wraplength=max(200, e.width - 4)))
        self.console = studio_style.console(self.root, height=12)
        self.console.configure(width=1)  # as wide as the window: it asks for 80 letters otherwise
        self.console.pack(fill=tk.BOTH, expand=True, pady=(4, 0))

    def poster(self):
        """post(function, *arguments), for other threads: calls it here, unless Connect or Disconnect was clicked in the meantime."""
        attempt = self.attempt
        return lambda function, *arguments: self.events.put((attempt, function, arguments))

    def log(self, text):
        self.console.insert(tk.END, text + "\n")
        lines = int(self.console.index("end-1c").split(".")[0])
        if lines > LINES:
            self.console.delete("1.0", f"{lines - LINES}.0")
        self.console.see(tk.END)

    def _handle_events(self):
        self.timer = self.root.after(50, self._handle_events)
        while not self.events.empty():
            attempt, function, arguments = self.events.get()
            if attempt == self.attempt:
                function(*arguments)
