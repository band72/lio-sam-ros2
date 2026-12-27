"""The Ouster Sensor window of LIO-SAM Studio: connects to an older Ouster and shows whether its data arrives."""
import queue
import threading
import tkinter as tk
from tkinter import messagebox, simpledialog, ttk

import studio_style

from ..params import profiles
from . import driver
from .sensor import SensorError, ask

QUIET = 6  # seconds without any data until the firewall is suspected
LINES = 3000


class OusterWindow:
    """record(lidar topic, IMU topic) opens the recorder; the IMU topic is None if a separate IMU is used."""

    def __init__(self, root, record):
        self.root, self.record = root, record
        root.title("Ouster Sensor")
        root.geometry("760x560")
        studio_style.apply(root)
        root.configure(padx=10, pady=10)
        self.sensor = None      # what the sensor said, once it answered
        self.driver = self.rates = None
        self.firewall = ""
        self.quiet = 0          # seconds without data
        self.attempt = 0        # goes up with each Connect and Disconnect: what an older one still reports is ignored
        self.events = queue.Queue()  # (attempt, function, arguments) from other threads: Tk may only be used from this one
        self._build()
        self._show()
        self._handle_events()
        root.bind("<Destroy>", lambda e: root.after_cancel(self.timer) if e.widget is root else None)

    def _build(self):
        box = tk.LabelFrame(self.root, text="Sensor", padx=10, pady=8)
        box.pack(fill=tk.X)
        box.columnconfigure(1, weight=1)
        tk.Label(box, text="Serial number, name or address:").grid(row=0, column=0, sticky="w")
        self.sensor_var = tk.StringVar(self.root, driver.last_sensor())
        field = tk.Entry(box, textvariable=self.sensor_var)
        field.grid(row=0, column=1, sticky="ew", padx=6)
        field.bind("<Return>", lambda _: self.btn_connect.invoke())
        self.clock_var = tk.BooleanVar(self.root, False)
        self.clock = tk.Checkbutton(box, text="I use a separate IMU: stamp the scans with this computer's clock", variable=self.clock_var)
        self.clock.grid(row=1, column=0, columnspan=2, sticky="w", pady=(6, 0))

        buttons = tk.Frame(self.root, pady=10)
        buttons.pack(fill=tk.X)
        self.btn_connect = ttk.Button(buttons, text="Connect", style="Primary.TButton", command=self.connect)
        self.btn_disconnect = ttk.Button(buttons, text="Disconnect", command=self.disconnect)
        self.btn_record = ttk.Button(buttons, text="Record…", command=self._record)
        self.btn_profile = ttk.Button(buttons, text="Add as lidar profile…", command=self.add_profile)
        for button in (self.btn_connect, self.btn_disconnect, self.btn_record, self.btn_profile):
            button.pack(side=tk.LEFT, padx=(0, 8))

        self.about = tk.Label(self.root, anchor="w", justify=tk.LEFT, font=("TkDefaultFont", 11, "bold"),
                              text="Plug in the sensor, switch it on, and give it a minute to start.")
        self.data = tk.Label(self.root, anchor="w", justify=tk.LEFT)
        for label in (self.about, self.data):
            label.pack(fill=tk.X, pady=(0, 4))
            label.bind("<Configure>", lambda e: e.widget.configure(wraplength=max(200, e.width - 4)))
        self.console = studio_style.console(self.root, height=12)
        self.console.pack(fill=tk.BOTH, expand=True, pady=(4, 0))

    # Buttons

    def connect(self):
        self.attempt += 1
        attempt, name = self.attempt, self.sensor_var.get()
        self.sensor, self.quiet = None, 0
        self.about.configure(text="Looking for the sensor…")
        self.data.configure(text="")
        self._show(looking=True)

        def look():
            try:
                sensor = ask(name)
                self.events.put((attempt, self._found, (sensor, driver.ports_free(), driver.firewall_command(sensor.host))))
            except SensorError as e:
                self.events.put((attempt, self._not_found, (str(e),)))
        threading.Thread(target=look, daemon=True).start()

    def disconnect(self):
        self.attempt += 1
        for program in (self.driver, self.rates):
            if program:
                program.stop()
        self.driver = self.rates = None
        self.data.configure(text="")
        if not self.sensor:
            self.about.configure(text="")
        self._show()

    def busy(self):
        return self.driver is not None

    def add_profile(self):
        """Offers this lidar in the Settings tab, under a name of the user's choice."""
        name = simpledialog.askstring("Add a lidar profile", "Name for this lidar in the Settings tab:", parent=self.root,
                                      initialvalue=f"{self.sensor.model} {self.sensor.mode}")
        if name is None:
            return
        name = name.strip()
        if name in profiles.load() and not messagebox.askyesno("Add a lidar profile", f"{name} exists already. Replace it?",
                                                               parent=self.root):
            return
        try:
            profiles.add(name, self.sensor.profile())
        except (OSError, ValueError) as e:
            messagebox.showerror("Add a lidar profile", str(e), parent=self.root)
            return
        self.log(f"=> Added the lidar profile {name}. In Survey Processing, choose it under Settings, Model.")

    def _record(self):
        self.record(driver.CLOUD, None if self.clock_var.get() else driver.IMU)

    # What happens

    def _not_found(self, why):
        self.about.configure(text=why)
        self._show()

    def _found(self, sensor, ports_free, firewall):
        self.sensor, self.firewall = sensor, firewall
        self.about.configure(text=sensor.describe())
        if not ports_free:
            self.data.configure(text="Another program already receives data from a sensor, and the two would each get only a part. "
                                     "Close it, then connect again.")
            self.log("=> If it is a driver that was started in a terminal, this stops it:\npkill -f ouster_ros/os_driver")
            self._show()
            return
        attempt = self.attempt
        try:
            command = driver.command(driver.write_settings(sensor.host, self.clock_var.get()))
            self.driver = driver.Program(command, lambda text: self.events.put((attempt, self.log, (text,))),
                                         lambda: self.events.put((attempt, self._driver_ended, ())))
            self.rates = driver.Program(driver.RATES, lambda text: self.events.put((attempt, self._rates_line, (text,))), lambda: None)
        except (driver.DriverMissing, OSError) as e:
            self.disconnect()
            self.data.configure(text="The driver cannot be started. The log below says why.")
            self.log(str(e))
            return
        self.data.configure(text="Starting the driver…")
        self._show()

    def _driver_ended(self):
        self.disconnect()
        self.data.configure(text="The driver stopped by itself. The log below says why.")

    def _rates_line(self, text):
        counts = text.split()
        if len(counts) == 2 and all(c.isdigit() for c in counts):
            self.arrived(*map(int, counts))
        else:  # an error message
            self.log(text)

    def arrived(self, scans, imu):
        """Called every second with how much came in."""
        if scans or imu:
            self.quiet = 0
            parts = [f"{scans} scans" if scans else "", f"{imu} IMU messages" if imu else ""]
            missing = "" if scans and imu else ", but no IMU data" if scans else ", but no scans"
            self.data.configure(text=f"Receiving {' and '.join(p for p in parts if p)} a second{missing}.")
            self.btn_record.configure(state=tk.NORMAL if scans else tk.DISABLED)
            return
        self.quiet += 1
        if self.quiet == QUIET:
            self.btn_record.configure(state=tk.DISABLED)
            self.data.configure(text="The sensor answers, but no data arrives. This computer's firewall may keep it out. "
                                     "The log below has the command that lets it in.")
            self.log(f"=> To let the sensor's data in, run in a terminal:\n{self.firewall}")

    def log(self, text):
        self.console.insert(tk.END, text + "\n")
        lines = int(self.console.index("end-1c").split(".")[0])
        if lines > LINES:
            self.console.delete("1.0", f"{lines - LINES}.0")
        self.console.see(tk.END)

    def _show(self, looking=False):
        """Which buttons can be used."""
        def state(can):
            return tk.NORMAL if can else tk.DISABLED
        free = not looking and not self.busy()
        self.btn_connect.configure(state=state(free))
        self.clock.configure(state=state(free))
        self.btn_disconnect.configure(state=state(not free))
        self.btn_record.configure(state=tk.DISABLED)  # until scans arrive
        self.btn_profile.configure(state=state(self.sensor))

    def _handle_events(self):
        self.timer = self.root.after(50, self._handle_events)
        while not self.events.empty():
            attempt, function, arguments = self.events.get()
            if attempt == self.attempt:
                function(*arguments)
