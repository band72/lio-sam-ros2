"""The MicroStrain IMU window of LIO-SAM Studio: connects a GQ7 or GX5-25 and shows what arrives from it."""
import json
import threading
import tkinter as tk
from tkinter import ttk

from ..programs import Program
from ..sensor_window import SensorWindow
from . import driver
from .sensor import SensorError, find

KINDS = {"GQ7": "3DM-GQ7 (IMU and position)", "GX5": "3DM-GX5-25 (IMU)"}
FIELDS = (("host", "Server:"), ("port", "Port:"), ("mountpoint", "Mountpoint:"), ("username", "User name:"), ("password", "Password:"))
QUIET = 15  # seconds the driver has to set up the sensor
PAUSE = 10  # seconds without corrections that are normal: some servers send only now and then
WRONG = 5   # seconds that the orientation must be wrong before it is told
TILT = 10   # degrees that it may be off from gravity


class MicrosWindow(SensorWindow):
    """record(IMU topic, other topics) opens the recorder."""

    def __init__(self, root, record):
        super().__init__(root, "MicroStrain IMU", "760x640")
        self.record = record
        self.sensor = None        # what the sensor said, once it answered
        self.login = None         # for the corrections; None: work without
        self.driver = self.arrivals = self.corrections = None
        self.started = False      # data arrived since Connect
        self.quiet = 0            # seconds without IMU data
        self.tilted = 0           # seconds that the orientation was wrong
        self.uncorrected = None   # seconds without corrections; None: there were none yet
        self._build()
        self._show()

    def _build(self):
        kind, rate, login = driver.remembered()
        box = tk.LabelFrame(self.root, text="Sensor", padx=10, pady=8)
        box.pack(fill=tk.X)
        tk.Label(box, text="Device:").grid(row=0, column=0, sticky="w")
        self.kind_var = tk.StringVar(self.root, KINDS[kind])
        self.kind = ttk.Combobox(box, textvariable=self.kind_var, values=list(KINDS.values()), state="readonly", width=28)
        self.kind.grid(row=0, column=1, sticky="w", padx=6)
        tk.Label(box, text="IMU rate (Hz):").grid(row=0, column=2, sticky="w", padx=(18, 0))
        self.rate_var = tk.StringVar(self.root, str(rate))
        self.rate = ttk.Combobox(box, textvariable=self.rate_var, values=[str(r) for r in driver.RATES], state="readonly", width=5)
        self.rate.grid(row=0, column=3, sticky="w", padx=6)
        tk.Label(box, text="LIO-SAM asks for 200 or more").grid(row=0, column=4, sticky="w")

        box = tk.LabelFrame(self.root, text="RTK corrections for the GQ7. Leave the server empty to work without", padx=10, pady=8)
        box.pack(fill=tk.X, pady=(8, 0))
        self.fields, self.entries = {}, []
        for k, (name, label) in enumerate(FIELDS):
            row, column = divmod(k, 3)
            tk.Label(box, text=label).grid(row=row, column=2 * column, sticky="w", pady=2)
            self.fields[name] = tk.StringVar(self.root, str(login[name]))
            entry = tk.Entry(box, textvariable=self.fields[name], width=8, show="•" if name == "password" else "")
            entry.grid(row=row, column=2 * column + 1, sticky="ew", padx=6)
            self.entries.append(entry)
        for column in (1, 3, 5):
            box.columnconfigure(column, weight=1, uniform="fields")
        self.kind_var.trace_add("write", lambda *_: self._show())

        buttons = tk.Frame(self.root, pady=10)
        buttons.pack(fill=tk.X)
        self.btn_connect = ttk.Button(buttons, text="Connect", style="Primary.TButton", command=self.connect)
        self.btn_disconnect = ttk.Button(buttons, text="Disconnect", command=self.disconnect)
        self.btn_record = ttk.Button(buttons, text="Record…", command=self._record)
        self.btn_again = ttk.Button(buttons, text="Fetch corrections again", command=self._fetch_corrections)
        for button in (self.btn_connect, self.btn_disconnect, self.btn_record, self.btn_again):
            button.pack(side=tk.LEFT, padx=(0, 8))
        self.build_report("Plug in the sensor's USB cable. A GQ7 also needs its antennas for the position.")

    # Buttons

    def connect(self):
        kind = next(k for k, label in KINDS.items() if label == self.kind_var.get())
        rate = int(self.rate_var.get())
        typed = {name: field.get() for name, field in self.fields.items()}
        try:
            login = driver.checked_login(**typed)
            driver.remember(kind, rate, login or driver.LOGIN)
        except (ValueError, OSError) as e:
            if kind == "GQ7":
                self.about.configure(text=str(e))
                return
            login = None  # a GX5 has no use for it
        self.attempt += 1
        post = self.poster()
        self.sensor, self.login = None, login if kind == "GQ7" else None
        self.started, self.quiet, self.tilted, self.uncorrected = False, 0, 0, None
        self.about.configure(text="Looking for the sensor…")
        self.data.configure(text="")
        self._show(looking=True)

        def look():
            try:
                post(self._found, find(kind), rate)
            except SensorError as e:
                post(self._not_found, str(e))
        threading.Thread(target=look, daemon=True).start()

    def disconnect(self):
        self.attempt += 1
        for program in (self.corrections, self.driver, self.arrivals):
            if program:
                program.stop()
        self.driver = self.arrivals = self.corrections = None
        self.data.configure(text="")
        if not self.sensor:
            self.about.configure(text="")
        self._show()

    def busy(self):
        return self.driver is not None

    def topics(self):
        """(IMU topic, other topics) that this sensor sends and a recording should have."""
        return driver.IMU, (driver.POSITION,) if self.sensor and "GQ7" in self.sensor.model else ()

    def _record(self):
        self.record(*self.topics())

    # What happens

    def _not_found(self, why):
        self.about.configure(text=why)
        self._show()

    def _found(self, sensor, rate):
        self.sensor = sensor
        self.about.configure(text=sensor.describe())
        post = self.poster()
        try:
            command = driver.driver_command(driver.write_settings(sensor, rate, self.login is not None))
            self.driver = Program(command, lambda text: post(self.log, text), lambda: post(self._driver_ended))
            self.arrivals = Program(driver.ARRIVALS, lambda text: post(self._arrivals_line, text), lambda: None)
        except (driver.PackageMissing, SensorError, OSError) as e:
            self.disconnect()
            self.data.configure(text="The driver cannot be started. The log below says why.")
            self.log(str(e))
            return
        self.data.configure(text="Starting the driver. It takes some seconds to set up the sensor…")
        self._show()
        if self.login:
            self._fetch_corrections()

    def _fetch_corrections(self):
        """Not again by itself when it fails: with a wrong password, some servers would lock the user out."""
        self.uncorrected = None
        post = self.poster()
        try:
            command = driver.corrections_command(driver.write_corrections(self.login))
            self.corrections = Program(command, lambda text: post(self.log, text), lambda: post(self._corrections_ended))
        except (driver.PackageMissing, OSError) as e:
            self.log(str(e))
        self._show_again()

    def _corrections_ended(self):
        self.corrections = None
        self.log("=> The corrections have stopped. The IMU goes on.")
        self._show_again()

    def _driver_ended(self):
        self.disconnect()
        self.data.configure(text="The driver stopped by itself. The log below says why.")

    def _arrivals_line(self, text):
        try:
            said = json.loads(text)
            said["imu"]
        except (ValueError, TypeError, KeyError):  # an error message
            self.log(text)
        else:
            self.arrived(said)

    def arrived(self, said):
        """Called every second with what came in."""
        self.btn_record.configure(state=tk.NORMAL if said["ready"] else tk.DISABLED)
        if not said["imu"]:
            self.quiet += 1
            if self.started:
                self.data.configure(text=f"No data for {self.quiet} second{'s' if self.quiet > 1 else ''}. Is the USB cable loose?")
            elif self.quiet == QUIET:
                self.data.configure(text="The driver runs, but no data arrives. The log below may say why. If not, disconnect, unplug "
                                         "the sensor, plug it in again, and connect.")
            return
        self.started, self.quiet = True, 0
        if not said["ready"]:
            self.data.configure(text="The sensor is getting ready. Keep it still…")
            return
        lines = [f"Receiving {said['imu']} IMU messages a second."]
        if said["tilt"] is not None:  # None: it is moved, so nobody can say
            self.tilted = self.tilted + 1 if said["tilt"] > TILT else 0
            self.wrong_by = said["tilt"]
        if self.tilted >= WRONG:
            lines.append(f"The orientation is {self.wrong_by:.0f}° off from gravity, which would spoil the map. When you make a map from "
                         "this recording, turn off imuHasOrientation in the Settings tab.")
        if "GQ7" in self.sensor.model:
            lines += [self._position(said), self._corrections(said["corrections"])]
        self.data.configure(text="\n".join(lines))

    @staticmethod
    def _position(said):
        if said["position"] in (None, "No Fix"):
            return "No position yet. The antenna must see the sky."
        return f"Position: {said['position']}, within {said['accuracy']:.{1 if said['accuracy'] >= 0.1 else 3}f} m."

    def _corrections(self, count):
        if not self.login:
            return "Corrections: off."
        if not self.corrections:
            return "Corrections: stopped. The log below says why."
        if count:
            self.uncorrected = 0
        elif self.uncorrected is not None:
            self.uncorrected += 1
        if self.uncorrected is None:
            return "Corrections: none yet."
        return "Corrections: arriving." if self.uncorrected <= PAUSE else f"Corrections: none for {self.uncorrected} seconds."

    def _show(self, looking=False):
        """Which fields and buttons can be used."""
        def state(can):
            return tk.NORMAL if can else tk.DISABLED
        free = not looking and not self.busy()
        for choice in (self.kind, self.rate):
            choice.configure(state="readonly" if free else tk.DISABLED)
        for entry in self.entries:
            entry.configure(state=state(free and self.kind_var.get() == KINDS["GQ7"]))
        self.btn_connect.configure(state=state(free))
        self.btn_disconnect.configure(state=state(not free))
        self.btn_record.configure(state=tk.DISABLED)  # until data arrives
        self._show_again()

    def _show_again(self):
        self.btn_again.configure(state=tk.NORMAL if self.busy() and self.login and not self.corrections else tk.DISABLED)
