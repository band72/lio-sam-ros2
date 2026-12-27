"""The Settings tab of LIO-SAM Studio: the sensors as drop-downs, and all of LIO-SAM's settings as a form."""
import os
import re
import tkinter as tk
from tkinter import messagebox, simpledialog, ttk

from .params_file import ParamsError, ParamsFile
from . import profiles, sensors
from .settings import GROUPS, NOT_SHOWN, PRESETS, SETTINGS, check_together, parse, show

CHANGED, PROBLEM, MUTED = "#c25700", "#c62828", "#5f6368"
ORIGINAL = "As last built"


class AdvancedTab(tk.Frame):
    """Edits the settings file chosen on the Map tab (`config_var`, a name in `config_dir`).

    Nothing is written until Save. `shipped_dir` has the files as installed, for the presets.
    """

    def __init__(self, parent, config_var, config_dir, shipped_dir, added=lambda name: None):
        super().__init__(parent)
        self.config_var, self.config_dir, self.shipped_dir, self.added = config_var, config_dir, shipped_dir, added
        self.vars = {}    # name -> StringVar, or a list of them
        self.labels = {}
        self.saved = {}   # name -> what the form showed when it was last read or saved
        self.file = None
        self.name = config_var.get()
        self.found = None  # what the recording says about the sensors, from detect.py
        self._filling = False
        self._build()
        self._read(keep_edits=False)
        trace = config_var.trace_add("write", lambda *_: self._file_chosen())
        self.bind("<Destroy>", lambda e: config_var.trace_remove("write", trace) if e.widget is self else None)

    # What the window calls

    def refresh(self):
        """Reads the file again, for when it was changed elsewhere. Keeps what was changed here."""
        self._read(keep_edits=True)

    def may_leave(self):
        """Offers to save before the changes would be lost. False if the user cancels or they cannot be saved."""
        mine = self._own_edits()
        if not mine:
            return True
        answer = messagebox.askyesnocancel("Changed settings", "Save these changes? No discards them.\n\n"
                                           f"{self.name}: {self._names(mine)}", parent=self)
        if answer is None:
            return False
        if answer:
            return self.save()
        self.undo()
        return True

    def current_text(self):
        """A settings file with the values as shown, saved or not. Raises ValueError or ParamsError if they cannot work."""
        if self.file is None:
            raise ParamsError(self.problem)
        return ParamsFile(self.file.path).changed(self._to_write())

    def set_recording(self, found):
        """Fills in the sensors that detect.py found in the chosen recording. None if there is no recording."""
        old, self.found = self._from_recording(), None
        self._fill({n: self.saved[n] for n, text in old.items() if self._shown(n) == text})
        self.found = found
        for name, topics in (("pointCloudTopic", "clouds"), ("imuTopic", "imus")):
            self.fields[name].configure(values=found[topics] if found else ())
        self._fill(self._from_recording())
        self.recording.configure(text=f"In the recording: {sensors.describe(found)}" if found else self.NO_RECORDING)

    def mismatch(self):
        """What the settings say differently from the recording, in words, or an empty string."""
        if not self.found or not self.found.get("sensor"):
            return ""
        values, wrong = self.values(), []
        for name, what in (("sensor", "lidar"), ("N_SCAN", "channels"), ("pointCloudTopic", "lidar topic"), ("imuTopic", "IMU topic")):
            known = self.found.get(name)
            if name == "pointCloudTopic" and values[name] in self.found["clouds"] or name == "imuTopic" and values[name] in self.found["imus"]:
                continue
            if known and values[name] != known:
                wrong.append(f"{what}: {known} in the recording, {values[name]} in the settings")
        return "\n".join(wrong)

    def edited(self):
        return [name for name in self.vars if self._shown(name) != self.saved.get(name)]

    def values(self):
        """Every value in the form. Raises ValueError for the first that cannot work."""
        values = {name: parse(SETTINGS[name], self._shown(name)) for name in self.vars}
        check_together(values)
        return values

    def save(self, name=None):
        """Saves to the chosen file, or to a new one called `name`. False if that failed."""
        if self.file is None:
            return False
        try:
            source = ParamsFile(self.file.path)  # it may have been changed elsewhere since
            source.save(self._to_write(), name and os.path.join(self.config_dir, name))
        except (ValueError, ParamsError) as e:
            messagebox.showerror("Not saved", str(e), parent=self)
            return False
        if name:
            self._read(keep_edits=False)  # the old file stays as it was
            self.added(name)
            self.config_var.set(name)
        else:
            self._read(keep_edits=False)
        return True

    # Buttons

    def use_preset(self, choice):
        """Fills the form from an installed settings file. Not saved yet."""
        original = choice == ORIGINAL
        name = self.name if original else dict(PRESETS)[choice]
        try:
            preset = ParamsFile(os.path.join(self.shipped_dir, name))
            values = {n: preset.value(n) for n, s in SETTINGS.items() if original or not s.hardware}
        except (ValueError, ParamsError) as e:
            messagebox.showerror("Preset", str(e), parent=self)
            return
        self._fill({n: show(v) for n, v in values.items()})

    def undo(self):
        """Back to the settings file, with the sensors of the recording."""
        self._read(keep_edits=False)
        self._fill(self._from_recording())

    def save_as(self):
        name = simpledialog.askstring("Save as", "Name for the new settings, such as garage:", parent=self)
        if not name or not name.strip():
            return
        name = re.sub(r"^params_?|\.yaml$", "", name.strip())
        if not re.fullmatch(r"[\w-]+", name):
            messagebox.showerror("Save as", "Use only letters, digits, - and _.", parent=self)
            return
        name = f"params_{name}.yaml"
        if os.path.exists(os.path.join(self.config_dir, name)):
            messagebox.showerror("Save as", f"{name} already exists.", parent=self)
            return
        self.save(name)

    # The rest

    NO_RECORDING = "Choose a recording on the Map tab to fill in its sensors, or choose them here."

    def _from_recording(self):
        """{name: text} of the settings that the recording decides."""
        if not self.found:
            return {}
        saved = {}
        for name in self.vars:
            try:
                saved[name] = parse(SETTINGS[name], self.saved[name])
            except ValueError:
                pass
        return {n: show(v) for n, v in sensors.for_recording(self.found, saved).items()}

    def _own_edits(self):
        """What the user changed, without what came from the recording."""
        found = self._from_recording()
        return [n for n in self.edited() if self._shown(n) != found.get(n)]

    def _add_sensors(self):
        box = tk.LabelFrame(self, text="Sensors", padx=8, pady=6, font=("TkDefaultFont", 10, "bold"))
        box.pack(fill=tk.X, padx=10)
        self.make, self.model, self.imu = (ttk.Combobox(box, state="readonly", width=w) for w in (12, 28, 44))
        self.make.configure(values=list(sensors.MAKES))
        self.model.configure(postcommand=self._list_models)  # a profile may have been added since
        for column, (text, field, chosen) in enumerate((("Lidar", self.make, self._make_chosen), ("Model", self.model, self._model_chosen),
                                                        ("IMU", self.imu, self._imu_chosen))):
            tk.Label(box, text=text).grid(row=0, column=column, sticky="w", padx=4)
            field.grid(row=1, column=column, sticky="w", padx=4)
            field.bind("<<ComboboxSelected>>", lambda e, c=chosen: (e.widget.selection_clear(), c()))
        self.btn_remove = ttk.Button(box, text="Remove this lidar profile", command=self._remove_profile)
        self.recording = tk.Label(box, text=self.NO_RECORDING, fg=MUTED, anchor="w", justify=tk.LEFT)
        self.recording.grid(row=3, column=0, columnspan=3, sticky="ew", padx=4, pady=(5, 0))
        box.columnconfigure(2, weight=1)
        box.bind("<Configure>", lambda e: self.recording.configure(wraplength=max(200, e.width - 30)))

    def _make_chosen(self):
        sensor = sensors.MAKES[self.make.get()]
        values = {"sensor": sensor, **next(iter(sensors.LIDARS[sensor].values()))}
        if sensor == "ouster":
            values.update(sensors.LIDARS[sensor]["64 channels, 1024 per turn"])
        # The IMU inside the lidar, if it has one: for a separate one the mounting has to be set anyway
        values.update(next(iter(sensors.imu_choices(sensor).values())))
        if not self.found:
            values["pointCloudTopic"], values["imuTopic"] = sensors.TOPICS[sensor]
        self._fill({n: show(v) for n, v in values.items()})

    def _model_chosen(self):
        model = profiles.models(self.vars["sensor"].get()).get(self.model.get(), {})
        separate = self.found and self.found.get("orientation")  # then where the lidar's own IMU sits does not matter
        self._fill({n: show(v) for n, v in model.items() if n in profiles.LIDAR or not separate})

    def _list_models(self):
        self.model.configure(values=list(profiles.models(self.vars["sensor"].get())))

    def _remove_profile(self):
        name = self.model.get()
        if messagebox.askyesno("Remove lidar profile", f"Remove the lidar profile {name}? The settings stay as they are.", parent=self):
            try:
                profiles.remove(name)
            except (OSError, ValueError) as e:
                messagebox.showerror("Remove lidar profile", str(e), parent=self)
            self._show_sensors()

    def _imu_chosen(self):
        imu = sensors.imu_choices(self.vars["sensor"].get()).get(self.imu.get())
        if imu:
            self._fill({n: show(v) for n, v in imu.items()})
        else:  # other mounting
            self._fill({"imuHasOrientation": "true", "imuAccelerationInG": "false"})
            self.imu.set(sensors.OWN_MOUNTING)

    def _show_sensors(self):
        """The drop-downs follow the fields below them."""
        values = {}
        for name in ("sensor", "N_SCAN", "Horizon_SCAN", *sensors.imu_choices("")[sensors.SEPARATE]):
            try:
                values[name] = parse(SETTINGS[name], self._shown(name))
            except ValueError:
                values[name] = None
        sensor = values["sensor"]
        self.make.set(next((k for k, v in sensors.MAKES.items() if v == sensor), ""))
        self._list_models()
        self.model.set(profiles.lidar_name(values, self.model.get()))
        if self.model.get() in profiles.load():
            self.btn_remove.grid(row=2, column=2, sticky="e", padx=4, pady=(5, 0))
        else:
            self.btn_remove.grid_remove()
        self.imu.configure(values=[*sensors.imu_choices(sensor), sensors.OWN_MOUNTING])
        self.imu.set(sensors.imu_name(values))

    def _build(self):
        top = tk.Frame(self, padx=10, pady=8)
        top.pack(fill=tk.X)
        self.title = tk.Label(top, font=("TkDefaultFont", 11, "bold"), anchor="w")
        self.title.pack(side=tk.LEFT)
        self.preset = ttk.Combobox(top, state="readonly", width=22)
        self.preset.pack(side=tk.RIGHT)
        self.preset.bind("<<ComboboxSelected>>", self._preset_chosen)
        tk.Label(top, text="Quality preset:").pack(side=tk.RIGHT, padx=5)

        self.fields = {}
        self._add_sensors()
        bottom = tk.Frame(self, padx=10, pady=8)
        bottom.pack(side=tk.BOTTOM, fill=tk.X)
        self.btn_save = ttk.Button(bottom, text="Save", style="Primary.TButton", command=self.save)
        self.btn_save.pack(side=tk.RIGHT)
        self.btn_save_as = ttk.Button(bottom, text="Save as…", command=self.save_as)
        self.btn_save_as.pack(side=tk.RIGHT, padx=5)
        self.btn_undo = ttk.Button(bottom, text="Undo changes", command=self.undo)
        self.btn_undo.pack(side=tk.RIGHT)
        self.status = tk.Label(bottom, anchor="w", justify=tk.LEFT)
        self.status.pack(side=tk.LEFT, fill=tk.X, expand=True)
        bottom.bind("<Configure>", lambda e: self.status.configure(wraplength=max(200, e.width - 320)))

        middle = tk.Frame(self)
        middle.pack(fill=tk.BOTH, expand=True)
        self.canvas = tk.Canvas(middle, highlightthickness=0)
        bar = ttk.Scrollbar(middle, command=self.canvas.yview)
        self.canvas.configure(yscrollcommand=bar.set)
        bar.pack(side=tk.RIGHT, fill=tk.Y)
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        form = tk.Frame(self.canvas)
        inside = self.canvas.create_window(0, 0, window=form, anchor="nw")
        form.bind("<Configure>", lambda _: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(inside, width=e.width))
        for group in GROUPS:
            self._add_group(form, group)
        tk.Label(form, text="Not in this form (Edit on the Map tab shows the whole file):\n" +
                 "\n".join(f"  {n}: {why}" for n, why in NOT_SHOWN.items()), fg=MUTED, justify=tk.LEFT,
                 anchor="w").pack(fill=tk.X, padx=14, pady=10)
        self._scroll_with_wheel(form)
        self._scroll_with_wheel(self.canvas)

    def _add_group(self, form, group):
        box = tk.LabelFrame(form, text=group.title, padx=8, pady=6, font=("TkDefaultFont", 10, "bold"))
        box.pack(fill=tk.X, padx=10, pady=5)
        box.columnconfigure(3, weight=1)
        if group.note:
            tk.Label(box, text=group.note, fg=MUTED).grid(row=0, column=0, columnspan=4, sticky="w")
        for row, setting in enumerate(group.settings, 1):
            label = tk.Label(box, text=setting.name, anchor="w", width=42)
            label.grid(row=row, column=0, sticky="nw", pady=1)
            self.labels[setting.name] = label
            self.fields[setting.name] = self._add_field(box, setting)
            self.fields[setting.name].grid(row=row, column=1, sticky="nw", pady=1)
            tk.Label(box, text=setting.unit, fg=MUTED, width=5, anchor="w").grid(row=row, column=2, sticky="nw", padx=4)
            text = tk.Label(box, text=setting.help, fg=MUTED, anchor="w", justify=tk.LEFT)
            text.grid(row=row, column=3, sticky="new")
            text.bind("<Configure>", lambda e: e.widget.configure(wraplength=max(120, e.width - 4)))

    def _add_field(self, box, setting):
        def variable():
            var = tk.StringVar(self)
            var.trace_add("write", lambda *_: self._update())
            return var

        if isinstance(setting.default, tuple):
            field = tk.Frame(box)
            self.vars[setting.name] = [variable() for _ in setting.default]
            for i, var in enumerate(self.vars[setting.name]):
                tk.Entry(field, textvariable=var, width=6, justify=tk.RIGHT).grid(row=i // 3, column=i % 3)
            return field
        var = self.vars[setting.name] = variable()
        if isinstance(setting.default, bool):
            return tk.Checkbutton(box, variable=var, onvalue="true", offvalue="false", padx=0)
        if setting.choices:
            return ttk.Combobox(box, textvariable=var, values=setting.choices, state="readonly", width=16)
        if setting.common or setting.name.endswith("Topic"):
            return ttk.Combobox(box, textvariable=var, values=setting.common, width=16)
        return tk.Entry(box, textvariable=var, width=18)

    def _scroll_with_wheel(self, widget):
        # Also stops the wheel from changing a drop-down while scrolling past it.
        for event, step in (("<Button-4>", -3), ("<Button-5>", 3)):
            widget.bind(event, lambda _, s=step: (self.canvas.yview_scroll(s, "units"), "break")[1])
        widget.bind("<MouseWheel>", lambda e: (self.canvas.yview_scroll(-3 if e.delta > 0 else 3, "units"), "break")[1])
        for child in widget.winfo_children():
            self._scroll_with_wheel(child)

    def _to_write(self):
        values, wanted = self.values(), {*self.edited(), *self.file.refused()}
        return {n: v for n, v in values.items() if n in wanted}

    def _shown(self, name):
        var = self.vars[name]
        return [v.get().strip() for v in var] if isinstance(var, list) else var.get().strip()

    def _fill(self, texts):
        self._filling = True
        for name, text in texts.items():
            var = self.vars[name]
            for v, t in zip(var, text) if isinstance(var, list) else ((var, text),):
                v.set(t)
        self._filling = False
        self._update()

    def _read(self, keep_edits):
        edits = {n: self._shown(n) for n in self.edited()} if keep_edits else {}
        self.problem = None
        self.name = self.config_var.get()
        try:
            self.file = ParamsFile(os.path.join(self.config_dir, self.name))
        except ParamsError as e:
            self.file, self.problem = None, str(e)
        texts = {}
        for name, setting in SETTINGS.items():
            text = self.file.texts(name) if self.file else None
            try:
                text = show(self.file.value(name) if self.file else setting.default)
            except ValueError:  # shown as it is, so that it can be corrected
                fits = isinstance(text, list) and len(text) == len(self.vars[name]) if isinstance(setting.default, tuple) \
                    else isinstance(text, str)
                text = text if fits else show(setting.default)
                if not fits:
                    self.problem = f"{name} has the wrong form in {self.name}. Correct it with Edit on the Map tab."
                    self.file = None
            texts[name] = text
        self.saved = texts
        self._fill({**texts, **edits})
        installed = self.shipped_dir != self.config_dir and os.path.isfile(os.path.join(self.shipped_dir, self.name))
        self.preset.configure(values=[p for p, _ in PRESETS] + ([ORIGINAL] if installed else []))
        self.title.configure(text=self.name)

    def _update(self):
        """Marks what was changed and says what is wrong."""
        if self._filling:
            return
        self._show_sensors()
        edited = self.edited()
        for name, label in self.labels.items():
            label.configure(fg=CHANGED if name in edited else self.title.cget("fg"),
                            text=f"● {name}" if name in edited else name)
        problem = self.problem
        if not problem:
            try:
                self.values()
            except ValueError as e:
                problem = str(e)
        fixes = self.file.refused() if self.file else []
        if problem:
            self.status.configure(text=problem, fg=PROBLEM)
        elif edited:
            self.status.configure(text=f"Not saved, but Start SLAM uses them: {self._names(edited)}", fg=CHANGED)
        elif fixes:
            self.status.configure(text=f"ROS 2 refuses how {self._names(fixes)} is written. Save corrects it.", fg=PROBLEM)
        else:
            self.status.configure(text="Saved. LIO-SAM reads the settings when it starts.", fg=MUTED)
        can_save = tk.NORMAL if self.file and not problem else tk.DISABLED
        self.btn_save.configure(state=can_save if edited or fixes else tk.DISABLED)
        self.btn_save_as.configure(state=can_save)
        self.btn_undo.configure(state=tk.NORMAL if edited else tk.DISABLED)

    @staticmethod
    def _names(names):
        return ", ".join(names[:3]) + (f" and {len(names) - 3} more" if len(names) > 3 else "")

    def _preset_chosen(self, _event):
        choice = self.preset.get()
        self.preset.set("")
        self.preset.selection_clear()
        self.use_preset(choice)

    def _file_chosen(self):
        new = self.config_var.get()
        if new == self.name:
            return
        if self._own_edits():
            # `save` and `_read` work on the chosen file, so go back to the old one while asking.
            old = self.name
            self.config_var.set(old)
            if not self.may_leave():
                return
            self.config_var.set(new)
        self.undo()
