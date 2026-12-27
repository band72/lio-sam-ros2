#!/usr/bin/env python3
import tkinter as tk
from tkinter import messagebox, ttk
import json
import shutil
import subprocess
import threading
import os
import signal
import sys
import time

import studio_style
from file_picker import ROS1_ONLY, extension, pick_recording

# Default folder for bag files (FTP drop on the SSD)
BAGS_DIR = "/home/artwalk/Media/Disks/SSD1/FTP"

# The settings of the current run: a copy, as the Settings tab shows them
RUN_SETTINGS = os.path.join(os.path.expanduser("~"), ".cache", "lio-sam", f"settings-{os.getpid()}.yaml")

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from plugins.params.sensors import describe  # noqa: E402
from plugins.params.tab import AdvancedTab  # noqa: E402

class LIOSAMApp:
    def __init__(self, root):
        self.root = root
        self.root.title("LIO-SAM Survey Interface")
        self.root.geometry("1000x760")
        studio_style.apply(self.root)
        
        # Workspace Path
        self.workspace_dir = os.path.dirname(os.path.abspath(__file__))
        self.map_dest = os.path.join(self.workspace_dir, "map/")
        
        self.lio_process = None
        self.bag_process = None
        self.known_recording = None  # the recording whose sensors were read
        self.start_when_read = False
        
        self.setup_ui()
        
    def setup_ui(self):
        self.tabs = ttk.Notebook(self.root)
        self.tabs.pack(fill=tk.BOTH, expand=True)
        page = tk.Frame(self.tabs)
        self.tabs.add(page, text="Map")

        frame_top = tk.Frame(page, padx=10, pady=10)
        frame_top.pack(fill=tk.X)
        
        # Bag File Selection
        tk.Label(frame_top, text="Recording:").grid(row=0, column=0, sticky="w", pady=5)
        self.bag_path_var = tk.StringVar()
        tk.Entry(frame_top, textvariable=self.bag_path_var, width=50).grid(row=0, column=1, padx=5, sticky="ew")
        ttk.Button(frame_top, text="Browse", command=self.browse_bag).grid(row=0, column=2, padx=5, pady=3, sticky="ew")
        self.btn_import = ttk.Button(frame_top, text="Import ROS 1 .bag…", command=self.import_ros1_bag)
        self.btn_import.grid(row=0, column=3, padx=5)
        
        # Config Selection
        tk.Label(frame_top, text="Configuration:").grid(row=1, column=0, sticky="w", pady=5)
        self.config_var = tk.StringVar(value="params.yaml")
        config_dropdown = ttk.Combobox(frame_top, textvariable=self.config_var, state="readonly", width=47)
        config_dir = os.path.join(self.workspace_dir, "config")
        configs = sorted(f for f in os.listdir(config_dir) if f.startswith("params") and f.endswith(".yaml")) \
            if os.path.isdir(config_dir) else []
        config_dropdown['values'] = tuple(configs) or ("params.yaml",)
        self.config_dropdown = config_dropdown
        config_dropdown.grid(row=1, column=1, padx=5, sticky="w")
        ttk.Button(frame_top, text="Edit", command=self.edit_config).grid(row=1, column=2, padx=5, pady=3, sticky="ew")
        
        # Conversion Toggle
        frame_convert = tk.Frame(frame_top)
        frame_convert.grid(row=2, column=1, sticky="w", pady=5)
        self.convert_var = tk.BooleanVar(value=True)
        tk.Checkbutton(frame_convert, text="Convert to PLY", variable=self.convert_var).pack(side=tk.LEFT)
        
        self.convert_las_var = tk.BooleanVar(value=False)
        tk.Checkbutton(frame_convert, text="Convert to LAS", variable=self.convert_las_var).pack(side=tk.LEFT, padx=15)
        
        tk.Label(frame_top, text="Playback speed:").grid(row=3, column=0, sticky="w", pady=5)
        # Mapping must keep up: when it falls far behind the playback, the path breaks.
        self.suggested_rate = "0.4"
        self.rate_var = tk.StringVar(value=self.suggested_rate)
        tk.Entry(frame_top, textvariable=self.rate_var, width=6).grid(row=3, column=1, padx=5, sticky="w")
        tk.Label(frame_top, text="1 = as recorded. Lower it if mapping falls behind.").grid(row=3, column=1, padx=70, sticky="w")

        # Buttons
        frame_btns = tk.Frame(page, padx=10, pady=5)
        frame_btns.pack(fill=tk.X)
        
        self.btn_run = ttk.Button(frame_btns, text="Start SLAM", style="Primary.TButton", command=self.start_slam)
        self.btn_run.pack(side=tk.LEFT, padx=5)
        
        self.btn_save = ttk.Button(frame_btns, text="Save Map & Convert", command=self.save_map, state=tk.DISABLED)
        self.btn_save.pack(side=tk.LEFT, padx=5)
        
        self.btn_stop = ttk.Button(frame_btns, text="Stop", command=self.stop_all, state=tk.DISABLED)
        self.btn_stop.pack(side=tk.LEFT, padx=5)
        
        # Console Output
        tk.Label(page, text="Console Output:", padx=10).pack(anchor="w")
        self.console = studio_style.console(page, height=20)
        self.console.pack(fill=tk.BOTH, expand=True, padx=10, pady=5)

        # The build keeps a copy of the settings files: the presets, also after the ones in config/ were changed
        built = os.path.join(self.workspace_dir, "install", "lio_sam", "share", "lio_sam", "config")
        self.settings = AdvancedTab(self.tabs, self.config_var, config_dir, built if os.path.isdir(built) else config_dir, self.add_config)
        self.tabs.add(self.settings, text="Settings")

    def add_config(self, name):
        self.config_dropdown['values'] = sorted({*self.config_dropdown['values'], name})

    def may_close(self):
        return self.settings.may_leave()

    def read_sensors(self, path):
        """Finds out in the background which lidar and IMU a recording is from, and fills in the Settings tab."""
        self.log(f"=> Reading the sensors of {os.path.basename(os.path.normpath(path))}...")

        def run():
            found, problem = None, ""
            try:
                out = subprocess.run([sys.executable, "-m", "plugins.params.detect", path], cwd=os.path.dirname(os.path.abspath(__file__)),
                                     capture_output=True, text=True, timeout=60)
                line = next((x for x in out.stdout.splitlines() if x.startswith("FOUND ")), None)
                found = json.loads(line[6:]) if line else None
                problem = (out.stderr.strip().splitlines() or ["no answer"])[-1]
            except (OSError, ValueError, subprocess.TimeoutExpired) as e:
                problem = str(e)
            self.root.after(0, self._sensors_read, path, found, problem)

        threading.Thread(target=run, daemon=True).start()

    def _sensors_read(self, path, found, problem):
        if path != self.bag_path_var.get():
            self.start_when_read = False
            return  # another recording was chosen meanwhile
        self.known_recording = path
        start, self.start_when_read = self.start_when_read, False
        self.settings.set_recording(found)
        if not found:
            self.log(f"=> Could not read the sensors: {problem}\n   Check them on the Settings tab.")
            return
        self.log(f"=> {describe(found)}")
        if found.get("sensor"):
            # Measured with the survey-grade settings: 64 channels fell behind at 0.4
            rate = "0.2" if found["N_SCAN"] >= 64 else "0.4"
            if self.rate_var.get() == self.suggested_rate != rate:  # not one the user typed
                self.rate_var.set(rate)
                self.log(f"=> Playback speed set to {rate}, for {found['N_SCAN']} channels.")
            self.suggested_rate = rate
        if found.get("convert") == "livox":
            self._convert("convert_livox_bag.py", path, os.path.splitext(os.path.normpath(path))[0] + "_points")
        elif not found.get("sensor"):
            messagebox.showerror("Recording", describe(found))
        elif start:
            self.start_slam()
        
    def edit_config(self):
        config_file = os.path.join(self.workspace_dir, "config", self.config_var.get())
        if not os.path.exists(config_file):
            messagebox.showerror("Error", f"Config file not found:\n{config_file}")
            return
            
        top = tk.Toplevel(self.root)
        top.title(f"Edit {self.config_var.get()}")
        top.geometry("800x600")
        
        text_area = tk.Text(top, wrap="none", font=("Courier", 10))
        text_area.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)
        
        # Load content
        try:
            with open(config_file, "r") as f:
                text_area.insert(tk.END, f.read())
        except Exception as e:
            messagebox.showerror("Error", str(e))
            top.destroy()
            return
            
        def save_file():
            try:
                with open(config_file, "w") as f:
                    f.write(text_area.get("1.0", "end-1c"))
                self.settings.refresh()
                messagebox.showinfo("Success", "Configuration saved!")
                top.destroy()
            except Exception as e:
                messagebox.showerror("Error", str(e))
                
        btn_frame = tk.Frame(top)
        btn_frame.pack(fill=tk.X, pady=5)
        ttk.Button(btn_frame, text="Save", style="Primary.TButton", command=save_file).pack(side=tk.RIGHT, padx=10)
        ttk.Button(btn_frame, text="Cancel", command=top.destroy).pack(side=tk.RIGHT)

    def _bags_dir(self):
        return BAGS_DIR if os.path.isdir(BAGS_DIR) else os.path.expanduser("~")

    def browse_bag(self):
        path = pick_recording(self.root.winfo_toplevel(), self._bags_dir(), places=(("Recordings", BAGS_DIR),))
        if path and extension(path) == ".bag":
            self._import(path)
        elif path:
            self.bag_path_var.set(path)
            self.read_sensors(path)

    def import_ros1_bag(self):
        src = pick_recording(self.root.winfo_toplevel(), self._bags_dir(), title="Choose a ROS 1 recording to convert",
                             filters=(ROS1_ONLY,), places=(("Recordings", BAGS_DIR),))
        if src:
            self._import(src)

    def _import(self, src):
        """Convert an Ouster + MicroStrain ROS 1 .bag into a LIO-SAM-ready ROS 2 bag."""
        self._convert("convert_ros1_bag.py", src, os.path.splitext(src)[0] + "_ros2")

    def _convert(self, script, src, out):
        if str(self.btn_import["state"]) == tk.DISABLED:
            messagebox.showerror("Error", "Another recording is still being converted.")
            return
        if os.path.exists(os.path.join(out, "metadata.yaml")):
            self.log(f"=> Using existing converted bag: {out}")
            self._use_converted(out)
            return
        if os.path.exists(out):
            messagebox.showerror("Error", f"Output folder exists but is incomplete:\n{out}\n\nDelete it and try again.")
            return
        self.btn_import.config(state=tk.DISABLED)
        self.log("==================================================")
        self.log(f"=> Converting {os.path.basename(src)} (this can take 10+ minutes for large bags)...")
        script = os.path.join(self.workspace_dir, "scripts", script)

        def run():
            proc = subprocess.Popen([sys.executable, script, src, "-o", out],
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            last = -10
            for line in iter(proc.stdout.readline, ''):
                line = line.rstrip()
                if line.startswith("PROGRESS"):
                    pct = int(line.split()[1])
                    if pct - last >= 5:
                        last = pct
                        self.root.after(0, self.log, f"   ... {pct}%")
                elif line:
                    self.root.after(0, self.log, line)
            ok = proc.wait() == 0
            self.root.after(0, self._import_done, ok, out)

        threading.Thread(target=run, daemon=True).start()

    def _import_done(self, ok, out):
        self.btn_import.config(state=tk.NORMAL)
        if ok:
            self.log("=> Conversion finished.")
            self._use_converted(out)
        else:
            self.log("=> Conversion FAILED, see messages above.")

    def _use_converted(self, out):
        self.bag_path_var.set(out)
        self.read_sensors(out)
            
    def log(self, message):
        # Tk is not thread-safe: hop to the main thread when called from a worker.
        if threading.current_thread() is not threading.main_thread():
            self.root.after(0, self.log, message)
            return
        self.console.insert(tk.END, message + "\n")
        # Cap the console so long SLAM runs don't make the widget (and the GUI) sluggish.
        lines = int(self.console.index("end-1c").split(".")[0])
        if lines > 3000:
            self.console.delete("1.0", f"{lines - 3000}.0")
        self.console.see(tk.END)

    def stream_output(self, process):
        for line in iter(process.stdout.readline, ''):
            self.root.after(0, self.log, line.strip())
            
    def start_slam(self):
        bag_file = self.bag_path_var.get()
        if not bag_file:
            messagebox.showerror("Error", "Choose a recording first.")
            return
        if not os.path.exists(bag_file):
            messagebox.showerror("Error", f"This recording does not exist:\n{bag_file}")
            return
        if extension(bag_file) == ".bag" and os.path.isfile(bag_file):
            self._import(bag_file)  # ROS 2 cannot play it; Start again once it is converted
            return
        try:
            rate = float(self.rate_var.get())
        except ValueError:
            rate = 0
        if not 0 < rate <= 10:
            messagebox.showerror("Error", "Playback speed must be a number above 0 and up to 10, such as 0.4.")
            return
            
        if self.known_recording != bag_file:  # typed in, or still being read: start once its sensors are known
            if not self.start_when_read:
                self.start_when_read = True
                self.read_sensors(bag_file)
            return
        try:
            wrong = self.settings.mismatch()
            settings = self.settings.current_text()
            os.makedirs(os.path.dirname(RUN_SETTINGS), exist_ok=True)
            with open(RUN_SETTINGS, "w", encoding="utf-8") as f:
                f.write(settings)
        except Exception as e:  # a value that cannot work; the message says which
            messagebox.showerror("Settings", str(e))
            return
        if wrong and not messagebox.askyesno("Sensors", "The settings do not fit this recording:\n\n"
                                             f"{wrong}\n\nThe map will probably be wrong. Start anyway?"):
            return

        self.btn_run.config(state=tk.DISABLED)
        self.btn_stop.config(state=tk.NORMAL)
        self.btn_save.config(state=tk.NORMAL)
        
        self.log("==================================================")
        unsaved = " and the changes on the Settings tab" if self.settings.edited() else ""
        self.log(f"=> Starting LIO-SAM with {self.config_var.get()}{unsaved}")
        self.log(f"=> Lidar: {self.settings.make.get()} {self.settings.model.get()}. IMU: {self.settings.imu.get()}")
        self.log("==================================================")
        
        # Start LIO-SAM thread
        threading.Thread(target=self.run_slam_pipeline, args=(bag_file, rate), daemon=True).start()

    def run_slam_pipeline(self, bag_file, rate):
        config_file = RUN_SETTINGS
        
        # Setup ROS environment
        setup_cmd = f"source /opt/ros/jazzy/setup.bash && source {self.workspace_dir}/install/setup.bash && "
        
        # 1. Launch LIO-SAM
        launch_cmd = setup_cmd + f"ros2 launch lio_sam run.launch.py params_file:={config_file}"
        self.lio_process = subprocess.Popen(launch_cmd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, executable='/bin/bash', preexec_fn=os.setsid)
        
        # Stream LIO-SAM output
        threading.Thread(target=self.stream_output, args=(self.lio_process,), daemon=True).start()
        
        # Wait 5 seconds for initialization
        self.log("=> Waiting 5 seconds for LIO-SAM to initialize...")
        time.sleep(5)
        
        # 2. Play bag
        self.log(f"=> Playing dataset: {bag_file} at {rate:g}x speed")
        play_cmd = setup_cmd + f"ros2 bag play '{bag_file}' --clock --rate {rate}"
        self.bag_process = subprocess.Popen(play_cmd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, executable='/bin/bash', preexec_fn=os.setsid)
        
        self.stream_output(self.bag_process)
        self.log("=> Bag playback finished! Wait for RViz to stop moving, then click 'Save Map & Convert'.")

    def save_map(self):
        self.btn_save.config(state=tk.DISABLED)
        threading.Thread(target=self.run_save_and_convert, daemon=True).start()

    def run_save_and_convert(self):
        log = lambda msg: self.root.after(0, self.log, msg)  # thread-safe logging
        log("==================================================")

        # Each save gets its own folder: LIO-SAM replaces the map files in the destination folder.
        bag_name = os.path.basename(os.path.normpath(self.bag_path_var.get())) or "map"
        if extension(bag_name) in (".mcap", ".db3"):
            bag_name = os.path.splitext(bag_name)[0]
        out_dir = os.path.join(self.map_dest, f"{bag_name}_{time.strftime('%Y%m%d_%H%M%S')}")
        # LIO-SAM prepends $HOME to the destination, so pass a path relative to $HOME.
        home = os.path.expanduser("~")
        if os.path.commonpath([home, out_dir]) != home:
            log(f"=> ERROR: map folder must be inside {home}: {out_dir}")
            self.root.after(0, lambda: self.btn_save.config(state=tk.NORMAL))
            return
        dest_arg = "/" + os.path.relpath(out_dir, home) + "/"
        pcd = os.path.join(out_dir, "GlobalMap.pcd")

        log(f"=> Saving map to {out_dir} (large maps take a minute)...")
        setup_cmd = f"source /opt/ros/jazzy/setup.bash && source {self.workspace_dir}/install/setup.bash && "
        save_cmd = setup_cmd + f"ros2 service call /lio_sam/save_map lio_sam/srv/SaveMap \"{{resolution: 0.0, destination: '{dest_arg}'}}\""
        try:
            output = subprocess.check_output(save_cmd, shell=True, text=True, executable='/bin/bash',
                                             stderr=subprocess.STDOUT)
            log(output.strip().splitlines()[-1] if output.strip() else "")
        except subprocess.CalledProcessError as e:
            log("=> ERROR saving map: " + (e.output or str(e)))
            self.root.after(0, lambda: self.btn_save.config(state=tk.NORMAL))
            return
        if not os.path.exists(pcd):
            log(f"=> ERROR: LIO-SAM reported a save but {pcd} was not written.")
            self.root.after(0, lambda: self.btn_save.config(state=tk.NORMAL))
            return
        try:
            shutil.copyfile(RUN_SETTINGS, os.path.join(out_dir, "params.yaml"))  # what this map was made with
        except OSError as e:
            log(f"=> Could not keep a copy of the settings: {e}")
        log(f"=> Map saved: {pcd} ({os.path.getsize(pcd) / 1e6:.0f} MB)")

        if self.convert_var.get():
            log("=> Converting to GlobalMap.ply...")
            try:
                subprocess.check_output(["pcl_pcd2ply", pcd, os.path.join(out_dir, "GlobalMap.ply")],
                                        text=True, stderr=subprocess.STDOUT)
                log("=> Wrote GlobalMap.ply")
            except (subprocess.CalledProcessError, FileNotFoundError) as e:
                log("=> ERROR converting to PLY: " + getattr(e, "output", str(e)))

        if self.convert_las_var.get():
            log("=> Converting to GlobalMap.las...")
            script = os.path.join(self.workspace_dir, "scripts", "pcd_to_las.py")
            try:
                out = subprocess.check_output([sys.executable, script, pcd, os.path.join(out_dir, "GlobalMap.las")],
                                              text=True, stderr=subprocess.STDOUT)
                log("=> " + out.strip())
            except subprocess.CalledProcessError as e:
                log("=> ERROR converting to LAS: " + e.output)

        log(f"=> Done. Files are in {out_dir}")
        self.root.after(0, lambda: self.btn_save.config(state=tk.NORMAL))

    def stop_all(self):
        self.log("=> Stopping processes...")
        if self.bag_process:
            try:
                os.killpg(os.getpgid(self.bag_process.pid), signal.SIGTERM)
            except Exception: pass
            self.bag_process = None
            
        if self.lio_process:
            try:
                os.killpg(os.getpgid(self.lio_process.pid), signal.SIGTERM)
            except Exception: pass
            self.lio_process = None
            
        self.btn_run.config(state=tk.NORMAL)
        self.btn_stop.config(state=tk.DISABLED)
        self.btn_save.config(state=tk.DISABLED)
        self.log("=> Stopped.")

if __name__ == "__main__":
    root = tk.Tk()
    app = LIOSAMApp(root)
    root.mainloop()
