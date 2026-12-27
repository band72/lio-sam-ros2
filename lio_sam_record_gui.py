#!/usr/bin/env python3
import tkinter as tk
from tkinter import ttk, messagebox
import subprocess
import threading
import os
import shlex
import time

import studio_style
from file_picker import pick_folder

class RecorderGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("LIO-SAM Bag Recorder")
        self.root.geometry("700x630")
        studio_style.apply(self.root)
        self.root.configure(padx=10, pady=10)
        
        self.recording_process = None
        self.is_recording = False
        self.workspace_dir = os.path.dirname(os.path.abspath(__file__))
        
        self.setup_ui()
        self.refresh_topics()

    def setup_ui(self):
        # --- Top Section: Output Path ---
        frame_out = tk.LabelFrame(self.root, text="Output Destination", padx=10, pady=10)
        frame_out.pack(fill=tk.X, pady=5)
        
        tk.Label(frame_out, text="Bag Name/Folder:").grid(row=0, column=0, sticky="w")
        self.bag_name_var = tk.StringVar(value=os.path.join(self.workspace_dir, "my_survey_bag"))
        tk.Entry(frame_out, textvariable=self.bag_name_var, width=50).grid(row=0, column=1, padx=5)
        ttk.Button(frame_out, text="Browse", command=self.browse_out).grid(row=0, column=2)
        
        # --- Middle Section: Sensor Config ---
        frame_sensors = tk.LabelFrame(self.root, text="Sensor Configuration", padx=10, pady=10)
        frame_sensors.pack(fill=tk.X, pady=5)
        
        tk.Label(frame_sensors, text="LiDAR Topic:").grid(row=0, column=0, sticky="w", pady=2)
        self.lidar_var = tk.StringVar(value="/points_raw")
        tk.Entry(frame_sensors, textvariable=self.lidar_var, width=30).grid(row=0, column=1, padx=5, sticky="w")
        
        tk.Label(frame_sensors, text="IMU Topic:").grid(row=1, column=0, sticky="w", pady=2)
        self.imu_var = tk.StringVar(value="/imu_correct")
        tk.Entry(frame_sensors, textvariable=self.imu_var, width=30).grid(row=1, column=1, padx=5, sticky="w")
        
        tk.Label(frame_sensors, text="Also record:").grid(row=2, column=0, sticky="w", pady=2)
        self.more_var = tk.StringVar(value="")
        tk.Entry(frame_sensors, textvariable=self.more_var, width=30).grid(row=2, column=1, padx=5, sticky="w")
        tk.Label(frame_sensors, text="Other topics, or empty").grid(row=2, column=2, sticky="w")

        # --- Live Topics Pane ---
        frame_topics = tk.LabelFrame(self.root, text="Live ROS 2 Topics", padx=10, pady=5)
        frame_topics.pack(fill=tk.BOTH, expand=True, pady=5)
        
        ttk.Button(frame_topics, text="Refresh Topics", command=self.refresh_topics).pack(anchor="ne", pady=2)
        self.topic_list = tk.Text(frame_topics, height=8, bg="white", relief=tk.FLAT, padx=8, pady=6)
        self.topic_list.pack(fill=tk.BOTH, expand=True)
        
        # --- Controls ---
        frame_controls = tk.Frame(self.root, pady=10)
        frame_controls.pack(fill=tk.X)
        
        self.btn_record = ttk.Button(frame_controls, text="Start Recording", style="Primary.TButton", command=self.start_recording)
        self.btn_record.pack(side=tk.LEFT)
        
        self.btn_stop = ttk.Button(frame_controls, text="Stop Recording", state=tk.DISABLED, command=self.stop_recording)
        self.btn_stop.pack(side=tk.LEFT, padx=10)
        
        # --- Console Output ---
        tk.Label(self.root, text="Recording Output:").pack(anchor="w")
        self.console = studio_style.console(self.root, height=8)
        self.console.pack(fill=tk.BOTH, expand=True)

    def browse_out(self):
        path = pick_folder(self.root.winfo_toplevel(), "output", self.workspace_dir, title="Choose where to save the recording")
        if path:
            self.bag_name_var.set(os.path.join(path, f"survey_{int(time.time())}"))

    def log(self, msg):
        # Tk is not thread-safe: hop to the main thread when called from a worker.
        if threading.current_thread() is not threading.main_thread():
            self.root.after(0, self.log, msg)
            return
        self.console.insert(tk.END, msg + "\n")
        lines = int(self.console.index("end-1c").split(".")[0])
        if lines > 3000:
            self.console.delete("1.0", f"{lines - 3000}.0")
        self.console.see(tk.END)

    def refresh_topics(self):
        self.topic_list.delete("1.0", tk.END)
        self.topic_list.insert(tk.END, "Querying live topics...\n")

        def run_query():
            try:
                # timeout: 'ros2 topic list' can hang when the ROS daemon is unhealthy
                out = subprocess.check_output(["ros2", "topic", "list"], text=True,
                                              stderr=subprocess.STDOUT, timeout=15)
            except subprocess.TimeoutExpired:
                out = "Timed out querying topics (15 s). Is the ROS 2 daemon stuck? Try: ros2 daemon stop"
            except Exception as e:  # bind the text now; 'e' is cleared after the except block
                out = f"Error querying topics: {e}\nMake sure ROS 2 is sourced!"
            self.root.after(0, self.update_topic_display, out)

        threading.Thread(target=run_query, daemon=True).start()
        
    def update_topic_display(self, text):
        self.topic_list.delete("1.0", tk.END)
        self.topic_list.insert(tk.END, text)

    def start_recording(self):
        bag_out = self.bag_name_var.get().strip()
        lidar = self.lidar_var.get().strip()
        imu = self.imu_var.get().strip()
        more = self.more_var.get().replace(",", " ").split()
        
        if not bag_out or not lidar or not imu:
            messagebox.showerror("Error", "Please fill out all fields!")
            return
            
        if os.path.exists(bag_out):
            msg = f"Directory already exists:\n{bag_out}\n\nDo you want to append a timestamp?"
            if messagebox.askyesno("Directory Exists", msg):
                bag_out = f"{bag_out}_{int(time.time())}"
                self.bag_name_var.set(bag_out)
            else:
                return

        self.is_recording = True
        self.btn_record.config(state=tk.DISABLED)
        self.btn_stop.config(state=tk.NORMAL)
        self.log(f"=> Starting recording to: {bag_out}")
        self.log(f"=> Topics: {', '.join([lidar, imu, *more])}")
        
        cmd = f"ros2 bag record {' '.join(map(shlex.quote, [lidar, imu, *more]))} -o {shlex.quote(bag_out)}"
        
        def run_record():
            try:
                self.recording_process = subprocess.Popen(
                    cmd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True
                )
                for line in self.recording_process.stdout:
                    self.root.after(0, self.log, line.strip())
            except Exception as e:
                self.root.after(0, self.log, f"Error: {str(e)}")
            
            self.root.after(0, self.reset_buttons)
                
        threading.Thread(target=run_record, daemon=True).start()

    def stop_recording(self):
        if self.recording_process and self.is_recording:
            self.log("=> Sending termination signal to ros2 bag record...")
            try:
                subprocess.run("pkill -INT -f 'ros2 bag record'", shell=True)
            except Exception as e:
                self.log(f"Error stopping: {e}")
            self.is_recording = False

    def reset_buttons(self):
        self.is_recording = False
        self.btn_record.config(state=tk.NORMAL)
        self.btn_stop.config(state=tk.DISABLED)
        self.log("=> Recording stopped.")

if __name__ == "__main__":
    root = tk.Tk()
    app = RecorderGUI(root)
    root.mainloop()
