from __future__ import annotations

import queue
import threading
import time
from datetime import datetime
from pathlib import Path
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import serial
from serial.tools import list_ports

from capture_model import CaptureRecord, EXPECTED_FIELDS, write_csv
from vofa_protocol import VofaJustFloatParser


DEFAULT_BAUD = "115200"


class SerialReader:
    def __init__(self, port: str, baud: int, output: queue.Queue) -> None:
        self.port = port
        self.baud = baud
        self.output = output
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.serial_port = None

    def start(self) -> None:
        self.thread.start()

    def stop(self) -> None:
        self.stop_event.set()
        if self.serial_port is not None:
            self.serial_port.close()

    def _run(self) -> None:
        parser = VofaJustFloatParser()
        try:
            with serial.Serial(self.port, self.baud, timeout=0.1) as port:
                self.serial_port = port
                self.output.put(("status", f"Connected {self.port} @ {self.baud}"))
                while not self.stop_event.is_set():
                    chunk = port.read(512)
                    if not chunk:
                        continue
                    for values in parser.feed(chunk):
                        self.output.put(("frame", time.time(), values))
        except Exception as exc:
            if not self.stop_event.is_set():
                self.output.put(("error", str(exc)))
        finally:
            self.serial_port = None


class CaptureApp(tk.Tk):
    def __init__(self) -> None:
        super().__init__()
        self.title("IMU VOFA Capture")
        self.geometry("720x420")

        self.events = queue.Queue()
        self.reader = None
        self.capturing = False
        self.records = []
        self.frame_count = 0
        self.capture_start = 0.0
        self.output_dir = Path.cwd()
        self.last_rate_time = time.time()
        self.last_rate_count = 0

        self._build_ui()
        self._refresh_ports()
        self.after(50, self._poll_events)

    def _build_ui(self) -> None:
        root = ttk.Frame(self, padding=10)
        root.pack(fill="both", expand=True)

        controls = ttk.Frame(root)
        controls.pack(fill="x")

        ttk.Label(controls, text="Port").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(controls, textvariable=self.port_var, width=14)
        self.port_combo.pack(side="left", padx=(4, 12))

        ttk.Button(controls, text="Refresh", command=self._refresh_ports).pack(side="left")

        ttk.Label(controls, text="Baud").pack(side="left", padx=(12, 0))
        self.baud_var = tk.StringVar(value=DEFAULT_BAUD)
        ttk.Entry(controls, textvariable=self.baud_var, width=10).pack(side="left", padx=(4, 12))

        ttk.Button(controls, text="Connect", command=self._connect).pack(side="left")
        ttk.Button(controls, text="Disconnect", command=self._disconnect).pack(side="left", padx=(4, 12))
        ttk.Button(controls, text="Output Folder", command=self._choose_output_dir).pack(side="left")

        test_controls = ttk.Frame(root)
        test_controls.pack(fill="x", pady=(14, 8))
        ttk.Button(test_controls, text="Start Test", command=self._start_capture).pack(side="left")
        ttk.Button(test_controls, text="Stop Test", command=self._stop_capture).pack(side="left", padx=(8, 0))

        stats = ttk.LabelFrame(root, text="Live")
        stats.pack(fill="x", pady=(8, 8))

        self.status_var = tk.StringVar(value="Disconnected")
        self.frame_var = tk.StringVar(value="Frames: 0")
        self.rate_var = tk.StringVar(value="Rate: 0.0 Hz")
        self.capture_var = tk.StringVar(value="Captured: 0")
        self.delta_var = tk.StringVar(value="Yaw err: --, Roll err: --, Pitch err: --")

        for variable in [
            self.status_var,
            self.frame_var,
            self.rate_var,
            self.capture_var,
            self.delta_var,
        ]:
            ttk.Label(stats, textvariable=variable).pack(anchor="w", padx=8, pady=2)

        fields = ttk.LabelFrame(root, text="Fields")
        fields.pack(fill="both", expand=True)
        self.field_text = tk.Text(fields, height=10, wrap="none")
        self.field_text.pack(fill="both", expand=True, padx=8, pady=8)

    def _refresh_ports(self) -> None:
        ports = [port.device for port in list_ports.comports()]
        self.port_combo["values"] = ports
        if ports and not self.port_var.get():
            self.port_var.set(ports[0])

    def _connect(self) -> None:
        if self.reader is not None:
            return
        try:
            baud = int(self.baud_var.get())
        except ValueError:
            messagebox.showerror("Baud error", "Baud rate must be an integer")
            return
        if not self.port_var.get():
            messagebox.showerror("Port error", "Select a COM port first")
            return
        self.reader = SerialReader(self.port_var.get(), baud, self.events)
        self.reader.start()

    def _disconnect(self) -> None:
        if self.reader is not None:
            self.reader.stop()
            self.reader = None
        self.status_var.set("Disconnected")

    def _choose_output_dir(self) -> None:
        selected = filedialog.askdirectory(initialdir=self.output_dir)
        if selected:
            self.output_dir = Path(selected)

    def _start_capture(self) -> None:
        self.records = []
        self.capture_start = time.time()
        self.capturing = True
        self.capture_var.set("Captured: 0")
        self.status_var.set("Capture started")

    def _stop_capture(self) -> None:
        if not self.capturing:
            return
        self.capturing = False
        if not self.records:
            self.status_var.set("Capture stopped: no samples")
            return
        filename = datetime.now().strftime("imu_test_%Y%m%d_%H%M%S.csv")
        path = self.output_dir / filename
        write_csv(path, self.records)
        self.status_var.set(f"Saved {path}")
        messagebox.showinfo("Saved", f"Saved {len(self.records)} samples\n{path}")

    def _poll_events(self) -> None:
        while True:
            try:
                event = self.events.get_nowait()
            except queue.Empty:
                break
            self._handle_event(event)
        self.after(50, self._poll_events)

    def _handle_event(self, event) -> None:
        kind = event[0]
        if kind == "status":
            self.status_var.set(event[1])
        elif kind == "error":
            self.status_var.set(f"Serial error: {event[1]}")
            self.reader = None
        elif kind == "frame":
            _, pc_time, values = event
            self._handle_frame(pc_time, values)

    def _handle_frame(self, pc_time: float, values: list[float]) -> None:
        self.frame_count += 1
        self.frame_var.set(f"Frames: {self.frame_count}  Float count: {len(values)}")

        now = time.time()
        if now - self.last_rate_time >= 1.0:
            rate = (self.frame_count - self.last_rate_count) / (now - self.last_rate_time)
            self.rate_var.set(f"Rate: {rate:.1f} Hz")
            self.last_rate_time = now
            self.last_rate_count = self.frame_count

        if len(values) >= 7:
            yaw_err = values[2]
            roll_err = values[3] - values[4]
            pitch_err = values[5] - values[6]
            self.delta_var.set(
                f"Yaw err: {yaw_err:.3f}, Roll err: {roll_err:.3f}, Pitch err: {pitch_err:.3f}"
            )

        if self.capturing:
            record = CaptureRecord(
                pc_time_s=pc_time - self.capture_start,
                sample_index=len(self.records),
                values=list(values),
            )
            self.records.append(record)
            self.capture_var.set(f"Captured: {len(self.records)}")

        self._update_field_text(values)

    def _update_field_text(self, values: list[float]) -> None:
        self.field_text.delete("1.0", "end")
        if len(values) == len(EXPECTED_FIELDS):
            names = EXPECTED_FIELDS
        else:
            names = [f"field_{index:02d}" for index in range(len(values))]

        for name, value in zip(names, values):
            self.field_text.insert("end", f"{name}: {value:.6f}\n")


def main() -> None:
    app = CaptureApp()
    app.mainloop()


if __name__ == "__main__":
    main()
