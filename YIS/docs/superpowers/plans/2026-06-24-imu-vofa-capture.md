# IMU VOFA Capture Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a Python/Tkinter upper-computer tool that captures one VOFA JustFloat serial stream and saves selected test intervals to CSV.

**Architecture:** Keep the protocol parser and CSV writer independent from the GUI so they can be tested without hardware. The Tkinter app owns serial connection state, uses a background reader thread, and passes parsed frames to the UI thread through a queue.

**Tech Stack:** Python standard library, Tkinter, `pyserial` for serial IO, `unittest` for parser/model tests.

---

## File Structure

- Create: `tools/imu_vofa_capture/vofa_protocol.py`
  - Streaming VOFA JustFloat parser.
- Create: `tools/imu_vofa_capture/capture_model.py`
  - Expected field names, captured record model, and CSV writer.
- Create: `tools/imu_vofa_capture/app.py`
  - Tkinter GUI, serial reader thread, start/stop capture flow.
- Create: `tools/imu_vofa_capture/requirements.txt`
  - Runtime dependency: `pyserial`.
- Create: `tools/imu_vofa_capture/README.md`
  - How to install, run, and send a useful CSV back for analysis.
- Create: `tests/imu_vofa_capture/test_vofa_protocol.py`
  - Parser tests.
- Create: `tests/imu_vofa_capture/test_capture_model.py`
  - Field and CSV writer tests.

## Task 1: VOFA Parser

**Files:**
- Create: `tools/imu_vofa_capture/vofa_protocol.py`
- Test: `tests/imu_vofa_capture/test_vofa_protocol.py`

- [ ] **Step 1: Write failing parser tests**

```python
import struct
import unittest

from tools.imu_vofa_capture.vofa_protocol import VOFA_TAIL, VofaJustFloatParser


def frame(*values: float) -> bytes:
    return struct.pack("<" + "f" * len(values), *values) + VOFA_TAIL


class VofaJustFloatParserTest(unittest.TestCase):
    def test_parse_one_complete_frame(self):
        parser = VofaJustFloatParser()

        frames = parser.feed(frame(1.25, -2.5, 3.0))

        self.assertEqual(frames, [[1.25, -2.5, 3.0]])


    def test_parse_fragmented_frame(self):
        parser = VofaJustFloatParser()
        payload = frame(10.0, 20.0)

        self.assertEqual(parser.feed(payload[:3]), [])
        self.assertEqual(parser.feed(payload[3:7]), [])
        self.assertEqual(parser.feed(payload[7:]), [[10.0, 20.0]])


    def test_ignore_garbage_before_next_complete_frame(self):
        parser = VofaJustFloatParser()

        frames = parser.feed(b"noise" + VOFA_TAIL + frame(4.0))

        self.assertEqual(frames, [[4.0]])


    def test_drop_payload_with_non_float_length(self):
        parser = VofaJustFloatParser()

        frames = parser.feed(b"\x01\x02" + VOFA_TAIL + frame(5.0))

        self.assertEqual(frames, [[5.0]])


if __name__ == "__main__":
    unittest.main()
```

- [ ] **Step 2: Run parser tests to verify they fail**

Run: `python -m unittest tests.imu_vofa_capture.test_vofa_protocol -v`

Expected: import failure for `tools.imu_vofa_capture.vofa_protocol`.

- [ ] **Step 3: Implement minimal parser**

```python
import struct
from typing import List


VOFA_TAIL = b"\x00\x00\x80\x7f"


class VofaJustFloatParser:
    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, chunk: bytes) -> List[List[float]]:
        self._buffer.extend(chunk)
        frames: List[List[float]] = []

        while True:
            tail_index = self._buffer.find(VOFA_TAIL)
            if tail_index < 0:
                self._trim_buffer()
                break

            payload = bytes(self._buffer[:tail_index])
            del self._buffer[:tail_index + len(VOFA_TAIL)]

            if len(payload) == 0 or len(payload) % 4 != 0:
                continue

            count = len(payload) // 4
            frames.append(list(struct.unpack("<" + "f" * count, payload)))

        return frames

    def _trim_buffer(self) -> None:
        if len(self._buffer) > 4096:
            del self._buffer[:-3]
```

- [ ] **Step 4: Run parser tests to verify they pass**

Run: `python -m unittest tests.imu_vofa_capture.test_vofa_protocol -v`

Expected: all four tests pass.

## Task 2: Capture Model and CSV

**Files:**
- Create: `tools/imu_vofa_capture/capture_model.py`
- Test: `tests/imu_vofa_capture/test_capture_model.py`

- [ ] **Step 1: Write failing model tests**

```python
import csv
import tempfile
import unittest
from pathlib import Path

from tools.imu_vofa_capture.capture_model import EXPECTED_FIELDS, CaptureRecord, write_csv


class CaptureModelTest(unittest.TestCase):
    def test_expected_field_count_matches_firmware_frame(self):
        self.assertEqual(len(EXPECTED_FIELDS), 36)
        self.assertEqual(
            EXPECTED_FIELDS[:7],
            [
                "att_yaw",
                "yis_yaw",
                "yaw_error",
                "att_roll",
                "yis_roll",
                "att_pitch",
                "yis_pitch",
            ],
        )


    def test_write_csv_with_named_fields(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            output = Path(temp_dir) / "capture.csv"
            values = [float(i) for i in range(36)]
            records = [CaptureRecord(pc_time_s=1.5, sample_index=7, values=values)]

            write_csv(output, records)

            with output.open("r", newline="") as handle:
                rows = list(csv.DictReader(handle))

        self.assertEqual(rows[0]["pc_time_s"], "1.500000")
        self.assertEqual(rows[0]["sample_index"], "7")
        self.assertEqual(rows[0]["frame_float_count"], "36")
        self.assertEqual(rows[0]["att_yaw"], "0.000000")
        self.assertEqual(rows[0]["yis_pitch"], "6.000000")


    def test_write_csv_with_mismatched_field_count(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            output = Path(temp_dir) / "capture.csv"
            records = [CaptureRecord(pc_time_s=2.0, sample_index=1, values=[9.0, 8.0])]

            write_csv(output, records)

            with output.open("r", newline="") as handle:
                rows = list(csv.DictReader(handle))

        self.assertEqual(rows[0]["frame_float_count"], "2")
        self.assertEqual(rows[0]["field_00"], "9.000000")
        self.assertEqual(rows[0]["field_01"], "8.000000")


if __name__ == "__main__":
    unittest.main()
```

- [ ] **Step 2: Run model tests to verify they fail**

Run: `python -m unittest tests.imu_vofa_capture.test_capture_model -v`

Expected: import failure for `tools.imu_vofa_capture.capture_model`.

- [ ] **Step 3: Implement model and CSV writer**

```python
import csv
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List


EXPECTED_FIELDS = [
    "att_yaw", "yis_yaw", "yaw_error", "att_roll", "yis_roll", "att_pitch", "yis_pitch",
    "gyro_bias_ready", "gyro_bias_x_dps", "gyro_bias_y_dps", "gyro_bias_z_dps",
    "raw_gyro_x_dps", "raw_gyro_y_dps", "raw_gyro_z_dps", "raw_gyro_norm_dps",
    "used_gyro_x_dps", "used_gyro_y_dps", "used_gyro_z_dps",
    "acc_trust", "static_time_s",
    "acc_error_x", "acc_error_y", "acc_error_z",
    "corr_x", "corr_y", "corr_z", "corr_dot_g",
    "final_gyro_x_dps", "final_gyro_y_dps", "final_gyro_z_dps",
    "raw_acc_x", "raw_acc_y", "raw_acc_z",
    "imu_temp_c", "update_rate_hz", "yis_euler_valid",
]


@dataclass(frozen=True)
class CaptureRecord:
    pc_time_s: float
    sample_index: int
    values: List[float]


def field_names_for_count(count: int) -> List[str]:
    if count == len(EXPECTED_FIELDS):
        return list(EXPECTED_FIELDS)
    return [f"field_{index:02d}" for index in range(count)]


def write_csv(path: Path, records: Iterable[CaptureRecord]) -> None:
    record_list = list(records)
    max_count = max((len(record.values) for record in record_list), default=len(EXPECTED_FIELDS))
    value_fields = field_names_for_count(max_count)
    headers = ["pc_time_s", "sample_index", "frame_float_count", *value_fields]

    with Path(path).open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=headers)
        writer.writeheader()
        for record in record_list:
            row = {
                "pc_time_s": f"{record.pc_time_s:.6f}",
                "sample_index": str(record.sample_index),
                "frame_float_count": str(len(record.values)),
            }
            names = field_names_for_count(len(record.values))
            for name, value in zip(names, record.values):
                row[name] = f"{value:.6f}"
            writer.writerow(row)
```

- [ ] **Step 4: Run model tests to verify they pass**

Run: `python -m unittest tests.imu_vofa_capture.test_capture_model -v`

Expected: all three tests pass.

## Task 3: Tkinter Serial App

**Files:**
- Create: `tools/imu_vofa_capture/app.py`
- Create: `tools/imu_vofa_capture/requirements.txt`

- [ ] **Step 1: Create app with serial controls and capture flow**

```python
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
            self.output.put(("error", str(exc)))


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

        for variable in [self.status_var, self.frame_var, self.rate_var, self.capture_var, self.delta_var]:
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
        names = EXPECTED_FIELDS if len(values) == len(EXPECTED_FIELDS) else [
            f"field_{index:02d}" for index in range(len(values))
        ]
        for name, value in zip(names, values):
            self.field_text.insert("end", f"{name}: {value:.6f}\n")


def main() -> None:
    app = CaptureApp()
    app.mainloop()


if __name__ == "__main__":
    main()
```

- [ ] **Step 2: Add runtime requirements**

```text
pyserial>=3.5
```

- [ ] **Step 3: Launch GUI smoke test**

Run: `python tools/imu_vofa_capture/app.py`

Expected: Tkinter window opens with serial controls. Hardware is not required for this smoke test.

## Task 4: README

**Files:**
- Create: `tools/imu_vofa_capture/README.md`

- [ ] **Step 1: Add usage instructions**

```markdown
# IMU VOFA Capture

Python/Tkinter upper-computer tool for capturing the STM32 USART3 VOFA JustFloat stream.

## Install

```powershell
cd C:\Users\QYYF000029\Desktop\work\imu\YIS
python -m pip install -r tools\imu_vofa_capture\requirements.txt
```

## Run

```powershell
python tools\imu_vofa_capture\app.py
```

## Test Flow

1. Select the STM32 VOFA COM port.
2. Use baud `115200`.
3. Click `Connect`.
4. Confirm frame count and yaw/roll/pitch deltas are updating.
5. Click `Start Test`.
6. Move or hold the IMU through the test case.
7. Click `Stop Test`.
8. Send the saved `imu_test_YYYYMMDD_HHMMSS.csv` file for attitude comparison.

The CSV stores one row per VOFA frame. It includes both local `IMU_Attitude` values and YIS106 values, plus gyro, accel, trust, correction, and timing diagnostics.
```

## Task 5: Final Verification

**Files:**
- No new files.

- [ ] **Step 1: Run all Python tests**

Run: `python -m unittest discover -s tests\imu_vofa_capture -v`

Expected: all tests pass.

- [ ] **Step 2: Check the app imports**

Run: `python -m py_compile tools/imu_vofa_capture/app.py tools/imu_vofa_capture/vofa_protocol.py tools/imu_vofa_capture/capture_model.py`

Expected: command exits with status 0.

- [ ] **Step 3: Inspect working tree for intended files**

Run: `git -c safe.directory=C:/Users/QYYF000029/Desktop/work/imu -C .. status --short -- YIS/tools/imu_vofa_capture YIS/tests/imu_vofa_capture YIS/docs/superpowers/plans/2026-06-24-imu-vofa-capture.md`

Expected: only the new tool, tests, and plan file are listed.
