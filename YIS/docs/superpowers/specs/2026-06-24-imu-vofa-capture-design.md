# IMU VOFA Capture Tool Design

## Goal

Build a small Windows-friendly Python upper-computer tool for collecting one UART stream from the STM32 firmware. The firmware sends VOFA JustFloat frames containing both the YIS106 reference attitude and the local `IMU_Attitude` result. The tool records a test interval and saves the data so the attitude error can be analyzed later.

## Scope

- Single serial port input.
- VOFA JustFloat receive protocol: little-endian `float32` values followed by frame tail `00 00 80 7F`.
- Tkinter GUI with serial controls, test controls, and live status.
- CSV export when a test ends.
- The current firmware 36-float `vofa_data()` field order is the expected capture schema.

Out of scope:

- Live plotting.
- Multi-port synchronization.
- Binary log format.
- Automatic attitude-quality diagnosis inside the GUI.

## Architecture

The tool will be a Python app under a new `tools/imu_vofa_capture/` directory.

Main components:

- `vofa_protocol.py`: parse byte streams into VOFA JustFloat frames.
- `capture_model.py`: define expected field names, frame records, and CSV writing.
- `app.py`: Tkinter GUI and serial read loop.

The GUI keeps serial IO off the UI thread. A background reader thread reads bytes from `pyserial`, feeds the parser, and sends parsed frames to the Tkinter thread through a queue.

## Data Flow

1. User selects COM port and baud rate. Default baud is `115200` for current USART3 output.
2. User connects.
3. Background reader receives bytes and parses complete VOFA frames.
4. GUI updates live values from every valid frame.
5. When "Start Test" is pressed, the app clears the current capture buffer and starts appending records.
6. When "Stop Test" is pressed, the app writes a CSV file named `imu_test_YYYYMMDD_HHMMSS.csv`.

Each CSV row includes:

- `pc_time_s`
- `sample_index`
- `frame_float_count`
- named float fields from the current firmware output

## Initial Field Set

The firmware should emit fields in this order:

1. `att_yaw`
2. `yis_yaw`
3. `yaw_error`
4. `att_roll`
5. `yis_roll`
6. `att_pitch`
7. `yis_pitch`
8. `gyro_bias_ready`
9. `gyro_bias_x_dps`
10. `gyro_bias_y_dps`
11. `gyro_bias_z_dps`
12. `raw_gyro_x_dps`
13. `raw_gyro_y_dps`
14. `raw_gyro_z_dps`
15. `raw_gyro_norm_dps`
16. `used_gyro_x_dps`
17. `used_gyro_y_dps`
18. `used_gyro_z_dps`
19. `acc_trust`
20. `static_time_s`
21. `acc_error_x`
22. `acc_error_y`
23. `acc_error_z`
24. `corr_x`
25. `corr_y`
26. `corr_z`
27. `corr_dot_g`
28. `final_gyro_x_dps`
29. `final_gyro_y_dps`
30. `final_gyro_z_dps`
31. `raw_acc_x`
32. `raw_acc_y`
33. `raw_acc_z`
34. `imu_temp_c`
35. `update_rate_hz`
36. `yis_euler_valid`

This matches the current 36-float output shape in `main.c`.

## Error Handling

- If the serial port cannot open, show the exception in the status area.
- If the port disconnects during capture, stop reading and keep already captured samples in memory.
- If a frame has a different float count from the expected field set, still display/save it with `field_00`, `field_01`, etc. and include `frame_float_count`.
- If no samples were captured, "Stop Test" reports that no file was saved.

## Testing

Parser and CSV behavior will be covered with Python tests:

- Parse one complete VOFA frame.
- Parse fragmented frames split across reads.
- Ignore garbage before a frame.
- Save CSV with expected headers and values.
- Save mismatched float counts without crashing.

GUI behavior will be verified manually by launching the app and confirming it opens. Full serial testing needs hardware or a loopback/simulated sender.

## Acceptance Criteria

- The app can connect to one selected COM port.
- Live frame count and current yaw/roll/pitch deltas update when VOFA frames arrive.
- Start/Stop captures only the selected interval.
- Stop saves a CSV with stable field names.
- Parser tests pass locally.
