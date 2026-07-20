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
