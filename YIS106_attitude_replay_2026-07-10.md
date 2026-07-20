# YIS106 attitude replay notes - 2026-07-10

## Data

CSV:

`C:\Users\QYYF000029\Desktop\YIS106+attitude.csv`

Detected fields:

```text
I0      time_s
I1-I3   accel_x/y/z, approximately m/s^2
I4-I6   gyro_x/y/z, deg/s
I7-I10  YIS106 reference quaternion
I11-I14 current firmware/output quaternion
```

Data quality:

```text
rows: 19767
nominal rate: 200 Hz
segment 0: line 2-812, 4.05 s
segment 1: line 813-19768, 94.775 s
note: timestamp jumps from 21.895 s back to 0.0 s at line 813, so replay must split segments
```

Replay tool:

`C:\Users\QYYF000029\Desktop\work\imu\YIS\tools\attitude_csv_replay.c`

The replay tool links against the current C `imu_attitude.c`. It does not reimplement the filter in Python.

## Meaning of baseline

`baseline` means the current default C algorithm and parameters:

```text
kp=3.0
ki=0.03
integral_limit=0.2
gyro_deadband_dps=0.08
current acc_trust logic
current startup/static gyro bias logic
current quaternion update path
```

It is the reference point for judging candidate changes.

## Main baseline result

```text
case                         quat_p95  roll_p95  pitch_p95  yaw_p95  max_quat
CSV recorded output           2.733     1.629     1.859      2.251    3.385
current C replay baseline     2.485     1.588     1.823      2.051    3.085
```

The replay result is slightly better than the recorded CSV output, likely because the captured firmware and the current local source are not exactly identical or initialization/output details differ.

## Candidates tried

```text
candidate                    quat_p95  roll_p95  pitch_p95  yaw_p95  result
deadband=0                   3.177     1.576     1.802      3.005    reject
kp=2.0                       2.562     1.435     1.649      2.398    reject: yaw worse
kp=4.0                       3.130     1.707     1.934      2.741    reject
ki=0                         2.484     1.588     1.823      2.051    same as baseline
pure gyro exp-map            8.241     4.014     3.250      7.386    much worse
```

acc trust candidates:

```text
candidate                    quat_p95  roll_p95  pitch_p95  yaw_p95  note
baseline                     2.485     1.588     1.823      2.051
acc_trust conservative       3.654     1.010     1.186      3.598    roll/pitch better, yaw bad
acc_trust mid conservative   2.951     1.352     1.607      2.774    not enough
acc_trust wide               6.825     1.883     2.135      6.645    bad
```

bias/static candidates:

```text
candidate                    quat_p95  roll_p95  pitch_p95  yaw_p95  result
static stricter              2.485     1.588     1.823      2.051    no useful change
yaw bias slower              2.485     1.588     1.823      2.051    no useful change
yaw bias faster              2.485     1.588     1.823      2.051    no useful change
startup bias 0.5 s           6.769     1.631     1.906      6.540    bad
startup bias 2.0 s           2.485     1.588     1.823      2.051    no useful change
startup bias threshold 2dps  2.593     1.590     1.824      2.207    worse
startup bias threshold 10dps 7.454     1.687     2.019      7.189    bad
```

gyro scale candidates:

```text
candidate                    effect
gz scale 0.99 / 1.01         very bad yaw drift
gyro xyz scale 0.99 / 1.01   very bad yaw drift
gz scale 0.999 / 1.001       worse than baseline
```

Do not assume the current dominant error is a simple gyro scale problem.

## Error diagnosis

Baseline signed mean error:

```text
roll  +0.315 deg
pitch -0.955 deg
yaw   -0.514 deg
```

Static-like subset:

```text
n=3465
roll signed mean  -0.054 deg
pitch signed mean -0.697 deg
yaw signed mean   -1.153 deg
```

Dynamic-like subset:

```text
n=13770
roll signed mean  +0.393 deg
pitch signed mean -1.013 deg
yaw signed mean   -0.391 deg
```

Interpretation:

- pitch has a consistent offset in static and dynamic data;
- roll offset is not as consistent;
- yaw offset is not safe to use in 6-axis mode because yaw is not absolutely observable.

Worst 1-second windows:

```text
t=23.145..24.145: mean_quat=2.873, mean_yaw=2.388
t=56.145..57.145: mean_quat=2.864, mean_pitch=2.247
```

There are at least two error modes: a yaw-heavy dynamic window and a pitch-heavy window.

## Useful candidate

Static pitch-only offset:

```text
pitch_offset=+0.697 deg
quat_p95  2.485 -> 2.248
pitch_p95 1.823 -> 1.127
yaw_p95   2.051 -> 2.051
max_quat  3.085 -> 2.898
```

Global pitch-only offset, optimistic because it uses the whole reference segment:

```text
pitch_offset=+0.955 deg
quat_p95  2.485 -> 2.201
pitch_p95 1.823 -> 1.000
yaw_p95   2.051 -> 2.051
```

Pitch offset sweep:

```text
offset_deg  mean_quat  quat_p95  max_quat  pitch_p95
0.850       1.390      2.211     2.920     1.037
0.955       1.384      2.201     2.939     1.000
1.000       1.383      2.197     2.948     1.041
1.050       1.385      2.196     2.960     1.089
```

The sweep has plateaued. Do not micro-tune the offset; implement a calibration procedure instead.

## Stop condition

Further global constant tuning is not useful on this CSV:

- kp/ki/deadband/acc_trust changes produce tradeoffs or regressions;
- gyro scale changes are clearly wrong for this data;
- yaw offset is not physically justified for 6-axis;
- pitch offset is the only clear win, and its value has plateaued.

## Recommended next step

Implement a real static pitch installation calibration:

1. Collect a stable static segment.
2. Estimate roll/pitch installation offset from that segment.
3. Apply only roll/pitch compensation to output or initialization.
4. Do not apply yaw constant offset in 6-axis mode.
5. Validate on a fresh CSV before porting to embedded firmware.

For firmware, keep the current baseline filter parameters for now:

```text
kp=3.0
ki=0.03
gyro_deadband_dps=0.08
current acc_trust
current gyro bias logic
```

## Firmware trial implemented

2026-07-10 implemented a first firmware-side pitch-only output calibration in:

- `C:\Users\QYYF000029\Desktop\work\imu\YIS\YIS106+stm32f405_imu\MDK-ARM\imu_attitude.h`
- `C:\Users\QYYF000029\Desktop\work\imu\YIS\YIS106+stm32f405_imu\MDK-ARM\imu_attitude.c`
- `C:\Users\QYYF000029\Desktop\work\imu\YIS\YIS106+stm32f405_imu\Core\Src\main.c`

Implementation notes:

- internal filter quaternion `q0..q3` remains the baseline integration state;
- added `output_q0..output_q3`, generated from output Euler angles after offsets;
- `main.c` now uses `IMU_Attitude_AlignPitch()` on first valid YIS106 Euler reference;
- VOFA now emits `output_q0..output_q3` for the local algorithm columns;
- no roll offset and no yaw offset are applied in this trial.

Verification:

```text
tests/imu_attitude/*.c: all 5 tests passed
attitude_csv_replay.c: compiled successfully against modified imu_attitude.c
```

Next data collection should compare the new emitted algorithm quaternion against YIS106. If the fresh CSV improves mainly in pitch/quat error without yaw regression, replace first-frame pitch alignment with a stable static-segment pitch calibration.

## Fresh firmware CSV after pitch-only output trial

CSV:

`C:\Users\QYYF000029\Desktop\YIS106+attitude.csv`

File timestamp: 2026-07-10 17:06:52

Data:

```text
rows=23099
duration=115.490 s
columns=15
I0      time_s
I1-I3   accel_x/y/z
I4-I6   gyro_x/y/z
I7-I10  YIS106 q0/q1/q2/q3
I11-I14 firmware emitted output_q0/output_q1/output_q2/output_q3
```

Recorded firmware output vs YIS106:

```text
quat mean=1.777 p95=5.083 max=5.668 deg
roll p95=2.190 deg
pitch p95=1.787 deg
yaw p95=5.164 deg
signed_mean roll=+0.311 pitch=+0.276 yaw=-1.199 deg
```

Time split:

```text
start 0-5 s:
  quat mean=0.276 p95=0.413
  roll p95=0.344 pitch p95=0.228 yaw p95=0.232

start 5-20 s:
  quat mean=0.497 p95=0.814
  roll p95=0.329 pitch p95=0.694 yaw p95=0.606

middle 20-90 s:
  quat mean=1.269 p95=3.275
  roll p95=2.345 pitch p95=1.856 yaw p95=3.733

end last 5 s:
  quat mean=5.110 p95=5.662
  roll p95=0.748 pitch p95=0.271 yaw p95=5.618
```

Interpretation:

- The emitted 15-column VOFA format is valid for comparing final firmware output against YIS106.
- Pitch-only output calibration did not cause the dominant failure; pitch is small in the final static segment.
- The dominant failure in this fresh CSV is accumulated yaw drift after motion. Worst 1-second windows are around `t=109.8..111.2 s`, with mean quaternion error about `5.6 deg`, almost entirely yaw.
- Because yaw is not observable from 6-axis accel+gyro alone, do not add a constant yaw reference offset. The next useful data collection should expose internal `q0..q3`, `output_q0..q3`, gyro bias, `acc_trust`, and `static_time_s` so yaw drift can be traced to gyro bias/update behavior rather than only final output error.

## Fresh 17-column yaw comparison CSV

CSV:

`C:\Users\QYYF000029\Desktop\YIS106+attitude.csv`

File timestamp: 2026-07-10 17:16:12

This capture includes:

```text
I15 = yis_data.yaw
I16 = imu_attitude.yaw
```

Direct yaw-field comparison:

```text
rows=12018
duration=60.085 s

all:
  yaw_error start=-0.001 deg end=-3.190 deg
  yaw_error p95_abs=3.191 deg max_abs=3.214 deg
  quat_error mean=2.197 deg p95=3.213 deg
  roll_p95=0.426 deg pitch_p95=0.370 deg

start 0-5 s:
  yaw_error end=-0.201 deg
  quat_error p95=0.281 deg

end last 5 s:
  YIS yaw -0.368 -> -0.372 deg
  attitude yaw -3.559 -> -3.562 deg
  yaw_error mean=-3.183 deg
  yaw_error p95_abs=3.195 deg
  roll_p95=0.039 deg pitch_p95=0.255 deg
```

Interpretation:

- The human-observed result and telemetry agree: YIS106 yaw is effectively stable in the final static segment.
- The local 6-axis attitude yaw has accumulated about `-3.19 deg` relative drift over 60 s.
- Final quaternion error is almost entirely yaw; roll/pitch are small.
- Approximate residual yaw-rate error over the whole capture is `3.19 / 60.085 = 0.053 deg/s`, but most of the growth happens during/after motion, so the next diagnosis should log gyro bias and used gyro, not tune pitch.

Additional root-cause notes:

- Offline replay of the same C algorithm reproduces the firmware result almost exactly:
  - recorded firmware yaw signed mean `-2.158 deg`
  - replay current C yaw signed mean `-2.159 deg`
- Therefore the yaw gap is not a VOFA/output-format problem and is not mainly an MCU timing problem.
- `gyro_only_expmap` on the same raw gyro has much lower yaw error (`yaw p95=1.154 deg`) but unusable roll/pitch (`roll p95=7.980 deg`, `pitch p95=5.889 deg`).
- This means the raw z gyro is not the only source of the `3.19 deg` final yaw gap. The current accelerometer roll/pitch feedback path improves tilt but couples into the unobservable 6-axis yaw state during motion.
- Final static raw gyro is small (`gz mean about 0.011 dps` over the last 5 s), so the error is mostly accumulated during motion and then held, not rapidly drifting at rest.

Next algorithm candidate should be a yaw-preserving tilt correction or an invariant/tilt-only correction path: use accelerometer to correct gravity direction without rotating the free yaw gauge. Do not tune pitch offset or add yaw constant offset for this failure.

## Gyro-yaw output gauge trial

Implemented and replayed a minimal output-layer candidate:

- internal `q0..q3` still uses the current accel/gyro fusion;
- independent `gyro_yaw_q0..gyro_yaw_q3` integrates raw gyro only;
- output quaternion uses current fused roll/pitch plus independent gyro yaw;
- `attitude_csv_replay.c` now evaluates `output_q0..output_q3`, matching firmware output.

Fresh 60 s CSV result:

```text
recorded firmware before this change:
  quat_p95=3.213 deg
  roll_p95=0.426 deg
  pitch_p95=0.370 deg
  yaw_p95=3.210 deg
  signed yaw mean=-2.158 deg

replay current C after gyro-yaw output gauge:
  quat_p95=1.126 deg
  roll_p95=0.510 deg
  pitch_p95=0.395 deg
  yaw_p95=1.069 deg
  signed yaw mean=-0.166 deg

candidate_current_tilt_gyro_yaw:
  quat_p95=1.238 deg
  roll_p95=0.423 deg
  pitch_p95=0.382 deg
  yaw_p95=1.154 deg
  signed yaw mean=-0.171 deg
```

Interpretation:

- This confirms the earlier diagnosis: preserving the yaw gauge largely removes the 3 deg yaw gap while keeping roll/pitch small.
- The output-layer implementation is slightly different from the offline candidate because it uses the firmware output path and pitch offset handling.
- Remaining max yaw/quaternion error near 5 deg is a short dynamic outlier; p95 is much better and final static yaw should be visibly closer.

Verification:

```text
Python tests: 7 passed
C imu_attitude tests: 6 passed
Replay executable run with elevated permission because Windows Application Control blocked normal execution.
```

## Fresh firmware CSV after gyro-yaw output gauge

CSV:

`C:\Users\QYYF000029\Desktop\YIS106+attitude.csv`

File timestamp: 2026-07-10 17:38:44

The file still contains one stale invalid row and one stale 0.035 s segment from the previous capture. The main valid capture is:

```text
seg1: lines 11-14349
n=14339
t=0.705..72.395 s
duration=71.690 s
```

Main segment result:

```text
YIS yaw:      +0.005 -> -4.952 deg
attitude yaw: -0.014 -> -6.439 deg
yaw error:    -0.019 -> -1.487 deg

quat mean=2.003 deg
quat p95=6.448 deg
roll p95=0.997 deg
pitch p95=0.704 deg
yaw p95_abs=6.071 deg

first 5 s:
  yaw error -0.019 -> -0.123 deg
  quat p95=0.198 deg

last 5 s:
  yaw error -1.352 -> -1.487 deg
  quat p95=1.537 deg
```

Interpretation:

- The final static yaw error is much smaller than the previous `~10 deg` / `~18 deg` captures.
- The output-gauge idea improved the end-state drift but does not fully solve high-dynamic transient yaw error.
- The full-segment p95 is dominated by a short fast-motion/wrap-heavy window around `t=56.7..58.4 s`, where yaw error spikes up to about `26.8 deg`.
- Next work should focus on high-dynamic handling and angle-wrap/outlier diagnostics, not on static yaw drift alone.

## Gyro-yaw bias replay and firmware update

CSV main segment was cleaned from the latest desktop capture to avoid stale rows:

```text
source: C:\Users\QYYF000029\Desktop\YIS106+attitude.csv
main segment: original lines 11-14349
n=14339
t=0.705..72.395 s
duration=71.690 s
```

Offline candidates added to `tools/attitude_csv_replay.c`:

```text
candidate_current_tilt_gyro_yaw_bias_vs_yis
candidate_current_tilt_gyro_yaw_limit700_vs_yis
candidate_current_tilt_gyro_yaw_bias_limit700_vs_yis
```

Result before porting to firmware:

```text
case                                      quat_p95  yaw_p95  max_quat  result
recorded firmware output                  6.447     6.100    28.882    old capture output
replay current C before bias port          6.287     5.965    28.350    raw gyro-yaw output
candidate gyro-yaw + bias                  2.368     2.069     4.727    good
candidate gyro-yaw + 700 dps limit        32.665    32.607   179.483    reject
candidate bias + 700 dps limit            29.709    29.580   179.617    reject
```

Interpretation:

- The useful change is not high-gyro clipping. A 700 dps vector-norm clamp removes real fast rotation and causes huge yaw/quaternion errors.
- The useful change is to integrate the independent gyro-yaw gauge with `raw_gyro - gyro_bias`.
- This is physically reasonable: yaw is still not corrected by accelerometer feedback, but the free yaw gauge should not keep integrating a known gyro zero bias.

Firmware change:

```text
imu_attitude.c now calls integrate_gyro_yaw_quat() with:
  raw_wx - att->gyro_bias[0]
  raw_wy - att->gyro_bias[1]
  raw_wz - att->gyro_bias[2]
```

After porting, default `replay_current_c_aligned_vs_yis` on the cleaned main segment:

```text
quat mean=1.168 p95=2.314 max=4.625 deg
roll p95=0.990 deg
pitch p95=0.734 deg
yaw mean=0.965 p95=2.041 max=4.138 deg
```

Compared with the recorded firmware output from the same CSV:

```text
quat_p95 6.447 -> 2.314 deg
yaw_p95  6.100 -> 2.041 deg
max_quat 28.882 -> 4.625 deg
```

Worst 1 s windows after the firmware change are no longer 10+ deg yaw failures:

```text
t=56.905..57.905 mean_quat=2.493 mean_yaw=1.695
t=57.005..58.005 mean_quat=2.476 mean_yaw=1.632
```

Regression tests added:

```text
tests/imu_attitude/test_gyro_yaw_uses_bias.c
```

This test reproduces the old failure with a static `0.5 dps` z gyro bias: before the fix `gyro_yaw_raw` drifted to about `1.497 deg` after 3 s; after the fix it stays under the `0.8 deg` threshold once initial bias is established.

Verification:

```text
Python tests: attitude replay candidates, VOFA capture/process/replay/protocol/firmware replay, ICM45686 port all passed.
C IMU tests: all tests passed; two exe runs required isolated rerun because Windows Application Control intermittently blocked generated binaries.
Replay cleaned main segment: compiled and ran successfully.
```

## 18:03 CSV after bias-corrected gyro-yaw firmware

CSV:

```text
C:\Users\QYYF000029\Desktop\YIS106+attitude.csv
LastWriteTime: 2026-07-10 18:03:09
```

The file was appended rather than cleared. Valid segments:

```text
seg0: lines 2-29, rows=28, t=72.400..72.535 s, stale tail
seg1: lines 30-11895, rows=11866, t=1.205..60.530 s, duration=59.325 s
```

Replay on cleaned `seg1`:

```text
recorded_firmware_algo_vs_yis:
  quat mean=11.337 p95=45.352 max=46.560 deg
  roll p95=36.647 deg
  pitch p95=15.500 deg
  yaw p95=27.368 deg

replay_current_c_aligned_vs_yis:
  quat mean=11.308 p95=45.312 max=46.548 deg
  roll p95=36.672 deg
  pitch p95=15.455 deg
  yaw p95=27.321 deg
```

Interpretation:

- Recorded firmware output and current-source replay match closely, so this is not a VOFA parsing issue and not an old-firmware mismatch.
- The algorithm is acceptable before the extreme motion: 5 s windows before about `t=41 s` have quat p95 roughly `0.9..3.7 deg`.
- The failure starts during `t=41..51 s`, where raw motion exceeds the reliable sensor range and 6-axis assumptions:
  - gyro norm p95 about `2300 dps`;
  - several gyro axes hit the fixed `±2147.484 dps` boundary;
  - acceleration norm reaches about `82.6 m/s^2`, with acc deviation p95 around `68.6 m/s^2`.
- After this saturated/high-impact motion, final static error remains large:
  - YIS Euler about `(roll=3.47, pitch=-2.03, yaw=20.69)`;
  - local output about `(roll=41.61, pitch=0.86, yaw=-6.79)`;
  - difference about `(roll=+38.14, pitch=+2.90, yaw=-27.48)`.

Conclusion:

- Do not tune `kp`, `ki`, deadband, pitch offset, or yaw bias for this CSV. The root issue is saturated/invalid inertial input during the fast shake.
- A 6-axis algorithm cannot reliably reconstruct the missed rotation after gyro clipping.
- Next validation should either keep motion below the gyro range or configure/use a higher-range gyro. If high-impact/high-speed motion is required, log saturation flags and mark attitude invalid/reinitialize after the event.

## Fast tilt recovery after saturation

Firmware change:

```text
Files:
  YIS/YIS106+stm32f405_imu/MDK-ARM/imu_attitude.h
  YIS/YIS106+stm32f405_imu/MDK-ARM/imu_attitude.c
```

Added state:

```text
attitude_unreliable
tilt_recovery_static_time_s
```

Trigger and recovery logic:

```text
if any gyro axis reaches about 2000 dps:
  attitude_unreliable = true

while attitude_unreliable:
  wait until:
    raw and bias-corrected gyro norm < 2 dps
    acceleration norm is within 5% of the learned 1g reference
    condition holds for 0.35 s

then:
  rebuild internal roll/pitch from accelerometer
  preserve current yaw base
  clear integral and gyro history
  clear attitude_unreliable
```

Regression test:

```text
tests/imu_attitude/test_tilt_recovers_after_saturation.c
```

This test creates a large roll error with saturated gyro and invalid acceleration, then feeds stable 1g and zero gyro. The fixed algorithm must recover roll/pitch to within 5 deg and clear `attitude_unreliable`.

Replay on the 18:03 cleaned main segment after this firmware change:

```text
replay_current_c_aligned_vs_yis:
  quat mean=9.318 p95=40.837 max=44.746 deg
  roll p95=26.473 deg
  pitch p95=15.455 deg
  yaw p95=27.357 deg

static_like subset:
  roll p95 improved from about 37.6 deg to 8.9 deg
```

Interpretation:

- The change helps the stopped/static recovery path; roll no longer remains fully stuck after saturation.
- It cannot recover yaw lost during gyro clipping; 6-axis accel cannot observe yaw.
- Full-segment p95 remains high because the saturated/high-impact interval itself is still invalid data and occupies enough samples to affect p95.
