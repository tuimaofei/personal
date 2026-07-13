# Dual-IMU VOFA JustFloat columns

USART3 uses 921600 baud and emits 60 little-endian floats followed by `00 00 80 7F` at 100 Hz.

| Index | Name/unit |
|---:|---|
|0-2|`mcu_time_s`, `icm_time_s`, `yis_time_s` (s)|
|3-5|`icm_accel_x/y/z` (m/s2)|
|6-8|`icm_gyro_x/y/z_dps` (deg/s)|
|9-11|`yis_accel_x/y/z` (m/s2)|
|12-14|`yis_gyro_x/y/z_dps` (deg/s)|
|15-18|`yis_reference_q0..q3`|
|19-22|`icm_algorithm_q0..q3`|
|23-26|`yis_algorithm_q0..q3`|
|27-29|`icm_gyro_bias_x/y/z_dps`|
|30-32|`yis_gyro_bias_x/y/z_dps`|
|33-34|ICM/YIS `acc_trust`|
|35-36|ICM/YIS `update_dt_s`|
|37-38|ICM/YIS `update_rate_hz`|
|39|status bits: bit0 ICM online, bit1 both algorithms initialized, bit2 ICM attitude unreliable, bit3 YIS attitude unreliable, bit4 ICM algorithm initialized, bit5 YIS algorithm initialized|
|40-41|ICM/YIS valid sample counts|
|42-47|ICM not-ready, SPI-error, all-zero, all-FF, same-frame, retry counts|
|48-50|YIS invalid aggregate, timestamp-fallback, duplicate counts|
|51-52|ICM initialization attempt/failure counts|
|53-54|ICM first/confirmation WHO_AM_I reads (`0xE9` expected)|
|55-58|ICM failed register, expected value, actual value, HAL SPI error code|
|59|ICM `ACCEL_CONFIG0` value before configuration (`0x06` cold-start or `0x25` already configured)|

## Labeled capture

Keep both sensors rigid and axes aligned. Record: static 10 s; positive X rotation and return; positive Y rotation and return; positive Z rotation and return; static 10 s. Do not overwrite the raw CSV. This capture estimates axis sign/order, timing offset, gyro bias, scale difference, and a fixed installation rotation. A separate capture is required for validation.
