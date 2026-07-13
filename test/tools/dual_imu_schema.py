"""Fixed VOFA JustFloat/CSV contract for dual-IMU captures."""

FLOAT_COUNT = 51
JUSTFLOAT_TAIL = b"\x00\x00\x80\x7f"

CSV_HEADER = [
    "mcu_time_s",
    "icm_time_s",
    "yis_time_s",
    "icm_accel_x",
    "icm_accel_y",
    "icm_accel_z",
    "icm_gyro_x_dps",
    "icm_gyro_y_dps",
    "icm_gyro_z_dps",
    "yis_accel_x",
    "yis_accel_y",
    "yis_accel_z",
    "yis_gyro_x_dps",
    "yis_gyro_y_dps",
    "yis_gyro_z_dps",
    "yis_reference_q0",
    "yis_reference_q1",
    "yis_reference_q2",
    "yis_reference_q3",
    "icm_algorithm_q0",
    "icm_algorithm_q1",
    "icm_algorithm_q2",
    "icm_algorithm_q3",
    "yis_algorithm_q0",
    "yis_algorithm_q1",
    "yis_algorithm_q2",
    "yis_algorithm_q3",
    "icm_gyro_bias_x_dps",
    "icm_gyro_bias_y_dps",
    "icm_gyro_bias_z_dps",
    "yis_gyro_bias_x_dps",
    "yis_gyro_bias_y_dps",
    "yis_gyro_bias_z_dps",
    "icm_acc_trust",
    "yis_acc_trust",
    "icm_update_dt_s",
    "yis_update_dt_s",
    "icm_update_rate_hz",
    "yis_update_rate_hz",
    "status_bits",
    "icm_sample_count",
    "yis_sample_count",
    "icm_not_ready_count",
    "icm_spi_error_count",
    "icm_all_zero_count",
    "icm_all_ff_count",
    "icm_same_sample_count",
    "icm_retry_count",
    "yis_invalid_count",
    "yis_timestamp_fallback_count",
    "yis_duplicate_count",
]

COUNTER_COLUMNS = CSV_HEADER[42:51]

if len(CSV_HEADER) != FLOAT_COUNT:
    raise RuntimeError("dual-IMU schema must contain exactly 51 columns")
