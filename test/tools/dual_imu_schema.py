"""Fixed 56-float VOFA/CSV contract for triple-IMU captures."""
FLOAT_COUNT=56
JUSTFLOAT_TAIL=b"\x00\x00\x80\x7f"
CSV_HEADER=[
"icm45686_pitch","icm45686_yaw","icm45686_roll",
"icm42688_pitch","icm42688_yaw","icm42688_roll",
"yis_algorithm_pitch","yis_algorithm_yaw","yis_algorithm_roll",
"yis_reference_pitch","yis_reference_yaw","yis_reference_roll","mcu_time_s",
"icm45686_sender_time_s","icm45686_receive_time_s","icm45686_sequence",
"icm42688_sender_time_s","icm42688_receive_time_s","icm42688_sequence",
"yis_sender_time_s","yis_receive_time_s","yis_sequence",
"icm45686_accel_x","icm45686_accel_y","icm45686_accel_z","icm45686_gyro_x_dps","icm45686_gyro_y_dps","icm45686_gyro_z_dps",
"icm42688_accel_x","icm42688_accel_y","icm42688_accel_z","icm42688_gyro_x_dps","icm42688_gyro_y_dps","icm42688_gyro_z_dps",
"yis_accel_x","yis_accel_y","yis_accel_z","yis_gyro_x_dps","yis_gyro_y_dps","yis_gyro_z_dps",
"icm45686_initialized","icm42688_initialized","yis_initialized","installation_calibrated",
"icm45686_install_tilt_deg","icm42688_install_tilt_deg","icm45686_install_residual_deg","icm42688_install_residual_deg",
"icm45686_sequence_gaps","icm42688_sequence_gaps","icm45686_timestamp_fallbacks","icm42688_timestamp_fallbacks","yis_timestamp_fallbacks",
"icm45686_unreliable","icm42688_unreliable","yis_unreliable"]
COUNTER_START=48
COUNTER_COLUMNS=CSV_HEADER[48:53]
if len(CSV_HEADER)!=FLOAT_COUNT:raise RuntimeError("triple-IMU schema must contain exactly 56 columns")
