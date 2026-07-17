import unittest

from tools.imu_vofa_capture.process_analysis import Sample
from tools.imu_vofa_capture.replay_analysis import (
    euler_from_quat,
    quat_from_euler,
    replay_records,
    step_quat_delta,
    wrap180,
)


def sample(index, yis_yaw, final_gz_dps, bias_ready=1.0):
    values = {name: 0.0 for name in FIELD_NAMES}
    values.update(
        {
            "yis_yaw": yis_yaw,
            "gyro_bias_ready": bias_ready,
            "final_gyro_z_dps": final_gz_dps,
            "raw_acc_z": 9.80665,
            "update_rate_hz": 200.0,
            "yis_euler_valid": 1.0,
        }
    )
    return Sample(index=index, values=values)


FIELD_NAMES = [
    "att_yaw",
    "yis_yaw",
    "yaw_error",
    "att_roll",
    "yis_roll",
    "att_pitch",
    "yis_pitch",
    "gyro_bias_ready",
    "gyro_bias_x_dps",
    "gyro_bias_y_dps",
    "gyro_bias_z_dps",
    "raw_gyro_x_dps",
    "raw_gyro_y_dps",
    "raw_gyro_z_dps",
    "raw_gyro_norm_dps",
    "used_gyro_x_dps",
    "used_gyro_y_dps",
    "used_gyro_z_dps",
    "acc_trust",
    "static_time_s",
    "acc_error_x",
    "acc_error_y",
    "acc_error_z",
    "corr_x",
    "corr_y",
    "corr_z",
    "corr_dot_g",
    "final_gyro_x_dps",
    "final_gyro_y_dps",
    "final_gyro_z_dps",
    "raw_acc_x",
    "raw_acc_y",
    "raw_acc_z",
    "imu_temp_c",
    "update_rate_hz",
    "yis_euler_valid",
]


class ReplayAnalysisTest(unittest.TestCase):
    def test_quat_euler_roundtrip(self):
        quat = quat_from_euler(12.0, -7.0, 35.0)

        roll, pitch, yaw = euler_from_quat(quat)

        self.assertAlmostEqual(roll, 12.0, places=5)
        self.assertAlmostEqual(pitch, -7.0, places=5)
        self.assertAlmostEqual(yaw, 35.0, places=5)

    def test_delta_step_integrates_constant_yaw_rate(self):
        quat = quat_from_euler(0.0, 0.0, 0.0)

        for _ in range(200):
            quat = step_quat_delta(quat, (0.0, 0.0, 90.0), 0.005)

        _roll, _pitch, yaw = euler_from_quat(quat)
        self.assertAlmostEqual(wrap180(yaw), 90.0, places=3)

    def test_replay_records_reports_candidate_metrics(self):
        records = [sample(0, 0.0, 0.0, bias_ready=0.0)]
        for idx in range(1, 201):
            records.append(sample(idx, idx * 0.45, 90.0, bias_ready=1.0))

        results = replay_records(records, start_index=1, row_rate_hz=200.0)

        self.assertEqual([result.name for result in results], ["linear", "delta", "delta_coning"])
        for result in results:
            self.assertLess(abs(result.yaw_error_end_deg), 0.5)
            self.assertLess(result.yaw_abs_p95_deg, 0.5)


if __name__ == "__main__":
    unittest.main()
