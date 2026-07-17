import tempfile
import unittest
from pathlib import Path

from tools.imu_vofa_capture.firmware_replay import replay_csv


class FirmwareReplayTest(unittest.TestCase):
    def test_replay_csv_runs_imu_attitude_c_on_quaternion_vofa_log(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            csv_path = Path(temp_dir) / "vofa.csv"
            csv_path.write_text(
                "\n".join(
                    [
                        "I0,I1,I2,I3,I4,I5,I6,I7,I8,I9,I10,I11,I12,I13,I14",
                        "0.000,0.000,0.000,9.80665,0.000,0.000,0.000,1.000,0.000,0.000,0.000,1.000,0.000,0.000,0.000",
                        "0.005,0.000,0.000,9.80665,0.000,0.000,0.000,1.000,0.000,0.000,0.000,1.000,0.000,0.000,0.000",
                        "0.010,0.000,0.000,9.80665,0.000,0.000,0.000,1.000,0.000,0.000,0.000,1.000,0.000,0.000,0.000",
                    ]
                )
                + "\n",
                encoding="utf-8",
            )

            samples = replay_csv(csv_path, build_dir=Path(temp_dir) / "build")

        self.assertEqual(len(samples), 3)
        self.assertAlmostEqual(samples[-1].q0, 1.0, places=5)
        self.assertAlmostEqual(samples[-1].q1, 0.0, places=5)
        self.assertAlmostEqual(samples[-1].q2, 0.0, places=5)
        self.assertAlmostEqual(samples[-1].q3, 0.0, places=5)
        self.assertGreater(samples[-1].acc_trust, 0.95)


if __name__ == "__main__":
    unittest.main()
