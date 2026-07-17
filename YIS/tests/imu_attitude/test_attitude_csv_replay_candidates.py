import subprocess
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


class AttitudeCsvReplayCandidatesTest(unittest.TestCase):
    def test_prints_yaw_preserving_candidate(self):
        rows = [
            [0.000, 0.0, 0.0, 9.80665, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [0.005, 0.0, 0.0, 9.80665, 0.1, 0.0, 0.2, 0.999999, 0.0, 0.0, 0.001745, 0.999999, 0.0, 0.0, 0.001745],
            [0.010, 0.0, 0.0, 9.80665, 0.1, 0.0, 0.2, 0.999994, 0.0, 0.0, 0.003491, 0.999994, 0.0, 0.0, 0.003491],
        ]

        with tempfile.TemporaryDirectory() as temp_dir:
            temp_path = Path(temp_dir)
            csv_path = temp_path / "mini.csv"
            exe_path = ROOT / ".codex_backups" / "bin" / "attitude_csv_replay.exe"
            exe_path.parent.mkdir(parents=True, exist_ok=True)
            csv_path.write_text(
                "I0,I1,I2,I3,I4,I5,I6,I7,I8,I9,I10,I11,I12,I13,I14\n"
                + "\n".join(",".join(f"{value:.6f}" for value in row) for row in rows)
                + "\n",
                encoding="utf-8",
            )

            compile_result = subprocess.run(
                [
                    "gcc",
                    "-std=c99",
                    "-O2",
                    "-Wall",
                    "-Wextra",
                    "-I",
                    str(ROOT / "YIS106+stm32f405_imu" / "MDK-ARM"),
                    str(ROOT / "tools" / "attitude_csv_replay.c"),
                    str(ROOT / "YIS106+stm32f405_imu" / "MDK-ARM" / "imu_attitude.c"),
                    "-lm",
                    "-o",
                    str(exe_path),
                ],
                text=True,
                capture_output=True,
            )
            self.assertEqual(compile_result.returncode, 0, compile_result.stderr)

            try:
                run_result = subprocess.run(
                    [str(exe_path), str(csv_path)],
                    text=True,
                    capture_output=True,
                )
            except OSError as exc:
                if getattr(exc, "winerror", None) == 4551:
                    self.skipTest("Windows Application Control blocked the replay executable")
                raise

        self.assertEqual(run_result.returncode, 0, run_result.stderr)
        self.assertIn("candidate_current_tilt_gyro_yaw_vs_yis", run_result.stdout)
        self.assertIn("candidate_current_tilt_gyro_yaw_bias_vs_yis", run_result.stdout)
        self.assertIn("candidate_current_tilt_gyro_yaw_limit700_vs_yis", run_result.stdout)
        self.assertIn("candidate_current_tilt_gyro_yaw_bias_limit700_vs_yis", run_result.stdout)


if __name__ == "__main__":
    unittest.main()
