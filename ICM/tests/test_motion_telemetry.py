from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "ICM45686" / "STM32F407VET6" / "Core" / "Src" / "motion_telemetry.c"


class MotionTelemetryTests(unittest.TestCase):
    def test_vofa_frame_includes_yis_and_attitude_yaw(self):
        source = SOURCE.read_text(encoding="utf-8")

        self.assertIn("float frame[17];", source)
        self.assertIn("frame[15] = telemetry->yis_data.yaw;", source)
        self.assertIn("frame[16] = icm_attitude->yaw;", source)
        self.assertIn("VOFA_DataArray(frame, 17U)", source)


if __name__ == "__main__":
    unittest.main()
