import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
COPIES = (
    (ROOT / "YIS/YIS106+stm32f405_imu/MDK-ARM/imu_attitude.c",
     ROOT / "YIS/YIS106+stm32f405_imu/MDK-ARM/imu_attitude.h"),
    (ROOT / "test/Core/Src/imu_attitude.c",
     ROOT / "test/Core/Inc/imu_attitude.h"),
    (ROOT / "ICM/ICM42688/STM32G431KBU/MDK-ARM/imu_attitude.c",
     ROOT / "ICM/ICM42688/STM32G431KBU/MDK-ARM/imu_attitude.h"),
    (ROOT / "ICM/ICM45686/STM32G431KBU/MDK-ARM/imu_attitude.c",
     ROOT / "ICM/ICM45686/STM32G431KBU/MDK-ARM/imu_attitude.h"),
    (ROOT / "ICM/ICM45686/STM32F407VET6/Core/Src/imu_attitude.c",
     ROOT / "ICM/ICM45686/STM32F407VET6/Core/Inc/imu_attitude.h"),
)


class AttitudeCopyContractTests(unittest.TestCase):
    def test_all_firmware_copies_keep_verified_capabilities(self):
        for source_path, header_path in COPIES:
            with self.subTest(source=str(source_path.relative_to(ROOT))):
                source = source_path.read_text(encoding="utf-8")
                header = header_path.read_text(encoding="utf-8")
                self.assertIn("IMU_Attitude_Config_t config;", header)
                self.assertNotIn("static IMU_Attitude_Config_t s_config", source)
                self.assertIn("output_q0", header)
                self.assertIn("gyro_yaw_q0", header)
                self.assertIn("attitude_unreliable", header)
                self.assertIn("IMU_Attitude_Update9Axis", source)
                self.assertIn("IMU_ATTITUDE_GYRO_SATURATION_DPS", source)
                self.assertIn("raw_wx - att->gyro_bias[0]", source)


if __name__ == "__main__":
    unittest.main()
