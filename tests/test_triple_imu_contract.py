import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class TripleImuContractTests(unittest.TestCase):
    def test_both_g431_senders_emit_timestamped_physical_samples(self):
        cases = {
            "ICM42688": (
                ROOT / "ICM/ICM42688/STM32G431KBU/Core/Src/main.c",
                ("imu_data.ax * STANDARD_GRAVITY_M_S2", "imu_data.gx * RAD2DEG"),
            ),
            "ICM45686": (
                ROOT / "ICM/ICM45686/STM32G431KBU/Core/Src/main.c",
                ("icm_data.accel_g_x * STANDARD_GRAVITY_M_S2", "icm_data.gyro_dps_x"),
            ),
        }
        for name, (path, physical_fields) in cases.items():
            source = path.read_text(encoding="utf-8")
            with self.subTest(name=name):
                self.assertIn("uint32_t sample_sequence", source)
                self.assertIn("VOFA_Data(9U", source)
                self.assertIn("(float)sample_sequence", source)
                self.assertIn("(float)(sample_timestamp_us & 0xFFFFU)", source)
                self.assertIn("(float)(sample_timestamp_us >> 16)", source)
                for field in physical_fields:
                    self.assertIn(field, source)

    def test_test_project_has_uart4_remote_input(self):
        root = ROOT / "test"
        ioc = (root / "test.ioc").read_text(encoding="utf-8")
        usart = (root / "Core/Src/usart.c").read_text(encoding="utf-8")
        irq = (root / "Core/Src/stm32f4xx_it.c").read_text(encoding="utf-8")
        self.assertIn("PA1.Signal=UART4_RX", ioc)
        self.assertIn("Dma.UART4_RX", ioc)
        self.assertIn("DMA1_Stream2", ioc)
        self.assertIn("UART_HandleTypeDef huart4;", usart)
        self.assertIn("hdma_uart4_rx.Instance = DMA1_Stream2;", usart)
        self.assertIn("UART4_IRQHandler", irq)
        self.assertIn("DMA1_Stream2_IRQHandler", irq)

    def test_test_project_owns_three_independent_attitudes(self):
        header = (ROOT / "test/Core/Inc/dual_imu_app.h").read_text(encoding="utf-8")
        self.assertIn("IMU_Attitude_t icm45686_attitude;", header)
        self.assertIn("IMU_Attitude_t icm42688_attitude;", header)
        self.assertIn("IMU_Attitude_t yis_attitude;", header)
        self.assertIn("RemoteImuStream_t icm45686_stream;", header)
        self.assertIn("RemoteImuStream_t icm42688_stream;", header)


if __name__ == "__main__":
    unittest.main()
