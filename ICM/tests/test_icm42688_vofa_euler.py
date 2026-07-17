from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]
MAIN_SOURCE = ROOT / "ICM42688" / "STM32G431KBU" / "Core" / "Src" / "main.c"
VOFA_SOURCE = ROOT / "ICM42688" / "STM32G431KBU" / "MDK-ARM" / "vofa.c"
TIME_US_SOURCE = ROOT / "ICM42688" / "STM32G431KBU" / "MDK-ARM" / "time_us.c"
TIME_US_HEADER = ROOT / "ICM42688" / "STM32G431KBU" / "MDK-ARM" / "time_us.h"
PROJECT = ROOT / "ICM42688" / "STM32G431KBU" / "MDK-ARM" / "icm_42688.uvprojx"


class ICM42688VofaEulerTests(unittest.TestCase):
    def test_main_streams_timestamped_physical_sample_to_vofa(self):
        source = MAIN_SOURCE.read_text(encoding="utf-8")

        self.assertIn('#include "vofa.h"', source)
        self.assertIn("VOFA_Data(9U,", source)
        self.assertIn("(float)sample_sequence", source)
        self.assertIn("(float)(sample_timestamp_us & 0xFFFFU)", source)
        self.assertIn("imu_data.ax * STANDARD_GRAVITY_M_S2", source)
        self.assertIn("imu_data.gx * RAD2DEG", source)
        self.assertNotIn("static void VOFA_SendEulerTelemetry", source)
        self.assertNotIn("vofa_data(3U,", source)

    def test_vofa_module_owns_frame_format(self):
        source = VOFA_SOURCE.read_text(encoding="utf-8")
        project = PROJECT.read_text(encoding="utf-8")

        self.assertIn("VOFA_Status_t VOFA_DataArray", source)
        self.assertIn("HAL_UART_Transmit_DMA", source)
        self.assertIn("<FileName>vofa.c</FileName>", project)

    def test_vofa_dma_uses_the_configured_uart_handle(self):
        source = VOFA_SOURCE.read_text(encoding="utf-8")

        self.assertIn("static UART_HandleTypeDef *s_vofa_uart", source)
        self.assertIn("HAL_UART_Transmit_DMA(s_vofa_uart", source)
        self.assertNotIn("HAL_UART_Transmit_DMA(&huart1", source)

    def test_usart1_is_not_shared_with_yis106(self):
        main_source = MAIN_SOURCE.read_text(encoding="utf-8")
        irq_source = (ROOT / "ICM42688" / "STM32G431KBU" / "Core" / "Src" / "stm32g4xx_it.c").read_text(encoding="utf-8")

        self.assertIn("huart1.Instance = USART1;", main_source)
        self.assertIn("huart1.Init.BaudRate = 460800U;", main_source)
        self.assertIn("huart1.Init.Mode = UART_MODE_TX;", main_source)
        self.assertNotIn("YIS106_Begin(&yis106_handle, &huart1)", main_source)
        self.assertNotIn("YIS106_GetData(&yis106_handle", main_source)
        self.assertNotIn("YIS106.h", main_source)
        self.assertNotIn("YIS106.h", irq_source)
        self.assertNotIn("YIS106_IsRxUart", irq_source)
        self.assertNotIn("YIS106_RxEventCallback", irq_source)

    def test_main_has_no_can_telemetry_or_local_dwt_time_module(self):
        source = MAIN_SOURCE.read_text(encoding="utf-8")

        self.assertIn('#include "time_us.h"', source)
        self.assertIn("TimeUs_Init();", source)
        self.assertIn("TimeUs_Get();", source)
        self.assertNotIn("CAN_SendEuler", source)
        self.assertNotIn("FDCAN", source)
        self.assertNotIn("DWT_Time_Init", source)
        self.assertNotIn("DWT_GetTimeUs", source)
        self.assertNotIn("dwt_", source)
        self.assertNotIn("ICM42688_InitUntilReady", source)
        self.assertIn("ICM42688_RETRY_PERIOD_US", source)
        self.assertIn("ICM42688_Init()", source)

    def test_time_us_module_owns_dwt_counter_state(self):
        source = TIME_US_SOURCE.read_text(encoding="utf-8")
        header = TIME_US_HEADER.read_text(encoding="utf-8")
        project = PROJECT.read_text(encoding="utf-8")

        self.assertIn("void TimeUs_Init(void)", source)
        self.assertIn("uint32_t TimeUs_Get(void)", source)
        self.assertIn("static uint32_t time_us_last_cycle", source)
        self.assertIn("void TimeUs_Init(void);", header)
        self.assertIn("uint32_t TimeUs_Get(void);", header)
        self.assertIn("<FileName>time_us.c</FileName>", project)


if __name__ == "__main__":
    unittest.main()
