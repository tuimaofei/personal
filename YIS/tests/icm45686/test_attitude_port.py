import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[3]
ICM = ROOT / "ICM" / "ICM45686" / "STM32F407VET6"


class Icm45686AttitudePortTest(unittest.TestCase):
    def test_icm_uses_current_attitude_interface_and_quaternion_vofa_output(self):
        header = (ICM / "Core" / "Inc" / "imu_attitude.h").read_text(encoding="utf-8")
        tracker_header = (ICM / "Core" / "Inc" / "motion_tracker.h").read_text(encoding="utf-8")
        tracker = (ICM / "Core" / "Src" / "motion_tracker.c").read_text(encoding="utf-8")
        telemetry_header = (ICM / "Core" / "Inc" / "motion_telemetry.h").read_text(encoding="utf-8")
        telemetry = (ICM / "Core" / "Src" / "motion_telemetry.c").read_text(encoding="utf-8")
        vofa_header = (ICM / "Core" / "Inc" / "vofa.h").read_text(encoding="utf-8")
        vofa = (ICM / "Core" / "Src" / "vofa.c").read_text(encoding="utf-8")
        yis_header = (ICM / "Core" / "Inc" / "YIS106.h").read_text(encoding="utf-8")
        yis_source = (ICM / "Core" / "Src" / "YIS106.c").read_text(encoding="utf-8")

        self.assertIn("bool gyro_bias_initialized;", header)
        self.assertIn("gyro_bias_init_sum[3]", header)
        self.assertNotIn("IMU_Data_t", header)
        self.assertNotIn("const IMU_Attitude_Config_t *config,\n                                float ax", header)
        self.assertIn("MotionTracker_t", tracker_header)
        self.assertIn("IMU_Attitude_Init(&tracker->attitude,", tracker)
        self.assertIn("IMU_Attitude_InitFromAccel(&tracker->attitude,", tracker)
        self.assertIn("IMU_Attitude_Update(&tracker->attitude,", tracker)
        self.assertIn("MotionTelemetry_t", telemetry_header)
        self.assertIn("MotionTelemetry_Task", telemetry_header)
        self.assertIn("MotionTracker_GetData", telemetry)
        self.assertIn("MotionTracker_GetAttitude", telemetry)
        self.assertIn("YIS106_GetData", telemetry)
        self.assertIn("VOFA_DataArray", telemetry)
        self.assertIn("frame[15]", telemetry)
        self.assertIn("frame[16]", telemetry)
        self.assertIn("icm_attitude->q0", telemetry)
        self.assertIn("icm_attitude->q3", telemetry)
        self.assertIn("icm_attitude->yaw", telemetry)
        self.assertIn("yis_data.q0", telemetry)
        self.assertIn("yis_data.q3", telemetry)
        self.assertIn("yis_data.yaw", telemetry)
        self.assertIn("VOFA_DataArray(frame, 17U)", telemetry)
        self.assertIn("YIS106_HandleTypeDef", yis_header)
        self.assertIn("YIS106_Begin(YIS106_HandleTypeDef *hdev", yis_source)
        self.assertIn("HAL_UARTEx_ReceiveToIdle_DMA", yis_source)
        self.assertIn("YIS106_RxEventCallback", yis_source)
        self.assertIn("VOFA_DataArray", vofa_header)
        self.assertIn("VOFA_DataArray", vofa)
        self.assertNotIn("ICM45686", vofa_header)
        self.assertNotIn("IMU_Attitude", vofa_header)
        self.assertNotIn("YIS106", vofa_header)
        self.assertNotIn("ICM45686", vofa)
        self.assertNotIn("IMU_Attitude", vofa)
        self.assertNotIn("YIS106", vofa)
        self.assertNotIn("q0", vofa)
        self.assertNotIn("accel_m_s2", vofa)

    def test_yis106_begin_does_not_block_icm_startup(self):
        yis_source = (ICM / "Core" / "Src" / "YIS106.c").read_text(encoding="utf-8")
        begin_start = yis_source.index("YIS106_StatusTypeDef YIS106_Begin")
        begin_end = yis_source.index("void YIS106_Task")
        begin_body = yis_source[begin_start:begin_end]

        self.assertNotIn("YIS106_TryInit(internal)", begin_body)
        self.assertIn("internal->last_retry_tick = now - YIS106_INIT_RETRY_INTERVAL_MS;", begin_body)

    def test_icm_driver_leaves_gyro_bias_to_attitude_algorithm(self):
        header = (ICM / "Core" / "Inc" / "icm45686.h").read_text(encoding="utf-8")
        source = (ICM / "Core" / "Src" / "icm45686.c").read_text(encoding="utf-8")

        self.assertNotIn("ICM45686_GyroCalib", header)
        self.assertNotIn("ICM45686_GyroCalib", source)
        self.assertNotIn("gyro_offset_dps", header)
        self.assertNotIn("gyro_offset_dps", source)

    def test_icm_main_wires_yis106_without_owning_protocol_or_sensor_logic(self):
        main = (ICM / "Core" / "Src" / "main.c").read_text(encoding="utf-8")

        self.assertIn('#include "motion_tracker.h"', main)
        self.assertIn('#include "time_us.h"', main)
        self.assertIn('#include "YIS106.h"', main)
        self.assertIn('#include "motion_telemetry.h"', main)
        self.assertIn("static MotionTracker_t motion_tracker;", main)
        self.assertIn("YIS106_HandleTypeDef yis106_handle;", main)
        self.assertNotIn("static VOFA_Handle_t vofa;", main)
        self.assertIn("static MotionTelemetry_t motion_telemetry;", main)
        self.assertIn("TimeUs_Init();", main)
        self.assertIn("MX_DMA_Init();", main)
        self.assertIn("MX_USART2_UART_Init();", main)
        self.assertIn("MotionTracker_Init(&motion_tracker, &hspi1);", main)
        self.assertIn("YIS106_Begin(&yis106_handle, &huart2)", main)
        self.assertIn("VOFA_Init(&huart1, 921600U)", main)
        self.assertIn("MotionTelemetry_Init(&motion_telemetry,", main)
        self.assertIn("uint32_t now_us = TimeUs_Get();", main)
        self.assertIn("MotionTracker_Task(&motion_tracker, now_us);", main)
        self.assertIn("YIS106_Task(&yis106_handle);", main)
        self.assertIn("MotionTelemetry_Task(&motion_telemetry, now_us);", main)
        self.assertNotIn("DWT_Time_Init", main)
        self.assertNotIn("DWT_GetTimeUs", main)
        self.assertNotIn("IMU_Static_Initial_Alignment", main)
        self.assertNotIn("VOFA_SEND_PERIOD_US", main)
        self.assertNotIn("vofa_last_send_us", main)
        self.assertNotIn("ICM45686_ReadData", main)
        self.assertNotIn("IMU_Attitude_Update", main)
        self.assertNotIn("VOFA_TaskQuat", main)
        self.assertNotIn("VOFA_TaskFloats", main)
        self.assertNotIn("HAL_Delay(500U)", main)
        self.assertNotIn("WHO_AM_I", main)
        self.assertNotIn("ICM45686_REG_", main)

    def test_icm_driver_probes_identity_before_reset_and_exposes_diagnostics(self):
        header = (ICM / "Core" / "Inc" / "icm45686.h").read_text(encoding="utf-8")
        source = (ICM / "Core" / "Src" / "icm45686.c").read_text(encoding="utf-8")
        init_start = source.index("HAL_StatusTypeDef ICM45686_Init")
        init_end = source.index("HAL_StatusTypeDef ICM45686_ReadData")
        init_body = source[init_start:init_end]

        self.assertIn("ICM45686_Status_t", header)
        self.assertIn("ICM45686_Diagnostics_t", header)
        self.assertIn("whoami_before_reset", header)
        self.assertIn("whoami_after_reset", header)
        self.assertIn("failed_reg", header)
        self.assertIn("ICM45686_Init(SPI_HandleTypeDef *hspi, ICM45686_Diagnostics_t *diag)", header)

        self.assertLess(init_body.index("whoami_before_reset"),
                        init_body.index("ICM45686_REG_REG_MISC2"))
        self.assertIn("ICM45686_STATUS_ERROR_ID", source)
        self.assertIn("ICM45686_STATUS_ERROR_CONFIG", source)
        self.assertIn("ICM45686_ConfigWriteChecked", source)

    def test_motion_tracker_owns_icm_retry_and_surfaces_init_diagnostics(self):
        header = (ICM / "Core" / "Inc" / "motion_tracker.h").read_text(encoding="utf-8")
        source = (ICM / "Core" / "Src" / "motion_tracker.c").read_text(encoding="utf-8")
        main = (ICM / "Core" / "Src" / "main.c").read_text(encoding="utf-8")

        self.assertIn("ICM45686_Diagnostics_t icm_diag;", header)
        self.assertIn("ICM45686_Status_t last_status;", header)
        self.assertIn("HAL_StatusTypeDef last_hal_status;", header)
        self.assertIn("whoami_before_reset", header)
        self.assertIn("whoami_after_reset", header)
        self.assertIn("failed_reg", header)
        self.assertIn("retry_count", header)

        self.assertIn("ICM45686_Init(tracker->spi, &tracker->icm_diag)", source)
        self.assertIn("tracker->whoami_before_reset = tracker->icm_diag.whoami_before_reset;", source)
        self.assertIn("tracker->whoami_after_reset = tracker->icm_diag.whoami_after_reset;", source)
        self.assertIn("tracker->failed_reg = tracker->icm_diag.failed_reg;", source)
        self.assertIn("tracker->retry_count++", source)
        self.assertNotIn("ICM45686_ReadWhoAmI(&tracker->whoami)", source)

        self.assertNotIn("WHO_AM_I", main)
        self.assertNotIn("ICM45686_REG_", main)
        self.assertNotIn("failed_reg", main)
        self.assertNotIn("retry_count", main)

    def test_icm_project_wires_yis106_uart2_dma_receive_path(self):
        usart_header = (ICM / "Core" / "Inc" / "usart.h").read_text(encoding="utf-8")
        usart = (ICM / "Core" / "Src" / "usart.c").read_text(encoding="utf-8")
        dma_header = (ICM / "Core" / "Inc" / "dma.h").read_text(encoding="utf-8")
        dma = (ICM / "Core" / "Src" / "dma.c").read_text(encoding="utf-8")
        it = (ICM / "Core" / "Src" / "stm32f4xx_it.c").read_text(encoding="utf-8")
        it_header = (ICM / "Core" / "Inc" / "stm32f4xx_it.h").read_text(encoding="utf-8")
        project = (ICM / "MDK-ARM" / "STM32F407VET6.uvprojx").read_text(encoding="utf-8")
        ioc = (ICM / "stm32F407VET6.ioc").read_text(encoding="utf-8")

        self.assertIn("extern UART_HandleTypeDef huart2;", usart_header)
        self.assertIn("void MX_USART2_UART_Init(void);", usart_header)
        self.assertIn("UART_HandleTypeDef huart2;", usart)
        self.assertIn("DMA_HandleTypeDef hdma_usart2_rx;", usart)
        self.assertIn("huart2.Instance = USART2;", usart)
        self.assertIn("__HAL_LINKDMA(uartHandle,hdmarx,hdma_usart2_rx);", usart)
        self.assertIn("void MX_DMA_Init(void);", dma_header)
        self.assertIn("__HAL_RCC_DMA1_CLK_ENABLE();", dma)
        self.assertIn("HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);", dma)
        self.assertIn("USART2_IRQHandler", it)
        self.assertIn("DMA1_Stream5_IRQHandler", it)
        self.assertIn("HAL_UARTEx_RxEventCallback", it)
        self.assertIn("YIS106_RxEventCallback(&yis106_handle", it)
        self.assertIn("USART2_IRQHandler", it_header)
        self.assertIn("DMA1_Stream5_IRQHandler", it_header)
        self.assertIn("<FileName>YIS106.c</FileName>", project)
        self.assertIn("<FileName>motion_telemetry.c</FileName>", project)
        self.assertIn("<FileName>dma.c</FileName>", project)
        self.assertIn("<FileName>stm32f4xx_hal_dma.c</FileName>", project)
        self.assertIn("<FileName>stm32f4xx_hal_dma_ex.c</FileName>", project)
        self.assertIn("USART2", ioc)
        self.assertIn("DMA1_Stream5", ioc)
        self.assertIn("PA2.Signal=USART2_TX", ioc)
        self.assertIn("PA3.Signal=USART2_RX", ioc)


if __name__ == "__main__":
    unittest.main()
