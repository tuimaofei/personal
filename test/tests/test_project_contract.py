import hashlib
import unittest
from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = next(
    parent
    for parent in PROJECT_ROOT.parents
    if (parent / "YIS/YIS106+stm32f405_imu/MDK-ARM/imu_attitude.c").exists()
)
APPROVED_ATTITUDE = REPO_ROOT / "YIS/YIS106+stm32f405_imu/MDK-ARM"


def normalized_sha(path):
    return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()


def extract_braced_block_after(source, marker):
    marker_index = source.index(marker)
    open_brace = source.index("{", marker_index + len(marker))
    depth = 0
    for index in range(open_brace, len(source)):
        if source[index] == "{":
            depth += 1
        elif source[index] == "}":
            depth -= 1
            if depth == 0:
                return source[open_brace + 1 : index]
    raise ValueError(f"unclosed block after {marker!r}")


class ContractHelperTest(unittest.TestCase):
    def test_extracts_only_the_requested_c_function(self):
        source = """
void Neighbor_IRQHandler(void)
{
  DECOY_FORWARDING();
}

void Target_IRQHandler(void)
{
  EXPECTED_FORWARDING();
}
"""
        body = extract_braced_block_after(source, "void Target_IRQHandler(void)")

        self.assertIn("EXPECTED_FORWARDING();", body)
        self.assertNotIn("DECOY_FORWARDING();", body)


class ProjectContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.ioc = (PROJECT_ROOT / "test.ioc").read_text(encoding="utf-8")
        cls.main_h = (PROJECT_ROOT / "Core/Inc/main.h").read_text(encoding="utf-8")
        cls.gpio_c = (PROJECT_ROOT / "Core/Src/gpio.c").read_text(encoding="utf-8")
        cls.spi_c = (PROJECT_ROOT / "Core/Src/spi.c").read_text(encoding="utf-8")
        cls.usart_h = (PROJECT_ROOT / "Core/Inc/usart.h").read_text(encoding="utf-8")
        cls.usart_c = (PROJECT_ROOT / "Core/Src/usart.c").read_text(encoding="utf-8")
        cls.dma_c = (PROJECT_ROOT / "Core/Src/dma.c").read_text(encoding="utf-8")
        cls.it_c = (PROJECT_ROOT / "Core/Src/stm32f4xx_it.c").read_text(encoding="utf-8")
        cls.it_h = (PROJECT_ROOT / "Core/Inc/stm32f4xx_it.h").read_text(encoding="utf-8")
        cls.main_c = (PROJECT_ROOT / "Core/Src/main.c").read_text(encoding="utf-8")
        cls.project = (PROJECT_ROOT / "MDK-ARM/test.uvprojx").read_text(encoding="utf-8")

    def assert_ioc_lines(self, *lines):
        values = set(self.ioc.splitlines())
        for line in lines:
            with self.subTest(line=line):
                self.assertIn(line, values)

    def assert_irq_forwarding_contract(self, source):
        forwarding = {
            "void DMA1_Stream5_IRQHandler(void)": "HAL_DMA_IRQHandler(&hdma_usart2_rx);",
            "void DMA1_Stream2_IRQHandler(void)": "HAL_DMA_IRQHandler(&hdma_uart4_rx);",
            "void DMA2_Stream2_IRQHandler(void)": "HAL_DMA_IRQHandler(&hdma_usart1_rx);",
            "void DMA2_Stream7_IRQHandler(void)": "HAL_DMA_IRQHandler(&hdma_usart1_tx);",
            "void USART1_IRQHandler(void)": "HAL_UART_IRQHandler(&huart1);",
            "void USART2_IRQHandler(void)": "HAL_UART_IRQHandler(&huart2);",
            "void UART4_IRQHandler(void)": "HAL_UART_IRQHandler(&huart4);",
        }
        for signature, statement in forwarding.items():
            body = extract_braced_block_after(source, signature)
            self.assertIn(statement, body, msg=f"forwarding missing from {signature}")

    def assert_usart3_gpio_contract(self, source):
        msp_body = extract_braced_block_after(source, "void HAL_UART_MspInit(")
        usart3_body = extract_braced_block_after(
            msp_body, "else if(uartHandle->Instance==USART3)"
        )
        tx_initialization = """GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);"""
        rx_initialization = """GPIO_InitStruct.Pin = GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);"""
        self.assertIn(tx_initialization, usart3_body)
        self.assertIn(rx_initialization, usart3_body)

    def test_ioc_freezes_pin_and_peripheral_contract(self):
        self.assert_ioc_lines(
            "Mcu.IP0=CAN1",
            "CAN1.CalculateBaudRate=875000",
            "CAN1.CalculateTimeBit=1142",
            "CAN1.CalculateTimeQuantum=380.95238095238096",
            "PA11.Signal=CAN1_RX",
            "PA12.Signal=CAN1_TX",
            "PA4.GPIO_Label=ICM45686_CS",
            "PA4.GPIOParameters=GPIO_Label,GPIO_PuPd,GPIO_Speed,PinState",
            "PA4.GPIO_PuPd=GPIO_PULLUP",
            "PA4.PinState=GPIO_PIN_SET",
            "PA4.Signal=GPIO_Output",
            "PA5.Signal=SPI1_SCK",
            "PA6.Signal=SPI1_MISO",
            "PA7.Signal=SPI1_MOSI",
            "PA9.Signal=USART1_TX",
            "PA10.Signal=USART1_RX",
            "PA2.Signal=USART2_TX",
            "PA3.Signal=USART2_RX",
            "PC10.Signal=USART3_TX",
            "PB11.Signal=USART3_RX",
            "PA1.Signal=UART4_RX",
            "RCC.HCLKFreq_Value=168000000",
            "RCC.APB2CLKDivider=RCC_HCLK_DIV2",
            "RCC.APB2Freq_Value=84000000",
            "SPI1.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_64",
            "SPI1.CalculateBaudRate=1.3125 MBits/s",
            "USART1.BaudRate=460800",
            "USART2.BaudRate=460800",
            "USART3.BaudRate=921600",
            "UART4.BaudRate=460800",
            "Dma.USART1_RX.0.Direction=DMA_PERIPH_TO_MEMORY",
            "Dma.USART1_RX.0.FIFOMode=DMA_FIFOMODE_DISABLE",
            "Dma.USART1_RX.0.Instance=DMA2_Stream2",
            "Dma.USART1_RX.0.MemDataAlignment=DMA_MDATAALIGN_BYTE",
            "Dma.USART1_RX.0.MemInc=DMA_MINC_ENABLE",
            "Dma.USART1_RX.0.Mode=DMA_NORMAL",
            "Dma.USART1_RX.0.PeriphDataAlignment=DMA_PDATAALIGN_BYTE",
            "Dma.USART1_RX.0.PeriphInc=DMA_PINC_DISABLE",
            "Dma.USART1_RX.0.Priority=DMA_PRIORITY_LOW",
            "NVIC.DMA2_Stream2_IRQn=true\\:0\\:0\\:false\\:false\\:true\\:false\\:true\\:true",
            "NVIC.USART1_IRQn=true\\:0\\:0\\:false\\:false\\:true\\:false\\:true\\:true",
            "NVIC.DMA1_Stream5_IRQn=true\\:0\\:0\\:false\\:false\\:true\\:false\\:true\\:true",
            "NVIC.USART2_IRQn=true\\:0\\:0\\:false\\:false\\:true\\:false\\:true\\:true",
        )

    def test_generated_spi_and_chip_select_contract(self):
        self.assertIn("hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;", self.spi_c)
        self.assertIn("hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;", self.spi_c)
        self.assertIn(
            "hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;",
            self.spi_c,
        )
        self.assertIn("#define ICM45686_CS_Pin GPIO_PIN_4", self.main_h)
        self.assertIn("#define ICM45686_CS_GPIO_Port GPIOA", self.main_h)
        set_high = self.gpio_c.index(
            "HAL_GPIO_WritePin(ICM45686_CS_GPIO_Port, ICM45686_CS_Pin, GPIO_PIN_SET);"
        )
        configure = self.gpio_c.index("GPIO_InitStruct.Pin = ICM45686_CS_Pin;")
        self.assertLess(set_high, configure)
        self.assertIn("GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;", self.gpio_c)
        self.assertIn("GPIO_InitStruct.Pull = GPIO_PULLUP;", self.gpio_c)
        icm_source = (PROJECT_ROOT / "Core/Src/icm45686.c").read_text(encoding="utf-8")
        self.assertNotIn("#define READ_BIT", icm_source)

    def test_generated_uart_dma_and_irq_contract(self):
        self.assertIn("huart1.Instance = USART1;", self.usart_c)
        self.assertIn("huart1.Init.BaudRate = 460800;", self.usart_c)
        self.assertIn("huart2.Instance = USART2;", self.usart_c)
        self.assertIn("huart2.Init.BaudRate = 460800;", self.usart_c)
        self.assertIn("huart3.Instance = USART3;", self.usart_c)
        self.assertIn("huart3.Init.BaudRate = 921600;", self.usart_c)
        self.assertIn("huart4.Instance = UART4;", self.usart_c)
        self.assertIn("huart4.Init.BaudRate = 460800;", self.usart_c)
        self.assertIn("extern UART_HandleTypeDef huart1;", self.usart_h)
        self.assertIn("extern UART_HandleTypeDef huart2;", self.usart_h)
        self.assertIn("extern UART_HandleTypeDef huart3;", self.usart_h)
        self.assertIn("extern UART_HandleTypeDef huart4;", self.usart_h)
        self.assertIn("void MX_USART1_UART_Init(void);", self.usart_h)
        self.assertIn("void MX_USART2_UART_Init(void);", self.usart_h)
        self.assertIn("void MX_USART3_UART_Init(void);", self.usart_h)
        self.assertIn("void MX_UART4_Init(void);", self.usart_h)
        self.assert_usart3_gpio_contract(self.usart_c)
        self.assertIn("hdma_usart1_rx.Instance = DMA2_Stream2;", self.usart_c)
        self.assertIn("hdma_usart1_rx.Init.Channel = DMA_CHANNEL_4;", self.usart_c)
        self.assertIn("hdma_usart1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;", self.usart_c)
        self.assertIn("hdma_usart1_rx.Init.Mode = DMA_NORMAL;", self.usart_c)
        self.assertIn("hdma_usart2_rx.Instance = DMA1_Stream5;", self.usart_c)
        self.assertIn("hdma_usart2_rx.Init.Channel = DMA_CHANNEL_4;", self.usart_c)
        self.assertIn("hdma_usart2_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;", self.usart_c)
        self.assertIn("hdma_usart2_rx.Init.Mode = DMA_NORMAL;", self.usart_c)
        self.assertIn("hdma_uart4_rx.Instance = DMA1_Stream2;", self.usart_c)
        self.assertIn("__HAL_RCC_DMA1_CLK_ENABLE();", self.dma_c)
        self.assertIn("__HAL_RCC_DMA2_CLK_ENABLE();", self.dma_c)
        self.assertIn("HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);", self.dma_c)
        self.assertIn("HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);", self.dma_c)
        self.assertIn("void DMA1_Stream5_IRQHandler(void);", self.it_h)
        self.assertIn("void DMA1_Stream2_IRQHandler(void);", self.it_h)
        self.assertIn("void DMA2_Stream2_IRQHandler(void);", self.it_h)
        self.assertIn("void DMA2_Stream7_IRQHandler(void);", self.it_h)
        self.assertIn("void USART1_IRQHandler(void);", self.it_h)
        self.assertIn("void USART2_IRQHandler(void);", self.it_h)
        self.assertIn("void UART4_IRQHandler(void);", self.it_h)
        self.assert_irq_forwarding_contract(self.it_c)

    def test_irq_validator_rejects_forwarding_in_the_wrong_function(self):
        mutated = self.it_c.replace(
            "HAL_DMA_IRQHandler(&hdma_usart1_rx);",
            "/* RX forwarding removed from DMA2_Stream2_IRQHandler. */",
            1,
        )
        mutated += """
void Decoy_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_usart1_rx);
}
"""

        with self.assertRaises(AssertionError):
            self.assert_irq_forwarding_contract(mutated)

    def test_usart3_validator_rejects_swapped_tx_gpio_port(self):
        mutated = self.usart_c.replace(
            "HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);",
            "HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);",
            1,
        )

        with self.assertRaises(AssertionError):
            self.assert_usart3_gpio_contract(mutated)

    def test_main_wires_only_application_orchestration(self):
        for text in (
            '#include "dual_imu_app.h"', '#include "dual_imu_telemetry.h"',
            '#include "time_us.h"', '#include "vofa.h"',
            "MX_USART2_UART_Init();", "MX_USART3_UART_Init();", "MX_UART4_Init();", "TimeUs_Init();",
            "DualImuApp_Init(&dual_imu_app, &huart2, &huart4, &huart1",
            "VOFA_Init(&huart3, 921600U);",
            "DualImuTelemetry_Init(&telemetry, &dual_imu_app, 10000U);",
            "DualImuApp_Task(&dual_imu_app, now_us);",
            "DualImuTelemetry_Task(&telemetry, now_us);",
        ):
            self.assertIn(text, self.main_c)
        self.assertNotIn("ICM45686_REG_", self.main_c)
        self.assertNotIn("IMU_Attitude_Update", self.main_c)

    def test_uart_idle_callback_forwards_only_non_half_events(self):
        self.assertIn('#include "dual_imu_app.h"', self.it_c)
        body = extract_braced_block_after(
            self.it_c,
            "void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)",
        )
        self.assertIn("HAL_UART_RXEVENT_HT", body)
        self.assertIn(
            "DualImuApp_OnRemoteRxEvent(&dual_imu_app, huart, Size, TimeUs_Get());",
            body,
        )
        self.assertIn(
            "DualImuApp_OnYisRxEvent(&dual_imu_app, huart, Size, TimeUs_Get());",
            body,
        )

    def test_keil_project_has_each_application_source_exactly_once(self):
        names = (
            "imu_attitude.c", "axis_map.c", "sample_scheduler.c", "time_us.c",
            "icm45686.c", "icm42688.c", "YIS106.c", "dual_imu_app.c", "vofa.c",
            "dual_imu_telemetry.c", "remote_imu_stream.c",
        )
        for name in names:
            self.assertEqual(self.project.count(f"<FileName>{name}</FileName>"), 1, name)

    def test_attitude_source_is_exact_approved_algorithm(self):
        self.assertEqual(
            normalized_sha(APPROVED_ATTITUDE / "imu_attitude.c"),
            normalized_sha(PROJECT_ROOT / "Core/Src/imu_attitude.c"),
        )
        self.assertEqual(
            normalized_sha(APPROVED_ATTITUDE / "imu_attitude.h"),
            normalized_sha(PROJECT_ROOT / "Core/Inc/imu_attitude.h"),
        )


if __name__ == "__main__":
    unittest.main()
