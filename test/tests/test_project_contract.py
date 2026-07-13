import unittest
from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parents[1]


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

    def assert_ioc_lines(self, *lines):
        values = set(self.ioc.splitlines())
        for line in lines:
            with self.subTest(line=line):
                self.assertIn(line, values)

    def test_ioc_freezes_pin_and_peripheral_contract(self):
        self.assert_ioc_lines(
            "Mcu.IP0=CAN1",
            "CAN1.CalculateBaudRate=875000",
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
            "PC10.Signal=USART3_TX",
            "PB11.Signal=USART3_RX",
            "SPI1.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_8",
            "USART1.BaudRate=460800",
            "USART3.BaudRate=921600",
            "Dma.USART1_RX.0.Instance=DMA2_Stream2",
            "Dma.USART1_RX.0.Mode=DMA_NORMAL",
            "NVIC.DMA2_Stream2_IRQn=true\\:0\\:0\\:false\\:false\\:true\\:false\\:true\\:true",
            "NVIC.USART1_IRQn=true\\:0\\:0\\:false\\:false\\:true\\:false\\:true\\:true",
        )

    def test_generated_spi_and_chip_select_contract(self):
        self.assertIn("hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;", self.spi_c)
        self.assertIn("hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;", self.spi_c)
        self.assertIn(
            "hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;",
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

    def test_generated_uart_dma_and_irq_contract(self):
        self.assertIn("huart1.Instance = USART1;", self.usart_c)
        self.assertIn("huart1.Init.BaudRate = 460800;", self.usart_c)
        self.assertIn("huart3.Instance = USART3;", self.usart_c)
        self.assertIn("huart3.Init.BaudRate = 921600;", self.usart_c)
        self.assertIn("extern UART_HandleTypeDef huart1;", self.usart_h)
        self.assertIn("extern UART_HandleTypeDef huart3;", self.usart_h)
        self.assertIn("void MX_USART1_UART_Init(void);", self.usart_h)
        self.assertIn("void MX_USART3_UART_Init(void);", self.usart_h)
        self.assertIn("PC10     ------> USART3_TX", self.usart_c)
        self.assertIn("PB11     ------> USART3_RX", self.usart_c)
        self.assertIn("GPIO_InitStruct.Alternate = GPIO_AF7_USART3;", self.usart_c)
        self.assertIn("HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);", self.usart_c)
        self.assertIn("HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);", self.usart_c)
        self.assertIn("hdma_usart1_rx.Instance = DMA2_Stream2;", self.usart_c)
        self.assertIn("hdma_usart1_rx.Init.Channel = DMA_CHANNEL_4;", self.usart_c)
        self.assertIn("hdma_usart1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;", self.usart_c)
        self.assertIn("hdma_usart1_rx.Init.Mode = DMA_NORMAL;", self.usart_c)
        self.assertIn("__HAL_RCC_DMA2_CLK_ENABLE();", self.dma_c)
        self.assertIn("HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);", self.dma_c)
        self.assertIn("void DMA2_Stream2_IRQHandler(void);", self.it_h)
        self.assertIn("HAL_DMA_IRQHandler(&hdma_usart1_rx);", self.it_c)
        self.assertIn("void USART1_IRQHandler(void);", self.it_h)
        self.assertIn("HAL_UART_IRQHandler(&huart1);", self.it_c)


if __name__ == "__main__":
    unittest.main()
