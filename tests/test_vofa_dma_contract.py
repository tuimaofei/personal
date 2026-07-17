import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class VofaDmaContractTests(unittest.TestCase):
    def test_g431_projects_wire_usart1_tx_dma(self):
        for project in ("ICM42688", "ICM45686"):
            root = ROOT / "ICM" / project / "STM32G431KBU"
            main = (root / "Core/Src/main.c").read_text(encoding="utf-8")
            msp = (root / "Core/Src/stm32g4xx_hal_msp.c").read_text(encoding="utf-8")
            irq = (root / "Core/Src/stm32g4xx_it.c").read_text(encoding="utf-8")
            ioc = next(root.glob("*.ioc")).read_text(encoding="utf-8")
            with self.subTest(project=project):
                self.assertIn("DMA_HandleTypeDef hdma_usart1_tx;", main)
                self.assertIn("hdma_usart1_tx.Instance = DMA1_Channel6;", msp)
                self.assertIn("hdma_usart1_tx.Init.Request = DMA_REQUEST_USART1_TX;", msp)
                self.assertIn("__HAL_LINKDMA(huart,hdmatx,hdma_usart1_tx);", msp)
                self.assertIn("DMA1_Channel6_IRQHandler", irq)
                self.assertIn("Dma.Request5=USART1_TX", ioc)

    def test_f407_icm_wires_usart1_tx_dma2_stream7(self):
        root = ROOT / "ICM/ICM45686/STM32F407VET6"
        usart = (root / "Core/Src/usart.c").read_text(encoding="utf-8")
        irq = (root / "Core/Src/stm32f4xx_it.c").read_text(encoding="utf-8")
        ioc = (root / "stm32F407VET6.ioc").read_text(encoding="utf-8")
        usart1_msp = usart.split("if(uartHandle->Instance==USART1)", 1)[1].split(
            "else if(uartHandle->Instance==USART2)", 1
        )[0]
        self.assertIn("DMA_HandleTypeDef hdma_usart1_tx;", usart)
        self.assertIn("hdma_usart1_tx.Instance = DMA2_Stream7;", usart1_msp)
        self.assertIn("__HAL_LINKDMA(uartHandle,hdmatx,hdma_usart1_tx);", usart1_msp)
        self.assertIn("HAL_NVIC_EnableIRQ(USART1_IRQn);", usart1_msp)
        self.assertIn("DMA2_Stream7_IRQHandler", irq)
        self.assertIn("void USART1_IRQHandler(void)", irq)
        self.assertIn("HAL_UART_IRQHandler(&huart1);", irq)
        self.assertIn("Dma.Request1=USART1_TX", ioc)
        self.assertIn("NVIC.USART1_IRQn=true", ioc)

    def test_dual_imu_wires_usart3_tx_dma1_stream3(self):
        root = ROOT / "test"
        usart = (root / "Core/Src/usart.c").read_text(encoding="utf-8")
        irq = (root / "Core/Src/stm32f4xx_it.c").read_text(encoding="utf-8")
        ioc = (root / "test.ioc").read_text(encoding="utf-8")
        self.assertIn("DMA_HandleTypeDef hdma_usart3_tx;", usart)
        self.assertIn("hdma_usart3_tx.Instance = DMA1_Stream3;", usart)
        self.assertIn("__HAL_LINKDMA(uartHandle,hdmatx,hdma_usart3_tx);", usart)
        self.assertIn("HAL_NVIC_EnableIRQ(USART3_IRQn);", usart)
        self.assertIn("DMA1_Stream3_IRQHandler", irq)
        self.assertIn("void USART3_IRQHandler(void)", irq)
        self.assertIn("HAL_UART_IRQHandler(&huart3);", irq)
        self.assertIn("USART3_TX", ioc)
        self.assertIn("NVIC.USART3_IRQn=true", ioc)

    def test_yis_ioc_preserves_its_generated_usart3_vofa_dma(self):
        root = ROOT / "YIS/YIS106+stm32f405_imu"
        ioc = (root / "YIS106+stm32f405.ioc").read_text(encoding="utf-8")
        self.assertIn("Dma.Request2=USART3_TX", ioc)
        self.assertIn("Dma.USART3_TX.2.Instance=DMA1_Stream3", ioc)
        self.assertIn("NVIC.DMA1_Stream3_IRQn=true", ioc)
        self.assertIn("NVIC.USART3_IRQn=true", ioc)


if __name__ == "__main__":
    unittest.main()
