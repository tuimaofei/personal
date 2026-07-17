import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1] / "STM32G431KBU"


class ICM42688InitContractTests(unittest.TestCase):
    def test_initialization_is_finite_probe_first_and_retried_by_application(self):
        driver = (ROOT / "MDK-ARM/icm42688.c").read_text(encoding="utf-8")
        header = (ROOT / "MDK-ARM/icm42688.h").read_text(encoding="utf-8")
        main = (ROOT / "Core/Src/main.c").read_text(encoding="utf-8")

        self.assertNotIn("ICM42688_InitUntilReady", driver + header + main)
        self.assertIn("ICM42688_Status_t ICM42688_Init(void)", driver)
        init = driver.split("ICM42688_Status_t ICM42688_Init(void)", 1)[1]
        init = init.split("\n}", 1)[0]
        self.assertLess(init.index("ICM42688_ReadID()"), init.index("ICM42688_HW_Init()"))
        self.assertIn("icm_next_retry_us", main)
        self.assertIn("ICM42688_RETRY_PERIOD_US", main)
        self.assertIn("icm_init_retry_count", main)

    def test_dma_has_timeout_recovery_and_no_float_work_under_irq_lock(self):
        main = (ROOT / "Core/Src/main.c").read_text(encoding="utf-8")
        self.assertIn("ICM42688_AbortDMA", main)
        self.assertIn("ICM42688_DMA_TIMEOUT_US", main)
        locked = main.split("__disable_irq();", 1)[1].split("__enable_irq();", 1)[0]
        self.assertNotIn("ICM_To_FRD", locked)


if __name__ == "__main__":
    unittest.main()
