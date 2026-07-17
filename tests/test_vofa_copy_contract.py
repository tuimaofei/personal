import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
BASE_C = ROOT / "YIS/YIS106+stm32f405_imu/MDK-ARM/vofa.c"
BASE_H = ROOT / "YIS/YIS106+stm32f405_imu/MDK-ARM/vofa.h"
COPIES = (
    (ROOT / "ICM/ICM42688/STM32G431KBU/MDK-ARM/vofa.c",
     ROOT / "ICM/ICM42688/STM32G431KBU/MDK-ARM/vofa.h"),
    (ROOT / "ICM/ICM45686/STM32G431KBU/MDK-ARM/vofa.c",
     ROOT / "ICM/ICM45686/STM32G431KBU/MDK-ARM/vofa.h"),
    (ROOT / "ICM/ICM45686/STM32F407VET6/Core/Src/vofa.c",
     ROOT / "ICM/ICM45686/STM32F407VET6/Core/Inc/vofa.h"),
    (ROOT / "test/Core/Src/vofa.c", ROOT / "test/Core/Inc/vofa.h"),
)


class VofaCopyContractTests(unittest.TestCase):
    def test_all_non_bno_vofa_sources_match_yis_baseline(self):
        expected_c = BASE_C.read_bytes()
        expected_h = BASE_H.read_bytes()
        for source, header in COPIES:
            with self.subTest(source=str(source.relative_to(ROOT))):
                self.assertEqual(source.read_bytes(), expected_c)
                self.assertEqual(header.read_bytes(), expected_h)


if __name__ == "__main__":
    unittest.main()
