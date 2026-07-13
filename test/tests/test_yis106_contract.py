import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


class Yis106ContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.header = (ROOT / "Core/Inc/YIS106.h").read_text(encoding="utf-8")
        cls.source = (ROOT / "Core/Src/YIS106.c").read_text(encoding="utf-8")

    def test_receive_to_idle_dma_is_nonblocking_and_restarted(self):
        self.assertIn("HAL_UARTEx_ReceiveToIdle_DMA", self.source)
        begin = self.source[self.source.index("YIS106_StatusTypeDef YIS106_Begin") :]
        begin = begin[: begin.index("void YIS106_Task")]
        self.assertNotIn("HAL_Delay", begin)
        self.assertNotIn("while (", begin)
        self.assertNotIn("YIS106_TryInit(internal)", begin)
        callback = self.source[self.source.index("YIS106_StatusTypeDef YIS106_RxEventCallback") :]
        callback = callback[: callback.index("bool YIS106_GetData")]
        self.assertIn("YIS106_StartReceive(hdev)", callback)
        self.assertNotIn("YIS106_AppendAndParse", callback)
        task = self.source[self.source.index("void YIS106_Task") :]
        task = task[: task.index("bool YIS106_IsReady")]
        self.assertIn("YIS106_ProcessPending", task)
        self.assertNotIn("YIS106_WaitForValidFrame", self.source)

    def test_sample_contract_preserves_raw_inputs_and_reference(self):
        for field in (
            "float accel_x;", "float accel_y;", "float accel_z;",
            "float angle_x;", "float angle_y;", "float angle_z;",
            "float q0;", "float q1;", "float q2;", "float q3;",
            "uint32_t sample_timestamp;", "bool sample_timestamp_valid;",
            "uint32_t host_receive_timestamp_us;",
        ):
            self.assertIn(field, self.header)
        self.assertIn("YIS106_SCALE_1E6", self.source)

    def test_diagnostics_are_exposed_and_incremented_at_real_boundaries(self):
        for field in (
            "valid_sample_count", "crc_error_count", "length_error_count",
            "queue_overflow_count", "rx_restart_error_count",
        ):
            self.assertIn(field, self.header)
            self.assertRegex(self.source, rf"{field}\s*\+\+")
        self.assertIn("YIS106_GetDiagnostics", self.header)
        self.assertIn("YIS106_GetDiagnostics", self.source)

    def test_handle_api_remains_generic(self):
        self.assertRegex(
            self.header,
            re.compile(r"YIS106_Begin\(YIS106_HandleTypeDef \*hdev,\s*UART_HandleTypeDef \*\w+\)"),
        )
        self.assertIn("YIS106_IsRxUart", self.header)
        self.assertIn("YIS106_GetRxBuffer", self.header)

    def test_queue_requires_complete_same_frame_sample(self):
        parse = self.source[self.source.index("static YIS106_StatusTypeDef YIS106_ParsePayload") :]
        self.assertIn("memset(data, 0, sizeof(*data));", parse)
        self.assertIn("quat_updated", parse)
        self.assertRegex(parse, r"accel_updated\s*&&\s*angle_updated\s*&&\s*quat_updated")


if __name__ == "__main__":
    unittest.main()
