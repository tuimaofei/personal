import struct
import unittest

from tools.imu_vofa_capture.vofa_protocol import VOFA_TAIL, VofaJustFloatParser


def frame(*values: float) -> bytes:
    return struct.pack("<" + "f" * len(values), *values) + VOFA_TAIL


class VofaJustFloatParserTest(unittest.TestCase):
    def test_parse_one_complete_frame(self):
        parser = VofaJustFloatParser()

        frames = parser.feed(frame(1.25, -2.5, 3.0))

        self.assertEqual(frames, [[1.25, -2.5, 3.0]])

    def test_parse_fragmented_frame(self):
        parser = VofaJustFloatParser()
        payload = frame(10.0, 20.0)

        self.assertEqual(parser.feed(payload[:3]), [])
        self.assertEqual(parser.feed(payload[3:7]), [])
        self.assertEqual(parser.feed(payload[7:]), [[10.0, 20.0]])

    def test_ignore_garbage_before_next_complete_frame(self):
        parser = VofaJustFloatParser()

        frames = parser.feed(b"noise" + VOFA_TAIL + frame(4.0))

        self.assertEqual(frames, [[4.0]])

    def test_drop_payload_with_non_float_length(self):
        parser = VofaJustFloatParser()

        frames = parser.feed(b"\x01\x02" + VOFA_TAIL + frame(5.0))

        self.assertEqual(frames, [[5.0]])


if __name__ == "__main__":
    unittest.main()
