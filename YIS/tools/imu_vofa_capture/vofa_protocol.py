import struct


VOFA_TAIL = b"\x00\x00\x80\x7f"


class VofaJustFloatParser:
    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, chunk: bytes) -> list[list[float]]:
        self._buffer.extend(chunk)
        frames: list[list[float]] = []

        while True:
            tail_index = self._buffer.find(VOFA_TAIL)
            if tail_index < 0:
                self._trim_buffer()
                break

            payload = bytes(self._buffer[:tail_index])
            del self._buffer[:tail_index + len(VOFA_TAIL)]

            if len(payload) == 0 or len(payload) % 4 != 0:
                continue

            count = len(payload) // 4
            frames.append(list(struct.unpack("<" + "f" * count, payload)))

        return frames

    def _trim_buffer(self) -> None:
        if len(self._buffer) > 4096:
            del self._buffer[:-3]
