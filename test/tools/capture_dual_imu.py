"""Capture fixed-width dual-IMU JustFloat frames without altering raw data."""

import argparse
import csv
import math
import struct
from pathlib import Path

from dual_imu_schema import CSV_HEADER, FLOAT_COUNT, JUSTFLOAT_TAIL


class JustFloatDecoder:
    """Incrementally recover fixed-width frames ending in the VOFA tail."""

    payload_size = FLOAT_COUNT * 4

    def __init__(self):
        self._buffer = bytearray()

    def feed(self, chunk):
        self._buffer.extend(chunk)
        frames = []
        while True:
            tail_at = self._buffer.find(JUSTFLOAT_TAIL)
            if tail_at < 0:
                # Retain enough history for a fragmented payload and tail.
                limit = self.payload_size + len(JUSTFLOAT_TAIL) - 1
                if len(self._buffer) > limit:
                    del self._buffer[:-limit]
                break
            if tail_at >= self.payload_size:
                payload = self._buffer[tail_at - self.payload_size : tail_at]
                values = list(struct.unpack(f"<{FLOAT_COUNT}f", payload))
                if all(math.isfinite(value) for value in values):
                    frames.append(values)
            del self._buffer[: tail_at + len(JUSTFLOAT_TAIL)]
        return frames


def capture_stream(stream, output, read_size=4096):
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    decoder = JustFloatDecoder()
    row_count = 0
    with output.open("x", newline="", encoding="utf-8") as csv_stream:
        writer = csv.writer(csv_stream)
        writer.writerow(CSV_HEADER)
        try:
            while True:
                chunk = stream.read(read_size)
                if not chunk:
                    break
                rows = decoder.feed(chunk)
                writer.writerows(rows)
                row_count += len(rows)
                csv_stream.flush()
        except KeyboardInterrupt:
            pass
    return row_count


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    if args.output.exists():
        parser.error(f"refusing to overwrite existing raw capture: {args.output}")

    import serial

    with serial.Serial(args.port, args.baud, timeout=1.0) as stream:
        count = capture_stream(stream, args.output)
    print(f"captured {count} rows to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
