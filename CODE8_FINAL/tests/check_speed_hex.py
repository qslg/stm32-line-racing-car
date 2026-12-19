"""Read-only release check for Keil Intel HEX. Never connects to a board."""
from pathlib import Path
import struct
import sys

BASE = 0x08000000
PROFILE = 0x0800FC00
DEFAULT = Path(__file__).resolve().parents[1] / "Objects_SPD1218" / "LineCar_CODE8_FINAL.hex"


def image_from_hex(path):
    image = bytearray(b"\xff" * (PROFILE - BASE))
    present = set()
    offset = 0
    end = False
    for i, line in enumerate(path.read_text(encoding="ascii").splitlines(), 1):
        if not line:
            continue
        if end or not line.startswith(":"):
            raise ValueError(f"unexpected input at line {i}")
        row = bytes.fromhex(line[1:])
        if len(row) < 5 or len(row) != row[0] + 5 or sum(row) & 255:
            raise ValueError(f"bad HEX record or checksum at line {i}")
        length, addr, kind = struct.unpack(">BHB", row[:4])
        data = row[4:-1]
        if kind == 0:
            start = offset + addr
            if start < BASE or start + length > PROFILE:
                raise ValueError(f"outside code area at line {i}")
            for a, byte in enumerate(data, start):
                if a in present:
                    raise ValueError(f"overlapping HEX records at {a:#x}")
                present.add(a)
                image[a - BASE] = byte
        elif kind == 1 and addr == 0 and length == 0:
            end = True
        elif kind in (2, 4) and addr == 0 and length == 2:
            offset = int.from_bytes(data, "big") << (4 if kind == 2 else 16)
        elif kind not in (3, 5) or addr != 0 or length != 4:
            raise ValueError(f"unexpected record at line {i}")
    if not end or not set(range(BASE, BASE + 8)).issubset(present):
        raise ValueError("missing EOF or Cortex-M vectors")
    sp, reset = struct.unpack_from("<II", image)
    if not 0x20000000 < sp <= 0x20005000 or sp % 8 or not (reset & 1) or reset - 1 not in present:
        raise ValueError("invalid initial SP or Thumb reset vector")
    return image, max(present)


def check(path):
    image, highest = image_from_hex(path)
    for marker in (b"SPD=1218 FAST=", b"RST_FAST=", b"HEX=1217", b"FAST refused:", b"FINAL_SPRINT"):
        if marker not in image:
            raise ValueError(f"missing release marker {marker!r} (old or wrong firmware)")
    print(f"PASS SPD=1218 HEX=1217, checksums and vectors OK, last code byte {highest:#010x}")
    print(path.resolve())


if __name__ == "__main__":
    try:
        check(Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT)
    except (OSError, ValueError) as exc:
        sys.exit(f"FAILED - do not flash: {exc}")
