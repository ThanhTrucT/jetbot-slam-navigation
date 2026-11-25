from pathlib import Path
from collections import Counter
import struct
import zlib

ROOT = Path("/home/jetbot/cs532_slam/maps")
A = ROOT / "hector_floor_run01.pgm"
B = ROOT / "hector_floor_run02.pgm"
OUT = ROOT / "hector_run01_run02_diff.png"

def read_pgm(path):
    with path.open("rb") as f:
        if f.readline().strip() != b"P5":
            raise RuntimeError("UNSUPPORTED_PGM: " + str(path))
        tokens = []
        while len(tokens) < 3:
            line = f.readline()
            if not line:
                raise RuntimeError("INVALID_PGM_HEADER")
            tokens.extend(line.split(b"#", 1)[0].split())
        w, h, maxval = map(int, tokens[:3])
        pixels = f.read()
    if maxval != 255 or len(pixels) != w * h:
        raise RuntimeError("INVALID_PGM_DATA: " + str(path))
    return w, h, pixels

def metadata(path):
    result = {}
    for line in path.read_text().splitlines():
        if line.startswith("resolution:") or line.startswith("origin:"):
            key, value = line.split(":", 1)
            result[key] = value.strip()
    return result

def chunk(tag, data):
    return struct.pack(">I", len(data)) + tag + data + struct.pack(
        ">I", zlib.crc32(tag + data) & 0xffffffff
    )

def write_png(path, width, height, rgb):
    rows = bytearray()
    stride = width * 3
    for y in range(height):
        rows.append(0)
        rows.extend(rgb[y * stride:(y + 1) * stride])
    png = (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(bytes(rows), 6))
        + chunk(b"IEND", b"")
    )
    path.write_bytes(png)

w1, h1, p1 = read_pgm(A)
w2, h2, p2 = read_pgm(B)

if (w1, h1) != (w2, h2):
    raise SystemExit("STOP: MAP_DIMENSIONS_DIFFER")

m1 = metadata(A.with_suffix(".yaml"))
m2 = metadata(B.with_suffix(".yaml"))

if m1 != m2:
    print("MAP01_METADATA:", m1)
    print("MAP02_METADATA:", m2)
    raise SystemExit("STOP: MAP_ORIGINS_OR_RESOLUTIONS_DIFFER")

c1 = Counter(p1)
c2 = Counter(p2)

if set(c1) - {0, 205, 254} or set(c2) - {0, 205, 254}:
    raise SystemExit("STOP: UNEXPECTED_PGM_PIXEL_VALUES")

new_known = 0
lost_known = 0
changed_known = 0
rgb = bytearray()

for a, b in zip(p1, p2):
    if a == 205 and b != 205:
        new_known += 1
        color = (0, 185, 225)
    elif a != 205 and b == 205:
        lost_known += 1
        color = (255, 175, 0)
    elif a != 205 and b != 205 and a != b:
        changed_known += 1
        color = (230, 65, 75)
    else:
        color = (b, b, b)
    rgb.extend(color)

write_png(OUT, w1, h1, rgb)

known1 = w1 * h1 - c1[205]
known2 = w2 * h2 - c2[205]

print("=== CS532 MAP COMPARISON ===")
print("DIMENSIONS: {} x {}".format(w1, h1))
print("RESOLUTION:", m1.get("resolution"))
print("ORIGIN:", m1.get("origin"))
print("RUN01_KNOWN:", known1)
print("RUN02_KNOWN:", known2)
print("NET_KNOWN_CHANGE:", known2 - known1)
print("NEWLY_KNOWN_CELLS:", new_known)
print("BECAME_UNKNOWN_CELLS:", lost_known)
print("KNOWN_CLASS_CHANGED:", changed_known)
print("RUN01_OCCUPIED:", c1[0])
print("RUN02_OCCUPIED:", c2[0])
print("RUN01_FREE:", c1[254])
print("RUN02_FREE:", c2[254])
print("RUN02_COVERAGE_PERCENT: {:.3f}".format(100.0 * known2 / (w2 * h2)))
print("DIFF_IMAGE:", OUT)
print("COMPARISON_COMPLETE")
