#!/usr/bin/env python3
"""Xuất bản đồ map_saver (.yaml + .pgm) ra ảnh PNG cho báo cáo.

Cắt bỏ vùng xám chưa biết, vẽ trục theo mét, thanh tỉ lệ 1 m, và in thống kê
(kích thước vùng đã quét, diện tích trống, số ô vật cản) để ghi vào báo cáo.

Chạy trên laptop (cần numpy, matplotlib; có sẵn trong jetbot_yolo_env):
    python3 tools/map_to_png.py maps/phong_A_that.yaml -o docs/images/ban_do_that.png
"""
import argparse
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def read_yaml(path):
    """Đọc các khóa đơn giản của file yaml do map_saver tạo (không cần PyYAML)."""
    info = {}
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if ":" not in line:
                continue
            key, val = (s.strip() for s in line.split(":", 1))
            info[key] = val
    origin = [float(v) for v in info["origin"].strip("[]").split(",")]
    image = info["image"]
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(path)), image)
    return image, float(info["resolution"]), origin


def read_pgm(path):
    """Đọc ảnh PGM nhị phân (P5) hoặc dạng chữ (P2)."""
    with open(path, "rb") as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            pos = data.index(b"\n", pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end])
        pos = end
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    pos += 1
    if magic == b"P5":
        dtype = np.uint8 if maxval < 256 else ">u2"
        img = np.frombuffer(data, dtype=dtype, count=w * h, offset=pos)
    elif magic == b"P2":
        img = np.array(data[pos:].split()[: w * h], dtype=int)
    else:
        raise ValueError("Không hỗ trợ định dạng %r" % magic)
    return img.reshape(h, w)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("yaml", help="file .yaml của bản đồ")
    ap.add_argument("-o", "--output", default="ban_do_that.png")
    ap.add_argument("--margin", type=float, default=0.5, help="lề quanh vùng đã quét (m)")
    ap.add_argument("--title", default="")
    args = ap.parse_args()

    image, res, origin = read_yaml(args.yaml)
    img = read_pgm(image)
    h, _ = img.shape

    # map_saver: 254 = trống, 0 = vật cản, 205 = chưa biết
    free = img >= 250
    occ = img <= 50
    known = free | occ
    if not known.any():
        raise SystemExit("Bản đồ không có ô nào đã biết.")

    rows, cols = np.where(known)
    m = int(round(args.margin / res))
    r0, r1 = max(rows.min() - m, 0), min(rows.max() + m, h - 1)
    c0, c1 = max(cols.min() - m, 0), min(cols.max() + m, img.shape[1] - 1)
    crop = img[r0:r1 + 1, c0:c1 + 1]

    # Hàng 0 của ảnh là phía trên; origin là góc dưới trái
    x0 = origin[0] + c0 * res
    x1 = origin[0] + (c1 + 1) * res
    y0 = origin[1] + (h - 1 - r1) * res
    y1 = origin[1] + (h - r0) * res

    w_m = (cols.max() - cols.min() + 1) * res
    h_m = (rows.max() - rows.min() + 1) * res
    print("Độ phân giải: %.3f m/ô" % res)
    print("Vùng đã quét (khung bao): %.2f x %.2f m" % (w_m, h_m))
    print("Diện tích trống: %.1f m2" % (free.sum() * res * res))
    print("Số ô vật cản: %d" % occ.sum())

    fig, ax = plt.subplots(figsize=(7, 7 * (y1 - y0) / max(x1 - x0, 1e-6) + 0.6))
    ax.imshow(crop, cmap="gray", vmin=0, vmax=255, extent=(x0, x1, y0, y1),
              interpolation="nearest")
    ax.plot(0, 0, "r+", markersize=12, mew=2, label="Gốc bản đồ (điểm xuất phát)")
    # Thanh tỉ lệ 1 m ở góc dưới trái
    bx, by = x0 + 0.3, y0 + 0.3
    ax.plot([bx, bx + 1.0], [by, by], "b-", lw=3)
    ax.text(bx + 0.5, by + 0.12, "1 m", color="b", ha="center", fontsize=9)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(args.title or os.path.splitext(os.path.basename(args.yaml))[0])
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(args.output, dpi=200)
    print("Đã lưu", args.output)


if __name__ == "__main__":
    main()
