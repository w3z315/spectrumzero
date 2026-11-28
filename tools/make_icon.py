#!/usr/bin/env python3
"""Draw the pixel-art icon: a spectrum peak over a waterfall (launcher 90x90, store 256x256)."""
import math, random, sys
from PIL import Image

N = 30
STOPS = [(0.0, (4, 6, 14)), (0.18, (18, 22, 78)), (0.38, (92, 28, 132)), (0.58, (196, 54, 92)),
         (0.76, (246, 132, 36)), (0.9, (254, 214, 92)), (1.0, (255, 252, 230))]

def pal(t):
    t = max(0.0, min(1.0, t))
    for (a, ca), (b, cb) in zip(STOPS, STOPS[1:]):
        if t <= b:
            u = (t - a) / (b - a)
            return tuple(int(ca[k] + u * (cb[k] - ca[k])) for k in range(3)) + (255,)
    return STOPS[-1][1] + (255,)

rnd = random.Random(3)
img = Image.new("RGBA", (N, N), (8, 10, 18, 255))
px = img.load()
def level(x, row):
    a = math.exp(-((x - 19.5) / 1.6) ** 2) * (0.95 if row % 9 < 6 else 0.25)
    b = math.exp(-((x - 8.5) / 2.5) ** 2) * 0.55
    return 0.12 + a + b * (0.6 + 0.4 * math.sin(row * 0.7)) + rnd.random() * 0.12
for y in range(13, N):
    for x in range(N):
        px[x, y] = pal(level(x, y))
for x in range(N):
    v = level(x, 0)
    top = 12 - int(v * 9)
    for y in range(max(top, 2), 13):
        c = pal(v)
        d = pal(v * 0.55)
        px[x, y] = c if y == top else (d[0] * 3 // 5, d[1] * 3 // 5, d[2] * 3 // 5, 255)
for size, path in zip((90, 256), sys.argv[1:3]):
    img.resize((size, size), Image.NEAREST).save(path)
