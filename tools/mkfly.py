#!/usr/bin/env python3
"""mkfly.py - build src/fly_data.c/.h for Bush Pilot (Studio So Not Kansai).

The world is a 16 x 16 km heightmap: 32 x 32 cells of 2048 units (1 unit =
0.25 m, so a cell is 512 m).  Each cell is two triangles split (0,0)-(1,1),
flat shaded with the sun baked in.  Land at height 0 is the plain, which the
engine draws as the horizon fill, so only hill cells cost polygons.  Lakes are
hollows below 0; their water is cut along the true shoreline here and drawn
at y = 0 in colour 0 (the sky colour, so it reflects).

A coarse 16 x 16 grid (1 km cells) carries the mountains out past the fine
draw radius.

Also baked: trig, perspective and atan tables, the polygon models (all
original), objects per cell, the landing sites and the HUD font.
"""
import math, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "src")

CELL = 2048
NC = 32                 # fine cells per side
F = 100                 # focal length, pixels
rng = np.random.RandomState(42)

# ------------------------------------------------------------------ world
# Loosely after the Aoraki/Mount Cook valleys (not survey data): heights are
# relative to the aerodrome (about 700 m above sea level); the HUD adds that.
# North is +z.  The flat valley floor is the engine's plain (height 0).
ELEV0_M = 700
AERO = (30000, 9000, 160)        # runway centre x, z, heading deg
GLACIER = (39500, 50500, 20)     # landing zone centre, heading (uphill)
SUMMIT = (17000, 41000)          # Aoraki
SITES = [
    ("AERODROME", "runway", AERO[0], AERO[1], AERO[2], 4400, 120),
    ("GLACIER",   "snow",   GLACIER[0], GLACIER[1], GLACIER[2], 2200, 200),
]
START = (AERO[0] + int(2000 * math.sin(math.radians(AERO[2] + 180))),
         AERO[1] + int(2000 * math.cos(math.radians(AERO[2] + 180))), AERO[2])

N = NC + 1
xs = np.arange(N) * CELL
X, Z = np.meshgrid(xs, xs)          # [row=z][col=x]
M2U = 4.0                           # metres -> units

def bump(cx, cz, rx, rz, h):
    return h * np.exp(-(((X - cx) / rx) ** 2 + ((Z - cz) / rz) ** 2))

# mountains everywhere: ranges plus named peaks (heights in metres above the aerodrome)
MT = np.full((N, N), 1500.0)
MT += 400 * np.sin(X / 5200.0 + 1.3) * np.cos(Z / 6100.0)
for cx, cz, r, h in [(SUMMIT[0], SUMMIT[1], 5200, 1550),        # Aoraki
                     (12000, 52000, 6000, 1250),                 # Tasman
                     (13000, 22000, 5000, 1050),                 # Sefton side
                     (55000, 44000, 7000, 1000),                 # Malte Brun range
                     (60000, 20000, 7000, 650),
                     (26000, 62000, 8000, 900)]:
    MT += bump(cx, cz, r, r * 1.3, h)
MT += rng.uniform(-40, 40, MT.shape)

# valleys: (polyline, floor half-width, floor heights along it)
def seg_dist(px, pz, ax, az, bx, bz):
    dx, dz = bx - ax, bz - az
    t = np.clip(((px - ax) * dx + (pz - az) * dz) / (dx * dx + dz * dz), 0, 1)
    return np.hypot(px - (ax + t * dx), pz - (az + t * dz)), t
VALLEYS = [
    # Tasman: flat floor past the aerodrome, then the glacier climbing north
    ([(31000, -4000), (31500, 14000), (35000, 26000), (38500, 40000), (39500, 52000), (40000, 64000)],
     [0, 0, 60, 900, 1480, 1900], 3800),
    # Hooker: the village side, under Aoraki
    ([(27000, 6000), (23000, 18000), (21000, 30000)], [0, 250, 900], 1900),
]
H = MT.copy()
GLAC = np.zeros((N, N), bool)
for pts, fh, w in VALLEYS:
    L = [0]
    for k in range(1, len(pts)): L.append(L[-1] + math.hypot(pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1]))
    best = np.full((N, N), 1e9); floor = np.zeros((N, N))
    for k in range(len(pts) - 1):
        d, t = seg_dist(X, Z, *pts[k], *pts[k + 1])
        fl = fh[k] + (fh[k + 1] - fh[k]) * t
        m = d < best
        best = np.where(m, d, best); floor = np.where(m, fl, floor)
    wall = floor + np.maximum(best - w, 0) ** 1.35 * 0.075
    H = np.minimum(H, wall)
    GLAC |= (best < w * 0.9) & (floor > 40)
H = np.maximum(H, 0)
H = np.where(H < 40, 0, H)
H = np.round(H * M2U).astype(int)
H[H > 15000] = 15000
# grade the glacier landing zone: a plain 5% ramp uphill, level across
def grade(cx, cz, hd, ln, wd, slope):
    global H
    r = math.radians(hd)
    al = (X - cx) * math.sin(r) + (Z - cz) * math.cos(r)
    lat = (X - cx) * math.cos(r) - (Z - cz) * math.sin(r)
    i0 = int(round(cz / CELL)); j0 = int(round(cx / CELL))
    h0 = H[i0][j0]
    ramp = h0 + al * slope
    w = np.clip(1 - (np.maximum(np.abs(al) - ln / 2, 0) / 1500 + np.maximum(np.abs(lat) - wd / 2, 0) / 900), 0, 1)
    H = np.round(H * (1 - w) + ramp * w).astype(int)
grade(GLACIER[0], GLACIER[1], GLACIER[2], 3000, 1400, 0.05)

def height_at(x, z):
    cx, cz = int(x // CELL), int(z // CELL)
    fx, fz = (x - cx * CELL) / CELL, (z - cz * CELL) / CELL
    h00, h10, h01, h11 = H[cz, cx], H[cz, cx + 1], H[cz + 1, cx], H[cz + 1, cx + 1]
    if fx > fz: return h00 + (h10 - h00) * fx + (h11 - h10) * fz
    return h00 + (h11 - h01) * fx + (h01 - h00) * fz

# ------------------------------------------------------------------ shading
SUN = np.array([-0.55, 0.75, 0.37]); SUN /= np.linalg.norm(SUN)
def shade(p0, p1, p2, snow_h):
    a = np.subtract(p1, p0); b = np.subtract(p2, p0)
    n = np.cross(a, b); n = n / np.linalg.norm(n)
    if n[1] < 0: n = -n
    top = max(p0[1], p1[1], p2[1])
    steep = 1 - n[1]
    s = float(np.dot(n, SUN))
    if steep < 0.03: return 2 if top > snow_h else 1
    if top > snow_h: return 3 if (s < 0.55 or steep > 0.45) else 2
    if s < 0.62 or steep > 0.40: return 3
    if top > snow_h * 0.8 and s > 0.85: return 2
    return 1

def tris(grid, x0, z0, size, i, j):
    p00 = (x0 + j * size, grid[i][j], z0 + i * size)
    p10 = (x0 + (j + 1) * size, grid[i][j + 1], z0 + i * size)
    p01 = (x0 + j * size, grid[i + 1][j], z0 + (i + 1) * size)
    p11 = (x0 + (j + 1) * size, grid[i + 1][j + 1], z0 + (i + 1) * size)
    return (p00, p10, p11), (p00, p11, p01)

FCOL = np.zeros((NC, NC), int)      # bits 0-1 tri A, 2-3 tri B, 4 land, 6 objects
SNOW_H = 1950 * M2U
for i in range(NC):
    for j in range(NC):
        ta, tb = tris(H, 0, 0, CELL, i, j)
        ca = shade(*ta, SNOW_H); cb = shade(*tb, SNOW_H)
        g = int(GLAC[i][j]) + int(GLAC[i][j + 1]) + int(GLAC[i + 1][j]) + int(GLAC[i + 1][j + 1])
        if g >= 3: ca = cb = 2
        hs = [H[i][j], H[i][j + 1], H[i + 1][j], H[i + 1][j + 1]]
        FCOL[i][j] = ca | (cb << 2) | (16 if max(hs) > 0 else 0)

# coarse grid: every other vertex, max of the 3x3 neighbourhood so ridges stay
NCC = NC // 2
HC = np.zeros((NCC + 1, NCC + 1), int)
for i in range(NCC + 1):
    for j in range(NCC + 1):
        a = H[max(0, 2 * i - 1):2 * i + 2, max(0, 2 * j - 1):2 * j + 2]
        HC[i][j] = max(0, int(a.max()))
CCOL = np.zeros((NCC, NCC), int)
for i in range(NCC):
    for j in range(NCC):
        ta, tb = tris(HC, 0, 0, 2 * CELL, i, j)
        hs = [HC[i][j], HC[i][j + 1], HC[i + 1][j], HC[i + 1][j + 1]]
        CCOL[i][j] = shade(*ta, SNOW_H) | (shade(*tb, SNOW_H) << 2) | (16 if max(hs) > 0 else 0)

# ------------------------------------------------------------------ models
# x right, y up, z forward.  Faces clockwise on screen seen from outside.
# Colours: 0 sky, 1 tussock, 2 snow/white, 3 rock/dark; 4.. = per-instance.
MODELS = []; MID = {}
def model(name, v, f):
    MID[name] = len(MODELS); MODELS.append((v, f))

def box(x0, x1, y0, y1, z0, z1, top, side, front, back, base=0):
    v = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
         (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    f = []
    if back is not None: f.append((back, [base + 0, base + 3, base + 2, base + 1]))
    if front is not None: f.append((front, [base + 5, base + 6, base + 7, base + 4]))
    if side is not None:
        f.append((side, [base + 4, base + 7, base + 3, base + 0]))
        f.append((side, [base + 1, base + 2, base + 6, base + 5]))
    if top is not None: f.append((top, [base + 3, base + 7, base + 6, base + 2]))
    return v, f

def flat2(c_top, c_bot, pts, y, base):
    """a horizontal plate: visible face up in c_top, face down in c_bot"""
    v = [(x, y, z) for x, z in pts]
    n = len(pts)
    up = [base + k for k in range(n)]            # pts given clockwise seen from above
    return v, [(c_top, up), (c_bot, list(reversed(up)))]

def plane():
    # generic high-wing single on skis, red (3) and white (2)
    V = []; Fc = []
    def add(v, f):
        b = len(V); V.extend(v)
        Fc.extend((c, [i + b for i in idx]) for c, idx in f)
    for sx in (-1, 1):                                    # skis on short legs
        v, f = box(sx * 8 - 2, sx * 8 + 2, -9, -8, -6, 12, 2, 2, 2, 2)
        add(v, f)
        add([(sx * 3, -3, 4), (sx * 8, -8, 3), (sx * 8, -8, 5), (sx * 3, -3, 6)], [(2, [0, 1, 2, 3]), (2, [3, 2, 1, 0])])
    # tail boom then cabin
    add([(-3, -2, 3), (3, -2, 3), (3, 6, 3), (-3, 6, 3), (-1, 2, -22), (1, 2, -22), (1, 5, -22), (-1, 5, -22)],
        [(2, [4, 7, 3, 0]), (2, [1, 2, 6, 5]), (2, [3, 7, 6, 2]), (3, [0, 1, 5, 4]), (3, [4, 5, 6, 7])])
    add([(-4, -3, 3), (4, -3, 3), (4, 7, 3), (-4, 7, 3), (-3, -2, 13), (3, -2, 13), (3, 4, 13), (-3, 4, 13)],
        [(2, [4, 7, 3, 0]), (2, [1, 2, 6, 5]), (3, [3, 7, 6, 2]), (3, [5, 6, 7, 4]), (2, [0, 1, 5, 4]), (2, [0, 3, 2, 1])])
    # red stripe and windows down each side
    add([(-4.1, -1, 3), (-4.1, 1, 3), (-4.1, 1, 13), (-4.1, -1, 13)], [(3, [3, 2, 1, 0])])
    add([(4.1, -1, 3), (4.1, 1, 3), (4.1, 1, 13), (4.1, -1, 13)], [(3, [0, 1, 2, 3])])
    add([(-4.1, 2, 4), (-4.1, 6, 4), (-4.1, 6, 10), (-4.1, 2, 10)], [(1, [3, 2, 1, 0])])
    add([(4.1, 2, 4), (4.1, 6, 4), (4.1, 6, 10), (4.1, 2, 10)], [(1, [0, 1, 2, 3])])
    v, f = flat2(3, 2, [(-8, -22), (-8, -17), (8, -17), (8, -22)], 4, 0); add(v, f)
    add([(0, 4, -22), (0, 12, -22), (0, 12, -18), (0, 4, -16)], [(3, [0, 1, 2, 3]), (3, [3, 2, 1, 0])])
    for sx in (-1, 1):                                    # wing struts
        add([(sx * 4, -1, 7), (sx * 13, 8, 7), (sx * 13, 8, 8), (sx * 4, -1, 8)], [(2, [0, 1, 2, 3]), (2, [3, 2, 1, 0])])
    # high wing: white centre, red outer panels on top; white underneath
    v, f = flat2(2, 2, [(-26, 2), (-26, 9), (26, 9), (26, 2)], 8, 0); add(v, f)
    for sx in (-1, 1):
        x0, x1 = sorted((sx * 12, sx * 26))
        add([(x0, 8.2, 2), (x0, 8.2, 9), (x1, 8.2, 9), (x1, 8.2, 2)], [(3, [0, 1, 2, 3])])
    add([(-6, -3, 14), (6, -3, 14), (6, 6, 14), (-6, 6, 14)], [(1, [1, 2, 3, 0])])
    return V, Fc
model("PLANE", *plane())

def shadow():
    v = [(-26, 0, 2), (-26, 0, 9), (26, 0, 9), (26, 0, 2), (-3, 0, -22), (-3, 0, 13), (3, 0, 13), (3, 0, -22)]
    return v, [(1, [0, 1, 2, 3]), (1, [4, 5, 6, 7])]
model("SHADOW", *shadow())

def tree(h, r):
    v = [(-r, 0, -r * 0.6), (r, 0, -r * 0.6), (0, 0, r), (0, h, 0)]
    return v, [(3, [0, 3, 1]), (3, [1, 3, 2]), (3, [2, 3, 0])]
model("TREE", *tree(60, 18))
def grove():
    V = []; Fc = []
    for dx, dz, h in [(-60, 0, 70), (0, 40, 90), (50, -30, 64), (10, -70, 80), (-40, -60, 60)]:
        v, f = tree(h, 20)
        b = len(V); V.extend((x + dx, y, z + dz) for x, y, z in v)
        Fc.extend((c, [i + b for i in idx]) for c, idx in f)
    return V, Fc
model("GROVE", *grove())
model("ROCK", [(-40, 0, -30), (40, 0, -30), (10, 0, 40), (0, 34, 0)], [(3, [0, 3, 1]), (3, [1, 3, 2]), (3, [2, 3, 0])])
def hut():
    v, f = box(-24, 24, 0, 28, -18, 18, None, 2, 2, 2)
    v += [(-28, 28, -22), (28, 28, -22), (0, 46, -22), (-28, 28, 22), (28, 28, 22), (0, 46, 22)]
    f += [(3, [8, 11, 13, 10]), (3, [10, 13, 12, 9]), (2, [8, 10, 9]), (2, [11, 12, 13])]
    return v, f
model("HUT", *hut())
model("SHED", *box(-50, 50, 0, 36, -30, 30, 3, 2, 2, 2))
def runway(ln, wd):
    V = []; Fc = []
    v, f = flat2(3, 3, [(-wd // 2, -ln // 2), (-wd // 2, ln // 2), (wd // 2, ln // 2), (wd // 2, -ln // 2)], 1, 0)
    V += v; Fc += f[:1]
    for k in range(-7, 8, 2):        # centreline dashes
        z = k * ln // 16; b = len(V)
        V += [(-2, 2, z - 60), (-2, 2, z + 60), (2, 2, z + 60), (2, 2, z - 60)]
        Fc.append((2, [b, b + 1, b + 2, b + 3]))
    for k in (-1, 1):                # threshold bars
        z = k * (ln // 2 - 50); b = len(V)
        V += [(-wd // 2 + 10, 2, z - 12), (-wd // 2 + 10, 2, z + 12), (wd // 2 - 10, 2, z + 12), (wd // 2 - 10, 2, z - 12)]
        Fc.append((2, [b, b + 1, b + 2, b + 3]))
    return V, Fc
model("RUNWAY", *runway(4400, 120))
def flags(ln, wd):
    # snow landing zone: dark marker flags down both edges
    V = []; Fc = []
    for k in range(-4, 5):
        z = k * ln // 8
        for x in (-wd // 2, wd // 2):
            b = len(V)
            V += [(x, 0, z), (x, 16, z), (x, 16, z + 10), (x + 1, 0, z)]
            Fc.append((3, [b, b + 1, b + 2, b + 3])); Fc.append((3, [b + 3, b + 2, b + 1, b]))
    return V, Fc
model("FLAGS", *flags(2200, 200))
def windsock():
    v = [(-1, 0, 0), (1, 0, 0), (1, 70, 0), (-1, 70, 0), (0, 70, -2), (0, 62, -2), (0, 64, -26), (0, 68, -26)]
    return v, [(3, [0, 3, 2, 1]), (3, [1, 2, 3, 0]), (2, [4, 7, 6, 5]), (2, [5, 6, 7, 4])]
model("WINDSOCK", *windsock())
model("HANGAR", *box(-80, 80, 0, 50, -60, 60, 2, 3, 3, 3))
def lodge():
    v, f = box(-120, 120, 0, 40, -40, 40, None, 2, 2, 2)
    v += [(-126, 40, -46), (126, 40, -46), (0, 70, -46), (-126, 40, 46), (126, 40, 46), (0, 70, 46)]
    f += [(3, [8, 11, 13, 10]), (3, [10, 13, 12, 9]), (2, [8, 10, 9]), (2, [11, 12, 13])]
    return v, f
model("LODGE", *lodge())
def mast():
    # site beacon: tall pole with a flag, seen from a long way out
    v = [(-3, 0, 0), (3, 0, 0), (3, 400, 0), (-3, 400, 0), (0, 400, 0), (0, 330, 0), (0, 365, 90)]
    return v, [(2, [0, 3, 2, 1]), (2, [1, 2, 3, 0]), (4, [4, 6, 5]), (4, [5, 6, 4])]
model("MAST", *mast())

# ------------------------------------------------------------------ objects
OBJ = []      # (x, z, y, heading_deg, model, colour slot)
def put(x, z, hd, m, col=0, y=None):
    if y is None: y = max(0, height_at(x, z))
    OBJ.append((int(x), int(z), int(round(y)), hd, MID[m], col))

def local(sx, sz, hd, ox, oz):
    r = math.radians(hd)
    return sx + ox * math.cos(r) + oz * math.sin(r), sz - ox * math.sin(r) + oz * math.cos(r)
ax, az, ah = AERO
put(ax, az, ah, "RUNWAY", y=0)
for ox, oz, m, h2 in [(260, -600, "HANGAR", ah), (260, -300, "HANGAR", ah), (300, 200, "HUT", ah + 90),
                      (-220, 1500, "WINDSOCK", 300), (240, -900, "MAST", 0)]:
    put(*local(ax, az, ah, ox, oz), h2, m)
# the village, west of the aerodrome towards the Hooker
for k, (x, z) in enumerate([(25500, 8200), (25000, 9400), (26200, 10100), (24600, 7400), (25800, 6600), (24200, 10600)]):
    put(x, z, 30 * k, "LODGE" if k % 3 == 0 else "HUT")
gx, gz, gh = GLACIER
put(gx, gz, gh, "FLAGS", y=height_at(gx, gz))
put(*local(gx, gz, gh, 160, -800), 0, "MAST")
# scrub and boulders on the valley floor and lower slopes
for k in range(400):
    x = rng.uniform(4000, 62000); z = rng.uniform(1000, 34000)
    h = height_at(x, z)
    if h > 1800: continue
    if abs(x - ax) < 1400 and abs(z - az) < 3000: continue
    if math.hypot(x - 25300, z - 8500) < 1600: continue
    put(x, z, rng.uniform(0, 360), "GROVE" if h < 500 and k % 2 else ("TREE" if h < 900 else "ROCK"))
    if len(OBJ) > 190: break
OBJ.sort(key=lambda o: (int(o[1] // CELL) * NC + int(o[0] // CELL)))

# ------------------------------------------------------------------ font
FONT5 = {
 '0': ["###", "#.#", "#.#", "#.#", "#.#", "#.#", "###"], '1': [".#.", "##.", ".#.", ".#.", ".#.", ".#.", "###"],
 '2': ["###", "..#", "..#", "###", "#..", "#..", "###"], '3': ["###", "..#", "..#", "###", "..#", "..#", "###"],
 '4': ["#.#", "#.#", "#.#", "###", "..#", "..#", "..#"], '5': ["###", "#..", "#..", "###", "..#", "..#", "###"],
 '6': ["###", "#..", "#..", "###", "#.#", "#.#", "###"], '7': ["###", "..#", "..#", ".#.", ".#.", ".#.", ".#."],
 '8': ["###", "#.#", "#.#", "###", "#.#", "#.#", "###"], '9': ["###", "#.#", "#.#", "###", "..#", "..#", "###"],
 'A': [".#.", "#.#", "#.#", "###", "#.#", "#.#", "#.#"], 'B': ["##.", "#.#", "#.#", "##.", "#.#", "#.#", "##."],
 'C': ["###", "#..", "#..", "#..", "#..", "#..", "###"], 'D': ["##.", "#.#", "#.#", "#.#", "#.#", "#.#", "##."],
 'E': ["###", "#..", "#..", "##.", "#..", "#..", "###"], 'F': ["###", "#..", "#..", "##.", "#..", "#..", "#.."],
 'G': ["###", "#..", "#..", "#.#", "#.#", "#.#", "###"], 'H': ["#.#", "#.#", "#.#", "###", "#.#", "#.#", "#.#"],
 'I': ["###", ".#.", ".#.", ".#.", ".#.", ".#.", "###"], 'J': ["..#", "..#", "..#", "..#", "#.#", "#.#", "###"],
 'K': ["#.#", "#.#", "##.", "#..", "##.", "#.#", "#.#"], 'L': ["#..", "#..", "#..", "#..", "#..", "#..", "###"],
 'M': ["#...#", "##.##", "#.#.#", "#...#", "#...#", "#...#", "#...#"],
 'N': ["#..#", "##.#", "##.#", "#.##", "#.##", "#..#", "#..#"], 'O': ["###", "#.#", "#.#", "#.#", "#.#", "#.#", "###"],
 'P': ["###", "#.#", "#.#", "###", "#..", "#..", "#.."], 'Q': ["###", "#.#", "#.#", "#.#", "#.#", "###", "..#"],
 'R': ["###", "#.#", "#.#", "##.", "#.#", "#.#", "#.#"], 'S': ["###", "#..", "#..", "###", "..#", "..#", "###"],
 'T': ["###", ".#.", ".#.", ".#.", ".#.", ".#.", ".#."], 'U': ["#.#", "#.#", "#.#", "#.#", "#.#", "#.#", "###"],
 'V': ["#.#", "#.#", "#.#", "#.#", "#.#", ".#.", ".#."], 'W': ["#...#", "#...#", "#...#", "#.#.#", "#.#.#", "##.##", "#...#"],
 'X': ["#.#", "#.#", ".#.", ".#.", ".#.", "#.#", "#.#"], 'Y': ["#.#", "#.#", "#.#", ".#.", ".#.", ".#.", ".#."],
 'Z': ["###", "..#", "..#", ".#.", "#..", "#..", "###"], '/': ["..#", "..#", ".#.", ".#.", ".#.", "#..", "#.."],
 ' ': [], ':': ["...", ".#.", "...", "...", "...", ".#.", "..."], '.': ["...", "...", "...", "...", "...", "...", ".#."],
 '+': ["...", "...", ".#.", "###", ".#.", "...", "..."], '-': ["...", "...", "...", "###", "...", "...", "..."],
 "'": [".#.", ".#.", "...", "...", "...", "...", "..."], '!': [".#.", ".#.", ".#.", ".#.", ".#.", "...", ".#."],
 '<': ["..#", ".#.", "#..", "#..", "#..", ".#.", "..#"], '>': ["#..", ".#.", "..#", "..#", "..#", ".#.", "#.."],
}
FONT_CHARS = "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/ :.+-'!<>"

def word(row):
    w = 0
    for p in row: w = (w << 2) | int(p)
    return w
def glyph(ch, bg, fg):
    g = FONT5[ch]
    t = np.full((8, 8), bg, np.uint8)
    w = len(g[0]) if g else 0
    x0 = (8 - w) // 2
    for y, row in enumerate(g):
        for x, c in enumerate(row):
            if c == '#': t[y, x0 + x] = fg
    return [word(t[r]) for r in range(8)]
def solid(c, rows=range(8), bg=1):
    t = np.full((8, 8), bg, np.uint8)
    for r in rows: t[r, :] = c
    return [word(t[r]) for r in range(8)]
UI = [glyph(c, 1, 2) for c in FONT_CHARS]
T_BAR0 = len(UI); UI.append(solid(1, range(2, 6), 1))
T_BAR1 = len(UI); UI.append(solid(2, range(2, 6)))
T_BAR2 = len(UI); UI.append(solid(3, range(2, 6)))
T_RULE = len(UI); UI.append(solid(3, range(0, 1)))
T_SOLID = len(UI); UI.append(solid(1, range(8), 1))         # backdrop: all pixels colour 1
assert len(UI) <= 63, len(UI)

# ------------------------------------------------------------------ emit
def emit():
    sin = [int(round(16384 * math.sin(2 * math.pi * i / 1024))) for i in range(1024)]
    kt = [min(65535, (F << 12) // max(m, 16)) for m in range(256)]
    atn = [int(round(math.atan(i / 256) / (2 * math.pi) * 65536)) for i in range(257)]
    L = ["/* fly_data.c - generated by tools/mkfly.py. Do not edit. */", '#include "fly_data.h"']
    L.append("const s16 SIN[1024] = {%s};" % ",".join(map(str, sin)))
    L.append("const u16 KT[256] = {%s};" % ",".join(map(str, kt)))
    L.append("const u16 ATN[257] = {%s};" % ",".join(map(str, atn)))
    L.append("const s16 HMAP[%d] = {%s};" % (N * N, ",".join(str(int(h)) for h in H.flatten())))
    L.append("const u8 FCOL[%d] = {%s};" % (NC * NC, ",".join(str(int(c) | (64 if any(int(o[1] // CELL) * NC + int(o[0] // CELL) == k for o in OBJ) else 0)) for k, c in enumerate(FCOL.flatten()))))
    L.append("const s16 HCOARSE[%d] = {%s};" % ((NCC + 1) ** 2, ",".join(str(int(h)) for h in HC.flatten())))
    L.append("const u8 CCOL[%d] = {%s};" % (NCC * NCC, ",".join(str(int(c)) for c in CCOL.flatten())))
    # objects
    first = []; j = 0
    keys = [int(o[1] // CELL) * NC + int(o[0] // CELL) for o in OBJ]
    for k in range(NC * NC + 1):
        while j < len(OBJ) and keys[j] < k: j += 1
        first.append(j)
    L.append("const OBJ objs[%d] = {%s};" % (len(OBJ), ",".join("{%d,%d,%d,%d,%d,%d}" % (o[0], o[1], o[2], int(round(o[3] / 360 * 65536)) & 0xFFFF, o[4], o[5]) for o in OBJ)))
    L.append("const u16 CELL_OBJ[%d] = {%s};" % (NC * NC + 1, ",".join(map(str, first))))
    # models
    allv = []; allf = []; mt = []
    for v, f in MODELS:
        mt.append((len(allv), len(v), len(allf), len(f)))
        allv += v
        for c, idx in f:
            idx = list(idx); n = len(idx); idx += [255] * (4 - n)
            assert n <= 4
            allf.append((c, n, idx))
    L.append("const MV mvert[%d] = {%s};" % (len(allv), ",".join("{%d,%d,%d}" % tuple(int(round(a)) for a in p) for p in allv)))
    L.append("const MF mface[%d] = {%s};" % (len(allf), ",".join("{%d,%d,{%d,%d,%d,%d}}" % ((c, n) + tuple(i)) for c, n, i in allf)))
    L.append("const MODEL models[NMODEL] = {%s};" % ",".join("{%d,%d,%d,%d}" % t for t in mt))
    L.append("const SITE sites[NSITE] = {%s};" % ",".join('{%d,%d,%d,%d,%d,%d}' % (sx, sz, int(round(hd / 360 * 65536)) & 0xFFFF, ln, wd, int(round(height_at(sx, sz)))) for nm, k, sx, sz, hd, ln, wd in SITES))
    L.append("const u16 ui_tiles[%d][8] = {%s};" % (len(UI), ",".join("{%s}" % ",".join("0x%04X" % w for w in t) for t in UI)))
    open(os.path.join(OUT, "fly_data.c"), "w").write("\n".join(L) + "\n")

    Hh = ["/* fly_data.h - generated by tools/mkfly.py. Do not edit. */", "#ifndef FLY_DATA_H", "#define FLY_DATA_H", '#include "ngpc.h"']
    Hh.append("#define NC %d\n#define NCC %d\n#define CELL %d\n#define CELL_SH 11\n#define F_LEN %d" % (NC, NCC, CELL, F))
    Hh.append("#define START_X %d\n#define START_Z %d\n#define START_H %d" % START)
    for nm, i in MID.items(): Hh.append("#define M_%s %d" % (nm, i))
    Hh.append("#define NMODEL %d\n#define NOBJ %d\n#define NSITE %d" % (len(MODELS), len(OBJ), len(SITES)))
    Hh.append("#define N_UI %d\n#define T_BAR0 %d\n#define T_BAR1 %d\n#define T_BAR2 %d\n#define T_RULE %d\n#define T_SOLID %d" % (len(UI), T_BAR0, T_BAR1, T_BAR2, T_RULE, T_SOLID))
    Hh.append('#define FONT_CHARS "%s"' % FONT_CHARS)
    Hh.append("#define CF_LAND 16\n#define CF_OBJ 64")
    Hh.append("#define SUMMIT_X %d\n#define SUMMIT_Z %d\n#define SUMMIT_Y %d\n#define ELEV0_M %d" % (SUMMIT[0], SUMMIT[1], int(H.max()), ELEV0_M))
    Hh.append("typedef struct { s16 x, y, z; } MV;")
    Hh.append("typedef struct { u8 col; u8 n; u8 v[4]; } MF;")
    Hh.append("typedef struct { u16 v0; u8 nv; u16 f0; u8 nf; } MODEL;")
    Hh.append("typedef struct { u16 x, z; s16 y; u16 h; u8 model; u8 col; } OBJ;")
    Hh.append("typedef struct { u16 x, z; u16 h; u16 len; u16 wid; s16 y; } SITE;")
    for d in ["const s16 SIN[1024]", "const u16 KT[256]", "const u16 ATN[257]", "const s16 HMAP[]", "const u8 FCOL[]",
              "const s16 HCOARSE[]", "const u8 CCOL[]", "const OBJ objs[]", "const u16 CELL_OBJ[]", "const MV mvert[]", "const MF mface[]", "const MODEL models[NMODEL]",
              "const SITE sites[NSITE]", "const u16 ui_tiles[][8]"]:
        Hh.append("extern %s;" % d)
    Hh.append("#endif")
    open(os.path.join(OUT, "fly_data.h"), "w").write("\n".join(Hh) + "\n")

def plot(path):
    from PIL import Image
    img = np.zeros((NC * 8, NC * 8, 3), np.uint8)
    pal = {0: (150, 200, 240), 1: (150, 150, 70), 2: (240, 240, 250), 3: (70, 70, 80)}
    for i in range(NC * 8):
        for j in range(NC * 8):
            x = j * CELL / 8 + 1; z = i * CELL / 8 + 1
            h = height_at(x, z)
            cx, cz = j // 8, i // 8
            fx, fz = (j % 8), (i % 8)
            c = FCOL[cz][cx]
            col = (c & 3) if fx > fz else (c >> 2) & 3
            if h == 0: col = 1
            img[NC * 8 - 1 - i, j] = pal[col]
    for o in OBJ:
        j = int(o[0] / CELL * 8); i = int(o[1] / CELL * 8)
        if 0 <= i < NC * 8 and 0 <= j < NC * 8: img[NC * 8 - 1 - i, j] = (255, 60, 60) if o[4] == MID["MAST"] else (20, 40, 25)
    Image.fromarray(img).resize((NC * 16, NC * 16), Image.NEAREST).save(path)

if __name__ == "__main__":
    emit()
    land = int(((FCOL & 16) > 0).sum())
    print("cells: land %d/%d, objects %d, models %d (%d verts)" % (
        land, NC * NC, len(OBJ), len(MODELS), sum(len(m[0]) for m in MODELS)))
    print("aerodrome h %.0f, glacier h %.0f (%.0f m), summit %d (%.0f m amsl)" % (height_at(AERO[0], AERO[1]), height_at(GLACIER[0], GLACIER[1]),
          height_at(GLACIER[0], GLACIER[1]) / 4 + ELEV0_M, H.max(), H.max() / 4 + ELEV0_M))
    print("height %d..%d" % (H.min(), H.max()))
    plot(os.path.join(HERE, "..", "design", "map.png"))
