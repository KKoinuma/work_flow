"""ローポリゴン人体モデル生成スクリプト (依存ライブラリなし)

実行: python3 generate.py
出力: lowpoly_human.obj / lowpoly_human.mtl (Y軸上向き, 単位メートル, 身長約1.75m, 正面は +Z)
      viewer.html (ブラウザで開くと回転表示できるビューア)

前後が分かるように入れている特徴:
  前: 顔(目・鼻・口・眉・あご)、胸のふくらみ、ひざ頭、つま先、親指
  後: 後頭部の髪、お尻、肩甲骨、背骨のくぼみ、ふくらはぎ、かかと、ひじ
"""
import json
import math
import os

verts = []
faces = []  # (part, material, [indices])

MATERIALS = {  # 名前: RGB (0-255)
    "skin": (230, 190, 160), "hair": (70, 45, 30), "eye": (25, 25, 30),
    "brow": (60, 40, 28), "mouth": (180, 90, 85), "shirt": (90, 140, 200),
    "pants": (70, 80, 110), "shoe": (60, 60, 70), "sole": (200, 200, 200),
}


def add_v(p):
    verts.append(tuple(p))
    return len(verts) - 1


def gauss(x, mu, s):
    return math.exp(-((x - mu) / s) ** 2)


def lerp_table(tab, y):
    """tab: [(y, a, b, ...)] を y で線形補間"""
    if y <= tab[0][0]:
        return tab[0][1:]
    for p, q in zip(tab, tab[1:]):
        if y <= q[0]:
            t = (y - p[0]) / (q[0] - p[0])
            return tuple(a + (b - a) * t for a, b in zip(p[1:], q[1:]))
    return tab[-1][1:]


def connect(part, rings, mat, caps=(True, True)):
    """リング列を四角形でつなぎ、端をふさぐ (mat は文字列か face中心→材質 の関数)"""
    pick = mat if callable(mat) else (lambda c: mat)
    n = len(rings[0])
    for a, b in zip(rings, rings[1:]):
        for i in range(n):
            j = (i + 1) % n
            q = [a[i], a[j], b[j], b[i]]
            faces.append((part, pick(center(q)), q))
    if caps[0]:
        faces.append((part, pick(center(rings[0])), list(reversed(rings[0]))))
    if caps[1]:
        faces.append((part, pick(center(rings[-1])), list(rings[-1])))


def center(idx):
    return tuple(sum(verts[i][k] for i in idx) / len(idx) for k in range(3))


# ---------------- 胴体 ----------------
def torso():
    n = 20
    # y, 横幅, 前の厚み, 後ろの厚み, 前後中心z
    prof = [
        (0.86, 0.14, 0.085, 0.09, 0.0), (0.92, 0.165, 0.095, 0.105, 0.0),
        (1.00, 0.165, 0.10, 0.095, 0.0), (1.08, 0.145, 0.095, 0.085, 0.0),
        (1.15, 0.14, 0.095, 0.085, 0.005), (1.22, 0.155, 0.10, 0.09, 0.01),
        (1.30, 0.17, 0.105, 0.095, 0.01), (1.37, 0.185, 0.095, 0.09, 0.005),
        (1.42, 0.17, 0.075, 0.075, 0.0), (1.46, 0.09, 0.055, 0.055, 0.0),
    ]
    ys = [0.86, 0.89, 0.92, 0.96, 1.00, 1.04, 1.08, 1.12, 1.16, 1.20, 1.24,
          1.28, 1.32, 1.36, 1.39, 1.42, 1.44, 1.46]
    rings = []
    for y in ys:
        rx, rzf, rzb, cz = lerp_table(prof, y)
        ring = []
        for i in range(n):
            a = 2 * math.pi * i / n + math.pi / n
            c, s = math.cos(a), math.sin(a)
            x = rx * math.copysign(abs(c) ** 0.8, c)
            z = (rzf if s > 0 else rzb) * math.copysign(abs(s) ** 0.9, s)
            if s > 0:  # 前: 胸
                z += 0.03 * gauss(y, 1.28, 0.06) * gauss(abs(x), 0.085, 0.05) * s
            else:      # 後: お尻・肩甲骨・背骨
                z -= 0.04 * gauss(y, 0.94, 0.05) * gauss(abs(x), 0.075, 0.055) * -s
                z -= 0.015 * gauss(y, 1.31, 0.05) * gauss(abs(x), 0.09, 0.04) * -s
                z += 0.012 * gauss(x, 0, 0.025) * gauss(y, 1.2, 0.18) * -s
            ring.append(add_v((x, y, z + cz)))
        rings.append(ring)
    connect("torso", rings, lambda c: "pants" if c[1] < 0.99 else "shirt")


# ---------------- 頭 ----------------
def head():
    c0 = (0.0, 1.635, 0.0)
    lat, lon = 18, 24
    eyes = [(s * 0.33, 0.03, 0.94) for s in (1, -1)]

    def norm(v):
        l = math.sqrt(sum(x * x for x in v))
        return [x / l for x in v]
    eyes = [norm(e) for e in eyes]

    def dirs(phi, th):
        return (math.sin(phi) * math.cos(th), math.cos(phi), math.sin(phi) * math.sin(th))

    def pos(d):
        dx, dy, dz = d
        x, y, z = dx * 0.083, dy * (0.115 if dy > 0 else 0.11), dz * 0.098
        if dy < 0:  # あご・頬を前で細く
            x *= 1 - 0.35 * (-dy) ** 1.6 * (0.5 + 0.5 * max(dz, 0))
        if dz < 0:  # 後頭部をふくらませる
            z -= 0.015 * (-dz) * gauss(dy, 0.25, 0.5)
        if dz > 0:
            z += 0.03 * gauss(dx, 0, 0.12) * gauss(dy, -0.12, 0.16) * dz          # 鼻
            z += 0.008 * gauss(dy, 0.3, 0.1) * gauss(abs(dx), 0.3, 0.2) * dz      # 眉
            z += 0.012 * gauss(dy, -0.8, 0.15) * gauss(dx, 0, 0.3)                # あご先
            for e in eyes:                                                        # 目のくぼみ
                z -= 0.008 * gauss(math.dist(d, e), 0, 0.18)
        return (c0[0] + x, c0[1] + y, c0[2] + z + 0.008)

    def mat(c):
        d = norm([c[0] - c0[0], (c[1] - c0[1]) * 0.9, c[2] - c0[2]])
        dx, dy, dz = d
        if any(math.hypot(dx - e[0], (dy - e[1]) * 1.7, dz - e[2]) < 0.15 for e in eyes):
            return "eye"
        if dz > 0.6 and 0.2 < dy < 0.4 and 0.12 < abs(dx) < 0.55:
            return "brow"
        if dz > 0.75 and -0.5 < dy < -0.33 and abs(dx) < 0.22:
            return "mouth"
        hairline = 0.5 - 1.05 * max(0.0, -dz + 0.35)  # 前は高く、後ろは首まで
        if dy > max(hairline, -0.5):
            return "hair"
        return "skin"

    top = add_v(pos((0, 1, 0)))
    bot = add_v(pos((0, -1, 0)))
    rings = [[add_v(pos(dirs(math.pi * i / lat, 2 * math.pi * k / lon))) for k in range(lon)]
             for i in range(1, lat)]
    connect("head", rings, mat, caps=(False, False))
    for k in range(lon):
        m = (k + 1) % lon
        f = [top, rings[0][m], rings[0][k]]
        faces.append(("head", mat(center(f)), f))
        f = [bot, rings[-1][k], rings[-1][m]]
        faces.append(("head", mat(center(f)), f))
    # 耳 (やや後ろ寄りの板)
    for s in (1, -1):
        x0 = s * 0.078
        rings = [[add_v((x0 + s * dx, 1.63 + dy, -0.005 + dz)) for dx, dy, dz in
                  ((0, 0.03, 0.012), (0, 0.03, -0.018), (0, -0.025, -0.012), (0, -0.03, 0.008))],
                 [add_v((x0 + s * 0.018, 1.63 + dy, -0.012 + dz)) for dy, dz in
                  ((0.025, 0.004), (0.025, -0.02), (-0.02, -0.014), (-0.024, 0.0))]]
        connect(f"ear_{'L' if s > 0 else 'R'}", rings, "skin")


# ---------------- 手足 (前方向を基準にした断面) ----------------
def limb(part, p0, p1, stations, mat, n=12, front=(0, 0, 1), caps=(True, True)):
    """stations: [(t, r_func(a))] a=0 が前方向"""
    d = [p1[k] - p0[k] for k in range(3)]
    L = math.sqrt(sum(c * c for c in d))
    w = [c / L for c in d]
    fw = sum(front[k] * w[k] for k in range(3))
    u = [front[k] - fw * w[k] for k in range(3)]
    ul = math.sqrt(sum(c * c for c in u)); u = [c / ul for c in u]
    v = [w[1] * u[2] - w[2] * u[1], w[2] * u[0] - w[0] * u[2], w[0] * u[1] - w[1] * u[0]]
    rings = []
    for t, rf in stations:
        c = [p0[k] + d[k] * t for k in range(3)]
        ring = []
        for i in range(n):
            a = 2 * math.pi * i / n
            r = rf(a)
            ring.append(add_v([c[k] + r * (math.cos(a) * u[k] + math.sin(a) * v[k]) for k in range(3)]))
        rings.append(ring)
    connect(part, rings, mat, caps)


def fb(base, front=0.0, back=0.0, width=1.0):
    """前(cos>0)・後(cos<0)にふくらみを足した断面"""
    def r(a):
        c = math.cos(a)
        rr = base * (1 + (width - 1) * abs(math.sin(a)))
        return rr + front * max(c, 0) ** 2 + back * max(-c, 0) ** 2
    return r


def legs_and_arms():
    for s, side in ((1, "L"), (-1, "R")):
        # 腕 (ひじは後ろに突き出る、前腕は少し前へ)
        sh, el, wr = (s * 0.175, 1.415, -0.005), (s * 0.245, 1.12, -0.02), (s * 0.275, 0.87, 0.02)
        limb(f"upper_arm_{side}", sh, el, [
            (0.0, fb(0.03)), (0.07, fb(0.05)), (0.35, fb(0.046, front=0.008)), (0.75, fb(0.039)),
            (1.0, fb(0.037, back=0.012))], "shirt")
        limb(f"forearm_{side}", el, wr, [
            (-0.08, fb(0.026)), (0.0, fb(0.037, back=0.01)), (0.3, fb(0.04)), (1.0, fb(0.027, width=1.2))], "skin")
        # 手 (手のひらは内向き、親指は前)
        hx = s * 0.283
        limb(f"hand_{side}", (hx, 0.87, 0.02), (hx, 0.71, 0.03), [
            (-0.1, fb(0.018, width=0.7)), (0.15, fb(0.04, width=0.45)), (0.55, fb(0.042, width=0.4)),
            (0.85, fb(0.034, width=0.4)), (1.0, fb(0.02, width=0.5))], "skin", n=8)
        limb(f"thumb_{side}", (hx - s * 0.004, 0.84, 0.05), (hx - s * 0.008, 0.78, 0.075), [
            (0.0, fb(0.012)), (1.0, fb(0.009))], "skin", n=6)
        # 脚 (ひざ頭は前、ふくらはぎは後ろ)
        hp, kn, an = (s * 0.085, 0.96, 0.0), (s * 0.10, 0.50, 0.005), (s * 0.10, 0.085, -0.02)
        limb(f"thigh_{side}", hp, kn, [
            (0.0, fb(0.06)), (0.08, fb(0.078)), (0.3, fb(0.074, front=0.008)), (0.7, fb(0.06)),
            (0.92, fb(0.05, front=0.01)), (1.0, fb(0.048, front=0.014))], "pants")
        limb(f"shin_{side}", kn, an, [
            (-0.06, fb(0.03)), (0.0, fb(0.048, front=0.012)), (0.12, fb(0.046, back=0.01)), (0.3, fb(0.045, back=0.022)),
            (0.55, fb(0.04, back=0.01)), (0.85, fb(0.032)), (1.0, fb(0.033))], "pants")
        # 足 (かかとは後ろ、つま先は前)
        foot(f"foot_{side}", s * 0.10)


def foot(part, cx):
    # z, 半幅, 甲の高さ
    secs = [(-0.07, 0.03, 0.05), (-0.055, 0.037, 0.075), (-0.02, 0.04, 0.09), (0.03, 0.045, 0.08),
            (0.09, 0.05, 0.055), (0.15, 0.047, 0.038), (0.18, 0.038, 0.028), (0.19, 0.025, 0.02)]
    rings = []
    for z, w, h in secs:
        pts = [(-w, 0), (w, 0), (w, h * 0.55), (w * 0.6, h), (-w * 0.6, h), (-w, h * 0.55)]
        rings.append([add_v((cx + x, y, z)) for x, y in pts])
    rings = [list(reversed(r)) for r in rings]
    connect(part, rings, lambda c: "sole" if c[1] < 0.002 else "shoe")


def neck():
    limb("neck", (0, 1.43, -0.005), (0, 1.57, 0.0), [
        (0.0, fb(0.06, width=1.15)), (0.5, fb(0.048, width=1.1)), (1.0, fb(0.047))], "skin",
        caps=(False, False))


torso(); neck(); head(); legs_and_arms()


# ---------------- 面の向きを外側にそろえる ----------------
def orient():
    parts = {}
    for k, (p, m, f) in enumerate(faces):
        parts.setdefault(p, []).append(k)
    for p, ks in parts.items():
        vs = {i for k in ks for i in faces[k][2]}
        g = [sum(verts[i][a] for i in vs) / len(vs) for a in range(3)]
        flip = 0
        for k in ks:
            f = faces[k][2]
            a, b, c = (verts[i] for i in f[:3])
            n = [(b[1]-a[1])*(c[2]-a[2])-(b[2]-a[2])*(c[1]-a[1]),
                 (b[2]-a[2])*(c[0]-a[0])-(b[0]-a[0])*(c[2]-a[2]),
                 (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])]
            fc = center(f)
            flip += 1 if sum(n[x] * (fc[x] - g[x]) for x in range(3)) < 0 else -1
        if flip > 0:  # 部位ごとに多数決で反転
            for k in ks:
                faces[k] = (faces[k][0], faces[k][1], list(reversed(faces[k][2])))


orient()

# ---------------- 出力 ----------------
here = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(here, "lowpoly_human.mtl"), "w") as f:
    for name, rgb in MATERIALS.items():
        f.write(f"newmtl {name}\nKd {' '.join('%.3f' % (c / 255) for c in rgb)}\n\n")
with open(os.path.join(here, "lowpoly_human.obj"), "w") as f:
    f.write("# Low-poly human, Y-up, meters, front = +Z\nmtllib lowpoly_human.mtl\n")
    for v in verts:
        f.write("v %.4f %.4f %.4f\n" % v)
    cur = (None, None)
    for p, m, fc in faces:
        if p != cur[0]:
            f.write(f"g {p}\n")
        if (p, m) != cur:
            f.write(f"usemtl {m}\n")
        cur = (p, m)
        f.write("f " + " ".join(str(i + 1) for i in fc) + "\n")

tris = sum(len(fc) - 2 for _, _, fc in faces)
tpl = open(os.path.join(here, "viewer_template.html"), encoding="utf-8").read()
data = json.dumps({"v": [[round(c, 4) for c in v] for v in verts], "f": [fc for _, _, fc in faces],
                   "m": [m for _, m, _ in faces], "c": MATERIALS}, separators=(",", ":"))
open(os.path.join(here, "viewer.html"), "w", encoding="utf-8").write(
    tpl.replace("__MESH__", data).replace("__STATS__", f"{len(verts)} 頂点 / {len(faces)} 面 / {tris} 三角形"))
print(f"vertices={len(verts)} faces={len(faces)} triangles={tris}")
