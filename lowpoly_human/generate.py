"""ローポリゴン人体モデル生成スクリプト (依存ライブラリなし)

実行: python3 generate.py
出力: lowpoly_human.obj (Y軸上向き, 単位メートル, 身長約1.75m)
      viewer.html     (ブラウザで開くと回転表示できるビューア)
"""
import json
import math
import os

verts, faces, groups = [], [], []  # faces: (group, [v indices])


def add_v(p):
    verts.append(p)
    return len(verts) - 1


def ring(center, rx, rz, n, rot=0.0):
    cx, cy, cz = center
    return [add_v((cx + rx * math.cos(2 * math.pi * i / n + rot), cy,
                   cz + rz * math.sin(2 * math.pi * i / n + rot))) for i in range(n)]


def loft(name, sections, n=6, cap_bottom=True, cap_top=True):
    """sections: [(x, y, z, rx, rz), ...] を下から順に輪切りでつなぐ"""
    groups.append(name)
    rings = [ring((s[0], s[1], s[2]), s[3], s[4], n, math.pi / n) for s in sections]
    for a, b in zip(rings, rings[1:]):
        for i in range(n):
            j = (i + 1) % n
            faces.append((name, [a[i], b[i], b[j], a[j]]))
    if cap_bottom:
        faces.append((name, list(reversed(rings[0]))))
    if cap_top:
        faces.append((name, rings[-1]))


def limb(name, p0, p1, r0, r1, n=6, mid=None):
    """p0→p1 の向きに沿ったテーパー付き角柱"""
    groups.append(name)
    d = [p1[k] - p0[k] for k in range(3)]
    L = math.sqrt(sum(c * c for c in d))
    w = [c / L for c in d]
    ref = (0, 0, 1) if abs(w[2]) < 0.9 else (1, 0, 0)
    u = [w[1] * ref[2] - w[2] * ref[1], w[2] * ref[0] - w[0] * ref[2], w[0] * ref[1] - w[1] * ref[0]]
    ul = math.sqrt(sum(c * c for c in u)); u = [c / ul for c in u]
    v = [w[1] * u[2] - w[2] * u[1], w[2] * u[0] - w[0] * u[2], w[0] * u[1] - w[1] * u[0]]
    stations = [(0.0, r0)] + ([mid] if mid else []) + [(1.0, r1)]
    rings = []
    for t, r in stations:
        c = [p0[k] + d[k] * t for k in range(3)]
        rings.append([add_v(tuple(c[k] + r * (math.cos(a) * u[k] + math.sin(a) * v[k]) for k in range(3)))
                      for a in (2 * math.pi * i / n for i in range(n))])
    for a, b in zip(rings, rings[1:]):
        for i in range(n):
            j = (i + 1) % n
            faces.append((name, [a[i], a[j], b[j], b[i]]))
    faces.append((name, list(reversed(rings[0]))))
    faces.append((name, rings[-1]))


def box(name, c, sx, sy, sz):
    groups.append(name)
    x, y, z = c
    idx = [add_v((x + dx * sx / 2, y + dy * sy / 2, z + dz * sz / 2))
           for dx in (-1, 1) for dy in (-1, 1) for dz in (-1, 1)]
    for q in ([0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]):
        faces.append((name, [idx[i] for i in q]))


def head(name, c, r, lat=5, lon=8):
    groups.append(name)
    top = add_v((c[0], c[1] + r * 1.15, c[2]))
    bot = add_v((c[0], c[1] - r * 1.1, c[2] + 0.02))
    rings = []
    for i in range(1, lat):
        phi = math.pi * i / lat
        y = c[1] + math.cos(phi) * r * (1.15 if i < lat / 2 else 1.1)
        rr = math.sin(phi) * r
        rings.append([add_v((c[0] + rr * 0.9 * math.cos(2 * math.pi * k / lon),
                             y, c[2] + rr * math.sin(2 * math.pi * k / lon)
                             + (0.015 if math.sin(2 * math.pi * k / lon) > 0.5 else 0)))
                      for k in range(lon)])
    for k in range(lon):
        faces.append((name, [top, rings[0][(k + 1) % lon], rings[0][k]]))
        faces.append((name, [bot, rings[-1][k], rings[-1][(k + 1) % lon]]))
    for a, b in zip(rings, rings[1:]):
        for k in range(lon):
            m = (k + 1) % lon
            faces.append((name, [a[k], a[m], b[m], b[k]]))


# ---- 体 (左右は +X が人物の左) ----
loft("torso", [
    (0, 0.90, 0.00, 0.17, 0.10),   # 骨盤下
    (0, 1.00, 0.00, 0.16, 0.10),   # 腰
    (0, 1.12, 0.01, 0.14, 0.09),   # ウエスト
    (0, 1.28, 0.02, 0.17, 0.11),   # 胸
    (0, 1.42, 0.00, 0.19, 0.09),   # 肩
], n=8)
loft("neck", [(0, 1.42, 0.0, 0.05, 0.05), (0, 1.52, 0.0, 0.05, 0.05)], n=6)
head("head", (0, 1.63, 0.01), 0.11)

for s, side in ((1, "L"), (-1, "R")):
    sh, el, wr = (s * 0.20, 1.40, 0.0), (s * 0.25, 1.12, -0.01), (s * 0.28, 0.86, 0.02)
    limb(f"upper_arm_{side}", sh, el, 0.050, 0.040)
    limb(f"forearm_{side}", el, wr, 0.040, 0.030)
    box(f"hand_{side}", (s * 0.29, 0.79, 0.025), 0.035, 0.14, 0.08)
    hp, kn, an = (s * 0.09, 0.92, 0.0), (s * 0.10, 0.50, 0.01), (s * 0.10, 0.08, -0.01)
    limb(f"thigh_{side}", hp, kn, 0.085, 0.055, mid=(0.4, 0.075))
    limb(f"shin_{side}", kn, an, 0.050, 0.035, mid=(0.3, 0.050))
    box(f"foot_{side}", (s * 0.10, 0.035, 0.04), 0.08, 0.07, 0.24)

# ---- 出力 ----
here = os.path.dirname(os.path.abspath(__file__))
with open(os.path.join(here, "lowpoly_human.obj"), "w") as f:
    f.write("# Low-poly human, Y-up, meters\n")
    for v in verts:
        f.write("v %.4f %.4f %.4f\n" % v)
    cur = None
    for g, fc in faces:
        if g != cur:
            f.write(f"g {g}\n"); cur = g
        f.write("f " + " ".join(str(i + 1) for i in fc) + "\n")

tris = sum(len(fc) - 2 for _, fc in faces)
tpl = open(os.path.join(here, "viewer_template.html"), encoding="utf-8").read()
def color(g):  # 最初の版と同じ配色 (服: 青, 肌: 肌色, ズボン: 紺, 靴: 濃い灰)
    if g in ("neck", "head") or g.startswith("hand"):
        return "skin"
    if g.startswith(("thigh", "shin")):
        return "pants"
    if g.startswith("foot"):
        return "shoe"
    return "shirt"


data = json.dumps({"v": [[round(c, 4) for c in v] for v in verts], "f": [fc for _, fc in faces],
                   "m": [color(g) for g, _ in faces],
                   "c": {"shirt": [90, 140, 200], "skin": [230, 190, 160], "pants": [70, 80, 110],
                         "shoe": [60, 60, 70]}})
open(os.path.join(here, "viewer.html"), "w", encoding="utf-8").write(
    tpl.replace("__MESH__", data).replace("__STATS__", f"{len(verts)} 頂点 / {len(faces)} 面 / {tris} 三角形"))
print(f"vertices={len(verts)} faces={len(faces)} triangles={tris}")
