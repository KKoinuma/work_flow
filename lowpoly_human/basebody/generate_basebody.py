"""四角ポリゴンだけでできた人体の素体 (A ポーズ) を作る。

作り方
1. 粗いケージ (かご) を箱モデリングの要領で作る
   - 胴体: 8 角形の輪を縦に重ねる
   - 胴体の下の面から脚、横の面から腕、上の面から首と頭を押し出す
   - 手: 手首の 4 角形から 10 角形の手のひらへつなぎ、指 4 本と親指を押し出す
   - 足: 足首から下へ押し出し (かかと)、前の面を前へ押し出す (つま先)
2. Catmull-Clark 細分割を 2 回かけて滑らかにする (結果はすべて四角形)

座標: Y 上向き、正面 +Z、単位 m、左右対称
使い方: python3 generate_basebody.py [出力先フォルダ]
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
LEVELS = 2          # 細分割の回数


# ---------------- ベクトル ----------------
def add(a, b): return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
def sub(a, b): return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
def mul(a, s): return [a[0] * s, a[1] * s, a[2] * s]
def dot(a, b): return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
def cross(a, b): return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
def norm(a):
    l = math.sqrt(dot(a, a)) or 1.0
    return mul(a, 1 / l)
def lerp(a, b, t): return add(a, mul(sub(b, a), t))


def frame(u, hint):
    """u 方向の断面の座標軸 (s, t)。t は hint に近い向き"""
    u = norm(u)
    t = norm(sub(hint, mul(u, dot(hint, u))))
    s = cross(t, u)
    return u, s, t


class Cage:
    def __init__(self):
        self.V, self.F = [], []

    def vert(self, p):
        self.V.append(list(p))
        return len(self.V) - 1

    def centroid(self, loop):
        c = [0.0, 0.0, 0.0]
        for i in loop:
            c = add(c, self.V[i])
        return mul(c, 1 / len(loop))

    def normal(self, loop):
        n = [0.0, 0.0, 0.0]
        for a, b in zip(loop, loop[1:] + loop[:1]):
            n = add(n, cross(self.V[a], self.V[b]))
        return norm(n)

    def coords(self, loop, hint, u=None):
        """面の頂点の断面座標 (各軸で -1..1 に正規化)"""
        u = u or self.normal(loop)
        _, s, t = frame(u, hint)
        c = self.centroid(loop)
        ab = [(dot(sub(self.V[i], c), s), dot(sub(self.V[i], c), t)) for i in loop]
        ma = max(abs(a) for a, _ in ab) or 1
        mb = max(abs(b) for _, b in ab) or 1
        return [(a / ma, b / mb) for a, b in ab]

    def bridge(self, L, N, fi=None):
        """輪 L (面 fi の頂点順) と新しい輪 N の間に側面を張る。N の各頂点は L の各頂点に対応"""
        sides = []
        for i in range(len(L)):
            j = (i + 1) % len(L)
            self.F.append([L[i], L[j], N[j], N[i]])
            sides.append(len(self.F) - 1)
        return sides

    def extrude(self, fi, steps, hint):
        """面 fi を押し出す。steps: [(中心, 向き u, 断面の半幅 s, 半幅 t), ...]。
        断面の形は元の面の形を拡大縮小したもの。返り値: 各段の側面の番号のリスト"""
        ab = self.coords(self.F[fi], hint)
        allsides = []
        for c, u, hs, ht in steps:
            L = self.F[fi]
            _, s, t = frame(u, hint)
            N = [self.vert(add(c, add(mul(s, hs * a), mul(t, ht * b)))) for a, b in ab]
            allsides.append(self.bridge(L, N))
            self.F[fi] = N
        return allsides

    def check(self):
        """閉じた多様体で、向きがそろっているか"""
        de = {}
        for f in self.F:
            for a, b in zip(f, f[1:] + f[:1]):
                assert (a, b) not in de, ("向きの重複", a, b)
                de[(a, b)] = 1
        bad = [e for e in de if (e[1], e[0]) not in de]
        assert not bad, ("穴", bad[:5])


# ---------------- 体のケージ ----------------
def torso_ring(y, a, w, zf, zfs, zbs, zb, xs=1.0):
    """胴体の輪: 0(-a,前) 1(+a,前) 2(+w,前寄り) 3(+w,後寄り) 4(+a,後) 5(-a,後) 6(-w,後寄り) 7(-w,前寄り)"""
    return [(-a, y, zf), (a, y, zf), (w, y, zfs), (w, y, zbs), (a, y, zb), (-a, y, zb), (-w, y, zbs), (-w, y, zfs)]


TORSO = [  # 高さ, 中央の半幅, 横の半幅, 前, 前寄り, 後寄り, 後
    (0.85, 0.065, 0.185, 0.090, 0.065, -0.085, -0.135),   # 股
    (0.97, 0.092, 0.200, 0.120, 0.088, -0.105, -0.160),   # 腰・おしり
    (1.09, 0.088, 0.180, 0.112, 0.072, -0.075, -0.108),   # ウエスト
    (1.22, 0.105, 0.215, 0.148, 0.100, -0.090, -0.125),   # 胸
    (1.35, 0.110, 0.255, 0.140, 0.095, -0.095, -0.130),   # 脇の高さ
    (1.47, 0.065, 0.255, 0.070, 0.055, -0.065, -0.085),   # 肩の上
]
ARM_ROW = 4          # 腕を出す側面の段 (輪 4 と輪 5 の間)
ARM_DOWN = 47.0      # 腕を水平から下げる角度
ARM_FWD = 6.0        # 腕を少し前へ


def build():
    cg = Cage()
    R = [[cg.vert(p) for p in torso_ring(*r)] for r in TORSO]
    side = {}
    for j in range(len(R) - 1):
        for i in range(8):
            k = (i + 1) % 8
            cg.F.append([R[j][i], R[j][k], R[j + 1][k], R[j + 1][i]])
            side[(j, i)] = len(cg.F) - 1
    b, t = R[0], R[-1]
    cg.F += [[b[7], b[6], b[5], b[0]], [b[0], b[5], b[4], b[1]], [b[1], b[4], b[3], b[2]]]
    leg_f = {-1: len(cg.F) - 3, 1: len(cg.F) - 1}
    cg.F += [[t[0], t[5], t[6], t[7]], [t[1], t[4], t[5], t[0]], [t[2], t[3], t[4], t[1]]]
    neck_f = len(cg.F) - 2

    for sgn in (1, -1):
        legs(cg, leg_f[sgn], sgn)
        arm(cg, side[(ARM_ROW, 2 if sgn > 0 else 6)], sgn)
    head(cg, neck_f)
    cg.check()
    return cg


def legs(cg, fi, sgn):
    X = sgn
    down = [0, -1, 0]
    hint = [0, 0, 1]
    st = [  # 高さ, x, z, 半幅(横), 半幅(前後)
        (0.74, 0.118, 0.000, 0.128, 0.130),
        (0.61, 0.121, 0.005, 0.108, 0.112),
        (0.48, 0.124, 0.014, 0.074, 0.080),   # ひざ
        (0.40, 0.126, 0.000, 0.078, 0.090),
        (0.30, 0.128, -0.010, 0.078, 0.088),  # ふくらはぎ
        (0.17, 0.130, -0.005, 0.052, 0.058),
        (0.09, 0.132, -0.002, 0.044, 0.050),  # 足首
    ]
    steps = []
    for y, x, z, hs, ht in st:
        u = norm([X * 0.03, -1, 0])
        steps.append(([X * x, y, z], u, hs, ht))
    cg.extrude(fi, steps, hint)
    # かかと: 下へ
    sides = cg.extrude(fi, [([X * 0.132, 0.020, -0.010], down, 0.050, 0.062)], hint)[0]
    # つま先: 前の側面を前へ
    front = max(sides, key=lambda k: cg.centroid(cg.F[k])[2])
    toe = [  # z, 高さの中心, 半幅(横), 半幅(高さ)
        (0.085, 0.034, 0.056, 0.040),
        (0.155, 0.026, 0.058, 0.028),
        (0.205, 0.020, 0.048, 0.018),
    ]
    cg.extrude(front, [([X * (0.134 + 0.004 * k), y, z], [0, 0, 1], hs, ht)
                       for k, (z, y, hs, ht) in enumerate(toe)], [0, 1, 0])


def arm(cg, fi, sgn):
    X = sgn
    a, f = math.radians(ARM_DOWN), math.radians(ARM_FWD)
    u = norm([X * math.cos(a), -math.sin(a), math.sin(f)])
    base = cg.centroid(cg.F[fi])
    base = add(base, [-X * 0.045, 0, 0])
    hint = [0, 0, 1]
    st = [  # 肩からの距離, 半幅(上下), 半幅(前後)
        (0.07, 0.090, 0.082),
        (0.15, 0.072, 0.068),
        (0.23, 0.062, 0.060),
        (0.29, 0.052, 0.054),   # ひじ
        (0.35, 0.058, 0.058),
        (0.43, 0.046, 0.046),
        (0.50, 0.034, 0.040),   # 手首
    ]
    cg.extrude(fi, [(add(base, mul(u, d)), u, hs, ht) for d, hs, ht in st], hint)
    hand(cg, fi, add(base, mul(u, 0.50)), u, X)


def hand(cg, fi, wrist, u, X):
    # 手のひらは腕の向きと前後方向 (Z) を含む面。手のひらは体の方を向く
    hu = norm(add(u, [0, -0.25, 0]))
    hint = [0, 0, 1]
    _, s, t = frame(hu, hint)
    hw, th = 0.050, 0.020
    # 手首の輪 (4 頂点) -> 手のひらの輪 (10 頂点)
    W = cg.F[fi]
    wab = cg.coords(W, hint, u)
    pts = [(th, hw * (1 - 0.5 * k)) for k in range(5)] + [(-th, -hw * (1 - 0.5 * k)) for k in range(5)]
    tag = [("top", k) for k in range(5)] + [("bot", 4 - k) for k in range(5)]
    area = lambda P: sum(P[i][0] * P[(i + 1) % len(P)][1] - P[(i + 1) % len(P)][0] * P[i][1] for i in range(len(P)))
    if (area(wab) > 0) != (area(pts) > 0):
        pts, tag = pts[::-1], tag[::-1]
    c0 = add(wrist, mul(hu, 0.03))
    P = [cg.vert(add(c0, add(mul(s, a), mul(t, b)))) for a, b in pts]
    ang = [math.atan2(b / hw, a / th) for a, b in pts]
    k = []
    for a, b in wab:
        tw = math.atan2(b, a)
        k.append(min(range(10), key=lambda q: abs(math.remainder(ang[q] - tw, 2 * math.pi))))
    for i in range(4):
        k1, k2 = k[i], k[(i + 1) % 4]
        seq = [P[(k1 + q) % 10] for q in range((k2 - k1) % 10 + 1)]
        cg.F.append([W[i], W[(i + 1) % 4]] + seq[::-1])
    cg.F[fi] = P
    vtag = dict(zip(P, tag))
    # 手のひら: 2 段
    s1 = cg.extrude(fi, [(add(wrist, mul(hu, 0.065)), hu, th * 1.05, hw * 1.08),
                         (add(wrist, mul(hu, 0.105)), hu, th * 0.95, hw * 1.0)], hint)
    # 指のつけ根の輪にも同じ印を付ける (押し出しは頂点順を保つ)
    for old, new in zip(P, cg.F[fi]):
        vtag[new] = vtag[old]
    N = cg.F[fi]
    quads = []
    n = len(N)
    for x in range(n):
        a_, b_ = N[x], N[(x + 1) % n]
        if vtag[a_][0] == "top" and vtag[b_][0] == "top":
            ka, kb = vtag[a_][1], vtag[b_][1]
            c_ = next(v for v in N if vtag[v] == ("bot", kb))
            d_ = next(v for v in N if vtag[v] == ("bot", ka))
            quads.append(([a_, b_, c_, d_], (ka + kb) / 2))
    cg.F[fi] = quads[0][0]
    for q, _ in quads[1:]:
        cg.F.append(q)
    fq = [fi] + list(range(len(cg.F) - len(quads) + 1, len(cg.F)))
    # 指 (t の正の側 = 前が人差し指)
    lens = {0.5: 0.080, 1.5: 0.090, 2.5: 0.085, 3.5: 0.068}
    for f_, (_, kk) in zip(fq, quads):
        base = cg.centroid(cg.F[f_])
        off = (2 - kk) / 2        # +1.5 .. -1.5
        du = norm(add(hu, mul(t, 0.06 * off)))
        L = lens[kk]
        cg.extrude(f_, [(add(base, mul(du, L * q)), du, th * w, 0.0125 * w)
                        for q, w in ((0.5, 0.75), (1.0, 0.55))], hint)
    # 親指: 手のひら 1 段目の前側の側面から
    thumb = max(s1[0], key=lambda q: dot(cg.centroid(cg.F[q]), t))
    tb = cg.centroid(cg.F[thumb])
    du = norm(add(mul(hu, 0.55), add(mul(t, 0.75), mul(s, -0.35))))
    cg.extrude(thumb, [(add(tb, mul(du, d)), du, w, w) for d, w in ((0.028, 0.017), (0.055, 0.014), (0.078, 0.011))],
               [0, 1, 0] if abs(du[1]) < 0.9 else [1, 0, 0])


def head(cg, fi):
    up = [0, 1, 0]
    hint = [0, 0, 1]
    st = [  # 高さ, z, 半幅(横), 半幅(前後)
        (1.52, 0.000, 0.080, 0.082),
        (1.575, 0.010, 0.074, 0.082),  # あご下
        (1.63, 0.022, 0.098, 0.118),
        (1.70, 0.016, 0.110, 0.132),
        (1.77, 0.006, 0.104, 0.126),
        (1.83, 0.000, 0.070, 0.085),
    ]
    cg.extrude(fi, [([0, y, z], up, hs, ht) for y, z, hs, ht in st], hint)


# ---------------- Catmull-Clark ----------------
def catmull_clark(V, F):
    fp = [mul([sum(V[i][k] for i in f) for k in range(3)], 1 / len(f)) for f in F]
    ef = {}
    for fi, f in enumerate(F):
        for a, b in zip(f, f[1:] + f[:1]):
            ef.setdefault((min(a, b), max(a, b)), []).append(fi)
    NV = []
    ep = {}
    vf = [[] for _ in V]
    ve = [[] for _ in V]
    for fi, f in enumerate(F):
        for i in f:
            vf[i].append(fi)
    for e, fs in ef.items():
        a, b = e
        ve[a].append(e); ve[b].append(e)
    for i, p in enumerate(V):
        n = len(vf[i])
        Fa = mul([sum(fp[f][k] for f in vf[i]) for k in range(3)], 1 / n)
        Ra = mul([sum((V[a][k] + V[b][k]) / 2 for a, b in ve[i]) for k in range(3)], 1 / len(ve[i]))
        NV.append(mul(add(add(Fa, mul(Ra, 2)), mul(p, n - 3)), 1 / n))
    nv = len(V)
    for e, fs in ef.items():
        a, b = e
        q = add(add(V[a], V[b]), add(fp[fs[0]], fp[fs[1]]))
        ep[e] = len(NV)
        NV.append(mul(q, 0.25))
    fpi = []
    for p in fp:
        fpi.append(len(NV))
        NV.append(p)
    NF = []
    for fi, f in enumerate(F):
        n = len(f)
        for j in range(n):
            a, b, c = f[j - 1], f[j], f[(j + 1) % n]
            NF.append([b, ep[(min(b, c), max(b, c))], fpi[fi], ep[(min(a, b), max(a, b))]])
    return NV, NF


def write(V, F, outdir, name, cage):
    os.makedirs(outdir, exist_ok=True)
    with open(os.path.join(outdir, name + ".obj"), "w") as f:
        f.write(f"# base body (quad mesh) {len(V)} verts {len(F)} faces, Y-up, front +Z, meters\n")
        for v in V:
            f.write("v %.5f %.5f %.5f\n" % tuple(v))
        for fc in F:
            f.write("f " + " ".join(str(i + 1) for i in fc) + "\n")
    tpl = open(os.path.join(HERE, "..", "viewer_template.html"), encoding="utf-8").read()
    data = json.dumps({"v": [[round(c, 4) for c in v] for v in V], "f": F, "m": [0] * len(F),
                       "c": [[200, 205, 215]]}, separators=(",", ":"))
    h = max(v[1] for v in V) - min(v[1] for v in V)
    stats = f"{name} — {len(V)} 頂点 / {len(F)} 面 (すべて四角形) / 身長 {h:.2f} m / ケージ {cage} 頂点"
    html = tpl.replace("__MESH__", data).replace("__STATS__", stats).replace("ローポリ人体モデル", "素体")
    with open(os.path.join(outdir, name + "_viewer.html"), "w", encoding="utf-8") as f:
        f.write(html)
    return stats


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else HERE
    cg = build()
    V, F = cg.V, cg.F
    for _ in range(LEVELS):
        V, F = catmull_clark(V, F)
    print(write(V, F, out, "basebody", len(cg.V)))
