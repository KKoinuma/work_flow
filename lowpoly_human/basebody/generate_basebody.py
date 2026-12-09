"""四角ポリゴンだけでできた人体の素体 (A ポーズ) を作る。

作り方
1. 粗いケージ (かご) を箱モデリングの要領で作る
   - 胴体: 12 角形の輪を縦に重ねる
   - 胴体の下の面から脚、横の面から腕、上の面から首と頭を押し出す (腕・脚は 6 角形、首は 8 角形の断面)
   - 手: 手首の 6 角形から 10 角形の手のひらへつなぎ、指 4 本と親指を押し出す
   - 足: 足首から下へ押し出し (かかと)、前の面を前へ押し出す (つま先)
2. Catmull-Clark 細分割を 1 回かけ (結果はすべて四角形)、頂点を滑らかな極限曲面の上へ移す

座標: Y 上向き、正面 +Z、単位 m、左右対称
使い方: python3 generate_basebody.py [出力先フォルダ]
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
LEVELS = 1          # 細分割の回数 (最後に頂点を滑らかな面の上へ移す)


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

    def extrude(self, fi, steps, hint, ab=None):
        """面 fi を押し出す。steps: [(中心, 向き u, 断面の半幅 s, 半幅 t), ...]。
        断面の形は元の面の形を拡大縮小したもの。返り値: 各段の側面の番号のリスト"""
        ab = ab or self.coords(self.F[fi], hint)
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
def torso_ring(y, a, w, zf, zfs, zbs, zb, drop=0.0):
    """胴体の輪 (12 頂点)
    前: 0(-a) 1(0) 2(+a) / 右横: 3(前寄り) 4(中) 5(後寄り) / 後: 6(+a) 7(0) 8(-a) / 左横: 9 10 11
    drop: 横の頂点を下げる量 (肩のなで肩)"""
    zf, zfs, zbs, zb = zf + BODY_Z, zfs + BODY_Z, zbs + BODY_Z, zb + BODY_Z
    zm = (zfs + zbs) / 2
    ya, ys = y - drop * 0.25, y - drop
    return [(-a, ya, zf * TORSO_ROUND_F), (0, y, zf), (a, ya, zf * TORSO_ROUND_F), (w, ys, zfs), (w * 1.02, ys, zm), (w, ys, zbs),
            (a, ya, zb * TORSO_ROUND_B), (0, y, zb), (-a, ya, zb * TORSO_ROUND_B), (-w, ys, zbs), (-w * 1.02, ys, zm), (-w, ys, zfs)]


def resample(rows, n):
    """表の行を線形補間して n 行にする (最初と最後の行はそのまま)"""
    out = []
    for k in range(n):
        x = k * (len(rows) - 1) / (n - 1)
        i = min(int(x), len(rows) - 2)
        f = x - i
        out.append(tuple(a + (b - a) * f for a, b in zip(rows[i], rows[i + 1])))
    return out


TORSO = [  # 高さ, 中央の半幅, 横の半幅, 前, 前寄り, 後寄り, 後, なで肩 (1 行 = 1 本の輪)
    (0.885, 0.020, 0.186, 0.155, 0.118, -0.045, -0.068, 0.0),    # 股
    (0.983, 0.075, 0.178, 0.150, 0.112, -0.058, -0.096, 0.0),    # 腰・おしり
    (1.071, 0.070, 0.136, 0.128, 0.088, -0.040, -0.060, 0.0),    # 腰のくびれ
    (1.178, 0.074, 0.113, 0.140, 0.105, -0.030, -0.045, 0.0),    # ウエスト
    (1.285, 0.086, 0.140, 0.180, 0.130, -0.058, -0.080, 0.0),    # 胸
    (1.400, 0.092, 0.164, 0.170, 0.120, -0.080, -0.102, 0.0),    # 脇の高さ
    (1.555, 0.058, 0.172, 0.040, 0.042, -0.072, -0.095, -0.004), # 肩の上
]
BODY_Z = -0.018      # 胴体と頭を前後にずらす量
TORSO_ROUND_F = 0.88  # 前の角の頂点の前後位置 (中央に対する割合, 小さいほど丸い)
TORSO_ROUND_B = 0.92
# 輪の高さを前の真ん中で下げて、おなかの線を U 字に曲げる (網目の流れ)
# 輪の番号: (前の中央, 前の ±a, 前寄りの横, 後の ±a, 後の中央) の上下のずれ
TORSO_BEND = {
    1: (-0.055, -0.040, -0.008, 0.0, 0.0),
    2: (-0.070, -0.050, -0.012, 0.0, 0.0),
    3: (-0.055, -0.040, -0.010, 0.0, 0.0),
    4: (-0.025, -0.018, -0.005, 0.0, 0.0),
}
TORSO_SPLIT = (2, 3, 4)  # この行と次の行の間に中間の輪を足す (横線を増やして網目を正方形に近づける)
ARM_ROW = 8          # 腕を出す側面の段 (輪 8 と輪 9 の間)
ARM_DOWN = 39.5      # 腕を水平から下げる角度
ARM_FWD = 2.0        # 腕を少し前へ
ARM_LEN = 1.09       # 腕の長さの倍率
ARM_THICK = 1.18     # 腕の太さの倍率


def ring8(P):
    """12 頂点の輪から 8 頂点の輪を作る (縦の線を減らして参照の網目の粗さに合わせる)
    0 前 / 1 右前 / 2 右横 / 3 右後 / 4 後 / 5 左後 / 6 左横 / 7 左前"""
    cz = (P[1][2] + P[7][2]) / 2
    def out(p, k, kx=None):
        kx = k if kx is None else kx
        return [p[0] * kx, p[1], cz + (p[2] - cz) * k]
    avg = lambda p, q: [(p[i] + q[i]) / 2 for i in range(3)]
    K, KS, KF = RING8_K
    return [out(P[1], KF), out(avg(P[2], P[3]), K), out(P[4], 1.0, KS), out(avg(P[5], P[6]), K),
            out(P[7], KF), out(avg(P[8], P[9]), K), out(P[10], 1.0, KS), out(avg(P[11], P[0]), K)]


def build():
    cg = Cage()
    rows = []
    for j, r in enumerate(TORSO):
        rows.append(r)
        if j in TORSO_SPLIT:
            rows.append(tuple((a + b) / 2 for a, b in zip(r, TORSO[j + 1])))
    R = []
    for j, r in enumerate(rows):
        ring = [list(p) for p in torso_ring(*r)]
        cf, af, sf, ab, cb = TORSO_BEND.get(j, (0, 0, 0, 0, 0))
        for i, dy in ((1, cf), (0, af), (2, af), (3, sf), (11, sf), (6, ab), (8, ab), (7, cb)):
            ring[i][1] += dy
        R.append([cg.vert(p) for p in ring8(ring)])
    n = 8
    side = {}
    for j in range(len(R) - 1):
        for i in range(n):
            k = (i + 1) % n
            cg.F.append([R[j][i], R[j][k], R[j + 1][k], R[j + 1][i]])
            side[(j, i)] = len(cg.F) - 1
    V = cg.V
    # 股: 左右の脚の 6 角形と、その間の 8 枚の四角形
    b = R[0]
    y0 = rows[0][0]
    zf, zb = V[b[0]][2], V[b[4]][2]
    zm = (zf + zb) / 2
    ax = CROTCH_HALF
    Cf = cg.vert((0, y0 - 0.010, zm + (zf - zm) * 0.85))
    C = cg.vert((0, y0 - 0.030, zm))
    Cb = cg.vert((0, y0 - 0.010, zm + (zb - zm) * 0.85))
    Rf = cg.vert((ax, y0 - 0.008, zm + (zf - zm) * 0.80))
    Rm = cg.vert((ax, y0 - 0.025, zm))
    Rb = cg.vert((ax, y0 - 0.008, zm + (zb - zm) * 0.80))
    Lf = cg.vert((-ax, y0 - 0.008, zm + (zf - zm) * 0.80))
    Lm = cg.vert((-ax, y0 - 0.025, zm))
    Lb = cg.vert((-ax, y0 - 0.008, zm + (zb - zm) * 0.80))
    cg.F.append([b[3], b[2], b[1], Rf, Rm, Rb]); legR = len(cg.F) - 1
    cg.F.append([b[7], b[6], b[5], Lb, Lm, Lf]); legL = len(cg.F) - 1
    cg.F += [[b[0], b[7], Lf, Cf], [Rf, b[1], b[0], Cf], [Cf, Lf, Lm, C], [Rm, Rf, Cf, C],
             [C, Lm, Lb, Cb], [Rb, Rm, C, Cb], [Cb, Lb, b[5], b[4]], [b[3], Rb, Cb, b[4]]]
    # 肩の上: 左右の四角形と首の 8 角形 (首から肩へ放射状の線になる)
    t = R[-1]
    yt = rows[-1][0]
    zm = (V[t[0]][2] + V[t[4]][2]) / 2
    Rt = cg.vert((SHOULDER_TOP_X, yt - 0.004, zm))
    Lt = cg.vert((-SHOULDER_TOP_X, yt - 0.004, zm))
    cg.F += [[t[1], t[2], t[3], Rt], [t[5], t[6], t[7], Lt]]
    cg.F.append([t[0], t[1], Rt, t[3], t[4], t[5], Lt, t[7]]); neck_f = len(cg.F) - 1
    # 腕: 横の 2 面を 1 つの 6 角形にして押し出す
    arm_f = {}
    for sgn, i0 in ((1, 1), (-1, 5)):
        j = ARM_ROW
        f1, f2 = side[(j, i0)], side[(j, i0 + 1)]
        cg.F[f1] = [R[j][i0], R[j][i0 + 1], R[j][(i0 + 2) % n], R[j + 1][(i0 + 2) % n], R[j + 1][i0 + 1], R[j + 1][i0]]
        cg.F[f2] = None
        arm_f[sgn] = f1
    for sgn, f in ((-1, legL), (1, legR)):
        legs(cg, f, sgn)
    for sgn in (1, -1):
        arm(cg, arm_f[sgn], sgn)
    head(cg, neck_f)
    # 消した面を詰める
    cg.F = [f for f in cg.F if f is not None]
    cg.check()
    return cg


RING8_K = (1.15, 1.08, 1.03)   # 8 頂点の輪: 斜めの頂点を外へ出す量, 横, 前後
LEG_SQUARE = 0.97              # 脚の断面の外側の頂点の位置 (1 で四角)
LEG_ROOT = (1.30, 1.06)        # 脚の付け根の輪の大きさ (穴に対する倍率: 横, 前後)
ARM_BASE_SHIFT = 0.012         # 腕の付け根を外へずらす量
CROTCH_HALF = 0.026            # 股の内側の頂点の x
SHOULDER_TOP_X = 0.100         # 肩の上の頂点の x


def legs(cg, fi, sgn):
    X = sgn
    down = [0, -1, 0]
    hint = [0, 0, 1]
    st = [  # 高さ, x, z, 半幅(横), 半幅(前後)
        (0.813, 0.100, -0.008, 0.108, 0.115),
        (0.693, 0.122, -0.018, 0.106, 0.098),
        (0.586, 0.138, -0.014, 0.070, 0.080),
        (0.49, 0.155, -0.030, 0.052, 0.068),  # ひざ
        (0.42, 0.166, -0.068, 0.066, 0.090),
        (0.32, 0.182, -0.090, 0.068, 0.078),  # ふくらはぎ
        (0.20, 0.204, -0.098, 0.050, 0.040),
        (0.095, 0.220, -0.090, 0.042, 0.050), # 足首
    ]
    # 付け根: 股の穴と同じ大きさの輪を少し下に置いてから太ももへ広げる
    c0 = cg.centroid(cg.F[fi])
    _, s_, t_ = frame(down, hint)
    es = max(abs(dot(sub(cg.V[i], c0), s_)) for i in cg.F[fi])
    et = max(abs(dot(sub(cg.V[i], c0), t_)) for i in cg.F[fi])
    st = [(c0[1] - 0.06, abs(c0[0]) + 0.004, c0[2] + 0.004, es * LEG_ROOT[0], et * LEG_ROOT[1])] + st[1:]
    steps = []
    P = [[X * x, y, z] for y, x, z, _, _ in st]
    for k, (y, x, z, hs, ht) in enumerate(st):
        u = norm(sub(P[min(k + 1, len(P) - 1)], P[max(k - 1, 0)]))
        steps.append((P[k], u, hs, ht))
    # 付け根の輪は穴の形のまま、その先は外側の頂点を外へ寄せた四角に近い断面にする
    ab = cg.coords(cg.F[fi], hint)
    cg.extrude(fi, steps[:1], hint, ab)
    sq = [((1 if a > 0 else -1) * max(abs(a), LEG_SQUARE) if abs(a) > 0.2 else a, b) for a, b in ab]
    cg.extrude(fi, steps[1:], hint, sq)
    # かかと: 下へ
    sides = cg.extrude(fi, [([X * 0.224, 0.010, -0.118], down, 0.066, 0.080)], hint)[0]
    # つま先: 前の側面を前へ
    front = max(sides, key=lambda k: cg.centroid(cg.F[k])[2])
    toe = [  # z, 高さの中心, 半幅(横), 半幅(高さ)
        (0.000, 0.038, 0.082, 0.046),
        (0.080, 0.026, 0.092, 0.034),
        (0.150, 0.019, 0.080, 0.024),
    ]
    cg.extrude(front, [([X * (0.228 + 0.006 * k), y, z], [0, 0, 1], hs, ht)
                       for k, (z, y, hs, ht) in enumerate(toe)], [0, 1, 0])


def arm(cg, fi, sgn):
    X = sgn
    a, f = math.radians(ARM_DOWN), math.radians(ARM_FWD)
    u = norm([X * math.cos(a), -math.sin(a), math.sin(f)])
    base = add(cg.centroid(cg.F[fi]), [X * ARM_BASE_SHIFT, 0, 0])
    hint = [0, 0, 1]
    # 付け根の穴の大きさ (腕の向きの断面で)
    _, s_, t_ = frame(u, hint)
    es = max(abs(dot(sub(cg.V[i], base), s_)) for i in cg.F[fi])
    et = max(abs(dot(sub(cg.V[i], base), t_)) for i in cg.F[fi])
    st = [  # 肩からの距離, 半幅(上下), 半幅(前後)
        (0.080, es * 0.95, et * 1.05),
        (0.110, 0.051, 0.062),
        (0.170, 0.056, 0.057),
        (0.230, 0.053, 0.054),
        (0.280, 0.045, 0.048),   # ひじ
        (0.335, 0.052, 0.054),
        (0.405, 0.041, 0.043),
        (0.470, 0.029, 0.036),   # 手首
    ]
    thick = lambda d: 1 + (ARM_THICK - 1) * min(max((d - 0.11) / 0.10, 0), 1)   # 肩の近くは太くしない
    st = st[:1] + [(d * ARM_LEN, hs * thick(d), ht * thick(d)) for d, hs, ht in resample(st[1:], 6)]
    cg.extrude(fi, [(add(base, mul(u, d)), u, hs, ht) for d, hs, ht in st], hint)
    hand(cg, fi, add(base, mul(u, st[-1][0])), u, X)


def hand(cg, fi, wrist, u, X):
    # 手のひらは腕の向きと前後方向 (Z) を含む面。手のひらは体の方を向く
    hu = norm(add(u, [0, -0.30, 0]))
    # 手のひらは前を向き、指は体の正面から見て広がる (手の幅は腕に垂直な上外向き)
    hint = norm([X * -hu[1], abs(hu[0]), 0])
    _, s, t = frame(hu, hint)
    hw, th = 0.050, 0.020
    # 手首の輪 -> 手のひらの輪 (10 頂点)
    W = cg.F[fi]
    wab = cg.coords(W, hint, u)
    pts = [(th, hw * (1 - 0.5 * k)) for k in range(5)] + [(-th, -hw * (1 - 0.5 * k)) for k in range(5)]
    tag = [("top", k) for k in range(5)] + [("bot", 4 - k) for k in range(5)]
    area = lambda P: sum(P[i][0] * P[(i + 1) % len(P)][1] - P[(i + 1) % len(P)][0] * P[i][1] for i in range(len(P)))
    if (area(wab) > 0) != (area(pts) > 0):
        pts, tag = pts[::-1], tag[::-1]
    c0 = add(wrist, mul(hu, 0.045))
    P = [cg.vert(add(c0, add(mul(s, a), mul(t, b)))) for a, b in pts]
    ang = [math.atan2(b / hw, a / th) for a, b in pts]
    # 手首の頂点を手のひらの頂点へ、順番を保って割り当てる (角度の差が最小になる回転を選ぶ)
    nw0 = len(wab)
    best = None
    for off in range(10):
        kk = [(off + round(i * 10 / nw0)) % 10 for i in range(nw0)]
        e = sum(abs(math.remainder(ang[q] - math.atan2(b, a), 2 * math.pi)) for q, (a, b) in zip(kk, wab))
        if best is None or e < best[0]:
            best = (e, kk)
    k = best[1]
    nw = len(W)
    for i in range(nw):
        k1, k2 = k[i], k[(i + 1) % nw]
        seq = [P[(k1 + q) % 10] for q in range((k2 - k1) % 10 + 1)]
        cg.F.append([W[i], W[(i + 1) % nw]] + seq[::-1])
    cg.F[fi] = P
    vtag = dict(zip(P, tag))
    # 手のひら: 2 段
    s1 = cg.extrude(fi, [(add(wrist, mul(hu, 0.080)), hu, th * 1.05, hw * 1.08),
                         (add(wrist, mul(hu, 0.125)), hu, th * 0.95, hw * 1.0)], hint)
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
    lens = {0.5: 0.080, 1.5: 0.090, 2.5: 0.084, 3.5: 0.070}
    for f_, (_, kk) in zip(fq, quads):
        base = cg.centroid(cg.F[f_])
        off = (2 - kk) / 2        # +1.5 .. -1.5
        du = norm(add(hu, mul(t, 0.14 * off)))
        L = lens[kk]
        cg.extrude(f_, [(add(base, mul(du, L * q)), du, th * w, 0.0145 * w)
                        for q, w in ((0.5, 0.75), (1.0, 0.55))], hint)
    # 親指: 手のひら 1 段目の前側の側面から
    thumb = max(s1[0], key=lambda q: dot(cg.centroid(cg.F[q]), t))
    tb = cg.centroid(cg.F[thumb])
    du = norm(add(mul(hu, 0.55), add(mul(t, 0.75), [0, 0, 0.45])))
    cg.extrude(thumb, [(add(tb, mul(du, d)), du, w, w) for d, w in ((0.028, 0.017), (0.055, 0.014), (0.078, 0.011))],
               [0, 1, 0] if abs(du[1]) < 0.9 else [1, 0, 0])


def head(cg, fi):
    """首の 8 角形から首と頭を作る。各段の輪は前後で奥行きを変え、前後に傾けられる。
    てっぺんは中心に 1 頂点を置いて 4 つの四角形でふさぐ"""
    # 断面の形は首の付け根の形によらず一定 (前中央から右回り: 長方形の角と辺の中点)
    ab = [(0, 1), (-1, 0.95), (-1, 0), (-1, -0.95), (0, -1), (1, -0.95), (1, 0), (1, 0.95)]
    sx = frame([0, 1, 0], [0, 0, 1])[1][0]   # 断面の a 軸の x 向き (-1)
    st = [  # 高さ, 前後の中心, 半幅(横), 前の奥行き, 後の奥行き, 前の高さのずれ, 前を細くする割合
        HEAD_COLLAR,
        HEAD_NECK0,
        HEAD_NECK,
        HEAD_JAW,
        HEAD_CHEEK,
        HEAD_BROW,
    ]
    py, pz = HEAD_JAW[0], HEAD_JAW[1]   # 頭を大きくするときの中心 (あごの輪)
    big = lambda y, zc, k: (py + (y - py) * k, pz + (zc - pz) * k)
    for j, (y, zc, hs, hf, hb, tilt, taper) in enumerate(st):
        if j >= 3:   # あごから上を HEAD_SCALE 倍
            k = HEAD_SCALE
            (y, zc), hs, hf, hb, tilt = big(y, zc, k), hs * k, hf * k, hb * k, tilt * k
        N = []
        for a, b in ab:
            x = sx * hs * a * (1 - taper * max(b, 0))
            z = zc + BODY_Z + (hf if b > 0 else hb) * b
            N.append(cg.vert((x, y + tilt * b, z)))
        cg.bridge(cg.F[fi], N)
        cg.F[fi] = N
    L = cg.F[fi]
    ty, tz = big(HEAD_TOP[0], HEAD_TOP[1], HEAD_SCALE)
    C = cg.vert((0, ty, tz + BODY_Z))
    cg.F[fi] = [L[0], L[1], L[2], C]
    cg.F += [[L[2], L[3], L[4], C], [L[4], L[5], L[6], C], [L[6], L[7], L[0], C]]


HEAD_SCALE = 1.00      # 頭 (あごから上) の大きさの倍率
HEAD_COLLAR = (1.560, -0.010, 0.070, 0.052, 0.068, 0.0, 0.0)  # 首の付け根の外側 (肩の上を平らに保つ)
HEAD_NECK0 = (1.580, -0.008, 0.045, 0.040, 0.052, 0.004, 0.0)  # 首の付け根
HEAD_NECK = (1.612, 0.002, 0.043, 0.040, 0.046, 0.006, 0.0)   # 首
HEAD_JAW = (1.630, 0.036, 0.078, 0.110, 0.100, -0.075, 0.25)   # あご (前が低い)
HEAD_CHEEK = (1.706, 0.036, 0.093, 0.112, 0.112, 0.0, 0.05)   # ほお・目の高さ
HEAD_BROW = (1.800, 0.036, 0.084, 0.100, 0.090, 0.0, 0.0)     # ひたい
HEAD_TOP = (1.890, 0.034)                                      # てっぺん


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


def to_limit(V, F):
    """四角形メッシュの頂点を Catmull-Clark の極限曲面の上へ移す"""
    nb = [set() for _ in V]
    diag = [[] for _ in V]
    val = [0] * len(V)
    for f in F:
        for j in range(4):
            v, e1, d, e2 = f[j], f[(j + 1) % 4], f[(j + 2) % 4], f[(j + 3) % 4]
            nb[v].update((e1, e2))
            diag[v].append(d)
            val[v] += 1
    out = []
    for i, p in enumerate(V):
        n = val[i]
        e = [sum(V[j][k] for j in nb[i]) for k in range(3)]
        d = [sum(V[j][k] for j in diag[i]) for k in range(3)]
        out.append([(n * n * p[k] + 4 * e[k] + d[k]) / (n * (n + 5)) for k in range(3)])
    return out


# ---------------- 筋肉の起伏 ----------------
# 滑らかにした後の面を法線方向へ少し押し出す / へこませる。左右対称 (x は絶対値で見る)
# ("bump", x, y, 半径x, 半径y, 向き, 量) : だ円のふくらみ。向きと法線が合う面だけに効く
# ("line", x0, y0, x1, y1, 幅, 向き, 量) : 線に沿ったふくらみ (量が負ならみぞ)
FRONT, BACK = (0, 0, 1), (0, 0, -1)
RELIEF_GAIN = 2.0    # 起伏の強さ
RELIEF = [
    ("bump", 0.080, 1.360, 0.065, 0.050, FRONT, 0.007),          # 大胸筋
    ("line", 0.000, 1.298, 0.150, 1.311, 0.014, FRONT, -0.007),  # 胸の下のみぞ
    ("line", 0.000, 1.293, 0.000, 1.450, 0.012, FRONT, -0.004),  # 胸の真ん中のみぞ
    ("line", 0.020, 1.530, 0.150, 1.550, 0.010, FRONT, 0.004),   # 鎖骨
    ("bump", 0.000, 1.116, 0.090, 0.080, FRONT, 0.006),          # おなか
    ("line", 0.150, 1.045, 0.035, 0.934, 0.014, FRONT, -0.007),  # 足の付け根のみぞ
    ("bump", 0.215, 1.450, 0.060, 0.070, (1, 0.3, 0), 0.010),    # 三角筋
    ("bump", 0.100, 1.560, 0.050, 0.040, (0, 1, -0.3), 0.006),   # 僧帽筋
    ("bump", 0.085, 1.391, 0.060, 0.070, BACK, 0.007),           # 肩甲骨
    ("line", 0.000, 1.045, 0.000, 1.500, 0.015, BACK, -0.006),   # 背骨のみぞ
    ("bump", 0.085, 0.947, 0.070, 0.070, BACK, 0.005),           # おしり
    ("line", 0.030, 0.867, 0.150, 0.867, 0.012, BACK, -0.008),   # おしりの下のみぞ
    ("bump", 0.130, 0.717, 0.050, 0.090, FRONT, 0.006),          # 太もも前
    ("bump", 0.125, 0.586, 0.035, 0.050, (-0.5, 0, 1), 0.007),   # ひざ上の内側
    ("bump", 0.157, 0.505, 0.030, 0.035, FRONT, 0.008),          # ひざの皿
    ("bump", 0.160, 0.455, 0.030, 0.020, FRONT, -0.004),         # ひざ下
    ("bump", 0.178, 0.420, 0.045, 0.060, BACK, 0.004),           # ふくらはぎ
    ("bump", 0.170, 0.410, 0.040, 0.060, (-1, 0, -0.5), 0.005),  # ふくらはぎの内側
]


def vertex_normals(V, F):
    N = [[0.0, 0.0, 0.0] for _ in V]
    for f in F:
        n = cross(sub(V[f[2]], V[f[0]]), sub(V[f[3 % len(f)]], V[f[1]]))
        for i in f:
            N[i] = add(N[i], n)
    return [norm(n) for n in N]


def relief(V, F):
    N = vertex_normals(V, F)
    out = []
    for p, n in zip(V, N):
        sx = 1 if p[0] >= 0 else -1
        x, y = abs(p[0]), p[1]
        h = 0.0
        for r in RELIEF:
            if r[0] == "bump":
                _, cx, cy, rx, ry, d, amp = r
                g = math.exp(-((x - cx) / rx) ** 2 - ((y - cy) / ry) ** 2)
            else:
                _, x0, y0, x1, y1, w, d, amp = r
                ex, ey = x1 - x0, y1 - y0
                t = min(max(((x - x0) * ex + (y - y0) * ey) / (ex * ex + ey * ey), 0), 1)
                g = math.exp(-(((x - x0 - t * ex) ** 2 + (y - y0 - t * ey) ** 2) / w ** 2))
            if g < 1e-3:
                continue
            dd = norm([d[0] * sx, d[1], d[2]])
            h += RELIEF_GAIN * amp * g * max(dot(n, dd), 0) ** 2
        out.append(add(p, mul(n, h)))
    return out


def write(V, F, outdir, name, cage):
    os.makedirs(outdir, exist_ok=True)
    with open(os.path.join(outdir, name + ".obj"), "w") as f:
        f.write(f"# base body (quad mesh) {len(V)} verts {len(F)} faces, Y-up, front +Z, meters\n")
        for v in V:
            f.write("v %.5f %.5f %.5f\n" % tuple(v))
        for fc in F:
            f.write("f " + " ".join(str(i + 1) for i in fc) + "\n")
    tpl = open(os.path.join(HERE, "viewer_gl_template.html"), encoding="utf-8").read()
    data = json.dumps({"v": [[round(c, 4) for c in v] for v in V], "f": F, "m": [0] * len(F),
                       "c": [[200, 205, 215]]}, separators=(",", ":"))
    h = max(v[1] for v in V) - min(v[1] for v in V)
    stats = f"{name} — {len(V)} 頂点 / {len(F)} 面 (すべて四角形) / 身長 {h:.2f} m / ケージ {cage} 頂点"
    html = tpl.replace("__MESH__", data).replace("__STATS__", stats)
    with open(os.path.join(outdir, name + "_viewer.html"), "w", encoding="utf-8") as f:
        f.write(html)
    return stats


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else HERE
    cg = build()
    V, F = cg.V, cg.F
    if os.environ.get("CAGE"):
        write(V, F, out, "basebody_cage", len(V))
    for _ in range(LEVELS):
        V, F = catmull_clark(V, F)
    V = to_limit(V, F)
    V = relief(V, F)
    print(write(V, F, out, "basebody", len(cg.V)))
