"""Lowpoly_Man.fbx を読み込み、次の修正をして OBJ とビューアを書き出す。

  1. へそを無くす (へその小さなひし形の頂点を1点にまとめ、周りと同じ高さにする)
  2. 股間まわりの面を作り直して、1枚のなめらかな平らな面にする
  3. 腰のくびれを抑える (ウエストの横幅を腰〜胸の直線に近づける)
  4. 肩幅を少し広げ、ひじを少し曲げて腕を自然に下ろす (FBX のボーンとスキンウェイトで変形)

使い方: python3 tools/edit_lowpoly_man.py Lowpoly_Man.fbx 出力フォルダ [--steps navel,groin,waist,arms] [--drop 80] [--widen 0]
        既定はへそを無くし、腕を自然に下ろす (--steps navel,arms)。すべて行うときは --steps navel,groin,waist,arms
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fbx_to_obj import read_mesh, write_outputs  # noqa: E402


def neighbors(faces, n):
    nb = [set() for _ in range(n)]
    for f in faces:
        for a, b in zip(f, f[1:] + f[:1]):
            nb[a].add(b); nb[b].add(a)
    return nb


def remove_navel(m):
    V, faces = m["verts"], m["faces"]
    # へそ: 腹の正面中央 (高さ 1.10〜1.25m) で周囲より最もへこんだ頂点
    nb = neighbors(faces, len(V))
    cand = [i for i, p in enumerate(V) if abs(p[0]) < 0.005 and 1.10 < p[1] < 1.25 and p[2] > 0]
    def dent(i):
        return sum(V[j][2] for j in nb[i]) / len(nb[i]) - V[i][2]
    c = max(cand, key=dent)
    ring = [i for i, p in enumerate(V) if math.dist(p, V[c]) < 0.02 and p[2] > 0]
    outer = {j for i in ring for j in nb[i]} - set(ring)
    z = sum(V[j][2] for j in outer if abs(V[j][0]) < 0.06) / max(1, sum(1 for j in outer if abs(V[j][0]) < 0.06))
    V[c] = [0.0, sum(V[i][1] for i in ring) / len(ring), z]
    remap = {i: c for i in ring}
    newf, newuv = [], []
    for f, fu in zip(faces, m["fuv"]):
        f2, u2 = [], []
        for a, b in zip(f, fu or f):
            a = remap.get(a, a)
            if not f2 or f2[-1] != a:
                f2.append(a); u2.append(b)
        while len(f2) > 1 and f2[0] == f2[-1]:
            f2.pop(); u2.pop()
        if len(set(f2)) >= 3:
            newf.append(f2); newuv.append(u2 if fu else [])
    removed = len(faces) - len(newf)
    m["faces"], m["fuv"] = newf, newuv
    return f"へそ: 頂点{len(ring)}個を1点に統合, 面{removed}枚を削除"


def smoothstep(a, b, x):
    t = min(1.0, max(0.0, (x - a) / (b - a)))
    return t * t * (3 - 2 * t)


def solve(A, b):
    """小さな連立一次方程式をガウスの消去法で解く"""
    n = len(b)
    M = [row[:] + [b[r]] for r, row in enumerate(A)]
    for c in range(n):
        piv = max(range(c, n), key=lambda r: abs(M[r][c]))
        M[c], M[piv] = M[piv], M[c]
        for r in range(n):
            if r != c:
                f = M[r][c] / M[c][c]
                M[r] = [M[r][k] - f * M[c][k] for k in range(n + 1)]
    return [M[r][n] / M[r][r] for r in range(n)]


def flatten_groin(m, ax=0.22, ay=0.09, cy=0.97, blend=0.06):
    """股間まわり (下腹部の下側・V 字の溝・中央・太ももの付け根) の面を作り直し、
    1枚のなめらかな面にする。
      1) 範囲 (正面の楕円: 横 ±ax, 縦 cy±ay) のすぐ外側の頂点に、なめらかな曲面
         z = c0 + c1*y + c2*y^2 + c3*x^2 + c4*x^2*y (左右対称) を最小二乗であてはめる
      2) 範囲内の頂点の奥行き (z) をその曲面の上に置き直す (縁の近くは元の形となめらかにつなぐ)
      3) 股の下側 (奥まった面) は動かさない
    面の数・つながり・UV は変えないので、テクスチャもそのまま使える。"""
    V, faces = m["verts"], m["faces"]
    nb = neighbors(faces, len(V))
    e = lambda p: (p[0] / ax) ** 2 + ((p[1] - cy) / ay) ** 2
    free = [i for i, p in enumerate(V) if e(p) < 1 and p[2] > 0.04 and p[1] > 0.915 and nb[i]]
    fs = set(free)
    ring = {j for i in free for j in nb[i] if j not in fs and V[j][2] > 0.04}
    basis = lambda p: [1.0, p[1], p[1] ** 2, p[0] ** 2, p[0] ** 2 * p[1]]
    A = [[0.0] * 5 for _ in range(5)]; b = [0.0] * 5
    for j in ring:
        f = basis(V[j])
        for r in range(5):
            b[r] += f[r] * V[j][2]
            for c in range(5):
                A[r][c] += f[r] * f[c]
    for r in range(5):
        A[r][r] += 1e-9
    coef = solve(A, b)
    fit = lambda p: sum(c * f for c, f in zip(coef, basis(p)))
    resid = max(abs(fit(V[j]) - V[j][2]) for j in ring)
    center = [i for i in free if abs(V[i][0]) < 0.04 and 0.92 < V[i][1] < 0.95]
    before = max(V[i][2] for i in center)
    for i in free:
        t = smoothstep(1.0, 1.0 - blend / ay, e(V[i]))  # 縁 (e≈1) で 0、内側で 1
        V[i][2] += t * (fit(V[i]) - V[i][2])
    nf = sum(1 for f in faces if all(i in fs for i in f))
    after = max(V[i][2] for i in center)
    return (f"股間: 頂点{len(free)}個 (面{nf}枚+周り) をなめらかな1枚の曲面の上に作り直し "
            f"(縁とのずれ 最大{resid*100:.1f}cm), 中央の前への出っ張り {before*100:.1f}cm → {after*100:.1f}cm")


def reduce_waist(m, keep=0.8, y_hip=0.97, y_chest=1.34):
    """腰のくびれを (1-keep) の割合だけ埋める。T ポーズのまま胴体の横幅だけを広げる"""
    V = m["verts"]
    def width(y):
        xs = [abs(p[0]) for p in V if abs(p[1] - y) < 0.03 and abs(p[0]) < 0.25]
        return max(xs)
    w_hip, w_chest = width(y_hip), width(y_chest)
    cache, narrowest = {}, (1.0, 9.0)
    for i, p in enumerate(V):
        y = p[1]
        if not (y_hip < y < y_chest) or abs(p[0]) > 0.25:
            continue
        key = round(y, 2)
        if key not in cache:
            w = width(key)
            t = (key - y_hip) / (y_chest - y_hip)
            line = w_hip + (w_chest - w_hip) * t          # 腰と胸をまっすぐ結んだ幅
            cache[key] = max(1.0, (w + (1 - keep) * (line - w)) / w)
            narrowest = min(narrowest, (w, key))
        band = smoothstep(y_hip, y_hip + 0.06, y) * (1 - smoothstep(y_chest - 0.06, y_chest, y))
        V[i][0] *= 1 + (cache[key] - 1) * band
    w0 = narrowest[0]
    return f"腰: くびれ {(w_hip - w0)*100:.1f}cm → 約{(w_hip - w0)*keep*100:.1f}cm (片側, 高さ{narrowest[1]:.2f}m)"


def rot_pivot(p, piv, axis, deg):
    if axis == "t":   # 平行移動 (piv が移動量)
        return [p[k] + piv[k] for k in range(3)]
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    q = [p[k] - piv[k] for k in range(3)]
    if axis == "z":   # XY 平面で回す (腕を下ろす)
        q = [c * q[0] - s * q[1], s * q[0] + c * q[1], q[2]]
    else:             # XZ 平面で回す (T ポーズで指の開き・ひじの曲げ)
        q = [c * q[0] - s * q[2], q[1], s * q[0] + c * q[2]]
    return [q[k] + piv[k] for k in range(3)]


def pose_arms(m, drop=78.0, shoulder_part=14.0, elbow=14.0, close_fingers=False, widen=0.03,
              converge={"Index": 4.0, "Ring": 4.0, "Little": 8.0},
              shift={"Index": 0.006, "Ring": 0.006, "Little": 0.013}):
    """T ポーズ → 指を閉じる → ひじを少し前に曲げる → 肩・腕を下ろす (スキンウェイトで変形)"""
    objs, root, V = m["objs"], m["root"], m["verts"]
    byid = {n.props[0]: n for n in objs.children if n.props and isinstance(n.props[0], int)}
    name = lambda i: byid[i].props[1].split("\x00")[0]
    child_of = {}
    for c in root.find("Connections").children:
        p = c.props
        if p[0] == "OO" and p[1] in byid and p[2] in byid:
            child_of.setdefault(p[2], []).append(p[1])
    bones = {}  # 名前 → (頭の位置[m], {頂点: 重み})
    for cl in (n for n in objs.findall("Deformer") if n.props[2] == "Cluster"):
        bid = next(b for b in child_of.get(cl.props[0], []) if byid[b].props[2] == "LimbNode")
        tl = cl.find("TransformLink").props[0]
        idx = cl.find("Indexes").props[0] if cl.find("Indexes") else []
        w = cl.find("Weights").props[0] if cl.find("Weights") else []
        bones[name(bid)] = ([tl[12] / 100, tl[13] / 100, tl[14] / 100], dict(zip(idx, w)))
    head = lambda n: bones[n][0]
    ang = lambda a, b: math.degrees(math.atan2(head(b)[2] - head(a)[2], head(b)[0] - head(a)[0]))

    def chain(bn):
        """ボーン bn に掛ける変換 [(軸, 支点, 角度)] を T ポーズ側から順に返す"""
        side = bn[-2:]
        if side not in (".L", ".R") or bn.startswith(("upper_leg", "lower_leg", "foot", "toe")):
            return []
        sgn = 1 if side == ".L" else -1
        ops = []
        finger = bn.split(" ")[0]
        if close_fingers and finger in ("Index", "Ring", "Little") and "ProximalRoot" not in bn:
            d = ang(f"Middle Proximal{side}", f"Middle Distal{side}") - \
                ang(f"{finger} Proximal{side}", f"{finger} Distal{side}")
            d = (d + 180) % 360 - 180
            # さらに中指側へ寄せて指どうしを付ける (指先が中指に近づく向きに回す)
            mp, fp = head(f"Middle Proximal{side}"), head(f"{finger} Proximal{side}")
            md = [head(f"Middle Distal{side}")[k] - mp[k] for k in (0, 2)]
            cross = md[0] * (fp[2] - mp[2]) - md[1] * (fp[0] - mp[0])
            d -= math.copysign(converge[finger], cross)
            ops.append(("y", head(f"{finger} Proximal{side}"), d))
            # 付け根のすき間を詰めるため、指全体を中指側へ平行移動する
            ml = math.hypot(*md)
            perp = [-md[1] / ml, md[0] / ml]          # 中指の向きに垂直 (cross が正の側)
            k = -math.copysign(shift[finger], cross)
            ops.append(("t", [perp[0] * k, 0.0, perp[1] * k], 0))
        if close_fingers and finger == "Thumb" and "ProximalRoot" not in bn:
            ops.append(("y", head(f"Thumb Proximal{side}"), -sgn * 8.0))   # 親指を人差し指に寄せる
        if not bn.startswith(("shoulder", "upper_arm")):
            ops.append(("y", head("lower_arm" + side), sgn * elbow))     # ひじを前へ曲げる
        if not bn.startswith("shoulder"):
            ops.append(("z", head("upper_arm" + side), -sgn * (drop - shoulder_part)))
        ops.append(("z", head("shoulder" + side), -sgn * shoulder_part))
        # 肩幅を広げる: 腕は widen、鎖骨 (shoulder) は 6 割だけ外へずらし、胸とのつながりをなだらかに
        ops.append(("t", [sgn * widen * (0.6 if bn.startswith("shoulder") else 1.0), 0.0, 0.0], 0))
        return ops

    total = [0.0] * len(V)
    moved = [[0.0, 0.0, 0.0] for _ in V]
    for bn, (_, wts) in bones.items():
        ops = chain(bn)
        # 支点はすべて T ポーズ座標。内側 (指) の変換を先に掛け、外側 (肩) へ順に掛ける
        for i, w in wts.items():
            p = V[i]
            for axis, piv, deg in ops:
                p = rot_pivot(p, piv, axis, deg)
            for k in range(3):
                moved[i][k] += w * p[k]
            total[i] += w
    for i in range(len(V)):
        if total[i] > 0:
            V[i] = [moved[i][k] / total[i] for k in range(3)]
    return (f"腕: 計{drop:.0f}° 下ろす (肩{shoulder_part:.0f}°), ひじ{elbow:.0f}° 前へ, 肩幅 +{widen*200:.0f}cm, "
            f"指{'を閉じる' if close_fingers else 'はそのまま'}")


def skin_weights(m):
    """頂点ごとの {ボーン名: 重み}"""
    objs, root = m["objs"], m["root"]
    byid = {n.props[0]: n for n in objs.children if n.props and isinstance(n.props[0], int)}
    child_of = {}
    for c in root.find("Connections").children:
        p = c.props
        if p[0] == "OO" and p[1] in byid and p[2] in byid:
            child_of.setdefault(p[2], []).append(p[1])
    W = {}
    for cl in (n for n in objs.findall("Deformer") if n.props[2] == "Cluster"):
        bid = next(b for b in child_of.get(cl.props[0], []) if byid[b].props[2] == "LimbNode")
        nm = byid[bid].props[1].split("\x00")[0]
        if cl.find("Indexes"):
            for i, w in zip(cl.find("Indexes").props[0], cl.find("Weights").props[0]):
                W.setdefault(i, {})[nm] = w
    return W


def _newell(V, f):
    n = [0.0, 0.0, 0.0]
    for a, b in zip(f, f[1:] + f[:1]):
        p, q = V[a], V[b]
        n[0] += (p[1] - q[1]) * (p[2] + q[2]); n[1] += (p[2] - q[2]) * (p[0] + q[0]); n[2] += (p[0] - q[0]) * (p[1] + q[1])
    return n


def decimate_torso(m, ratio=0.5):
    """胴体 (腰・背骨・胸のボーンが主に動かす部分) の頂点を減らす。
    - 胴体の内側の頂点だけを、隣の頂点へまとめる (辺をつぶす)。誤差が小さい順 (二次誤差) に行う
    - 腕・脚・首とのつなぎ目、UV の切れ目、中心線から外れる動きは固定して形と UV を保つ
    - 左右の対になる辺を同時につぶして左右対称を保つ
    頂点番号は変えずに使わなくなった頂点を残す (スキンウェイトで腕を動かすため)。最後に詰める"""
    V, faces, fuv = m["verts"], m["faces"], m["fuv"]
    W = skin_weights(m)
    torso_b = {"Hips", "Spine", "Chest"}
    def is_torso(i):
        return i in W and max(W[i], key=W[i].get) in torso_b
    nb = [set() for _ in V]
    vuv = {}
    for f, fu in zip(faces, fuv):
        for a, b in zip(f, f[1:] + f[:1]):
            nb[a].add(b); nb[b].add(a)
        for a, u in zip(f, fu):
            vuv.setdefault(a, set()).add(u)
    used = {i for f in faces for i in f}
    free = {i for i in used if is_torso(i) and len(vuv.get(i, ())) == 1 and all(is_torso(j) for j in nb[i])}
    # 左右の対応
    key = {}
    for i in used:
        key.setdefault((round(V[i][0], 4), round(V[i][1], 4), round(V[i][2], 4)), i)
    mirror = {i: key.get((round(-V[i][0], 4), round(V[i][1], 4), round(V[i][2], 4))) for i in used}
    free = {i for i in free if mirror.get(i) is not None}
    # 二次誤差 (各頂点のまわりの面の平面)
    Q = {i: [0.0] * 10 for i in used}
    def addq(q, n, d):
        a, b, c = n
        for k, v in enumerate((a*a, a*b, a*c, a*d, b*b, b*c, b*d, c*c, c*d, d*d)):
            q[k] += v
    for f in faces:
        n = _newell(V, f); l = math.sqrt(sum(x * x for x in n)) or 1
        n = [x / l for x in n]; d = -sum(n[k] * V[f[0]][k] for k in range(3))
        for i in f:
            addq(Q[i], n, d)
    def err(q, p):
        x, y, z = p
        a = q
        return (a[0]*x*x + 2*a[1]*x*y + 2*a[2]*x*z + 2*a[3]*x + a[4]*y*y + 2*a[5]*y*z + 2*a[6]*y
                + a[7]*z*z + 2*a[8]*z + a[9])
    vf = {i: set() for i in used}
    for k, f in enumerate(faces):
        for i in f:
            vf[i].add(k)
    alive = [True] * len(faces)
    start = len(free)
    target = int(start * ratio)
    removed = 0

    def can_collapse(b, a):
        """b を a へまとめられるか (面が裏返らない・穴やねじれができない)"""
        if a not in nb[b]:
            return False
        common = nb[a] & nb[b]
        shared = [k for k in vf[b] if alive[k] and a in faces[k]]
        if len(common) > 2 + sum(1 for k in shared if len(faces[k]) > 3):
            return False
        for k in vf[b]:
            if not alive[k] or a in faces[k]:
                continue
            f = faces[k]
            n0 = _newell(V, f)
            n1 = _newell(V, [a if i == b else i for i in f])
            if sum(x * y for x, y in zip(n0, n1)) <= 0.2 * math.sqrt(sum(x*x for x in n0) * sum(y*y for y in n1)):
                return False
        return True

    def collapse(b, a):
        ua = next(iter(vuv[a]))
        for k in list(vf[b]):
            if not alive[k]:
                continue
            f, fu = faces[k], fuv[k]
            nf, nu = [], []
            for i, u in zip(f, fu):
                if i == b:
                    i, u = a, ua
                if not nf or nf[-1] != i:
                    nf.append(i); nu.append(u)
            while len(nf) > 1 and nf[0] == nf[-1]:
                nf.pop(); nu.pop()
            if len(set(nf)) < 3:
                alive[k] = False
                for i in f:
                    vf.get(i, set()).discard(k)
            else:
                faces[k], fuv[k] = nf, nu
                vf[a].add(k)
        for j in nb[b]:
            nb[j].discard(b)
            if j != a:
                nb[j].add(a); nb[a].add(j)
        nb[a].discard(a); nb[b] = set()
        Q[a] = [x + y for x, y in zip(Q[a], Q[b])]
        free.discard(b)

    while removed < target:
        best = None
        for b in free:
            mb = mirror[b]
            for a in nb[b]:
                if b == mb and abs(V[a][0]) > 1e-6:   # 中心線上の頂点は中心線上へ
                    continue
                c = err([x + y for x, y in zip(Q[a], Q[b])], V[a])
                if best is None or c < best[0]:
                    best = (c, b, a)
        if best is None:
            break
        # 誤差の小さい順に試し、できるものを1組つぶす
        cands = []
        for b in free:
            for a in nb[b]:
                if b == mirror[b] and abs(V[a][0]) > 1e-6:
                    continue
                cands.append((err([x + y for x, y in zip(Q[a], Q[b])], V[a]), b, a))
        cands.sort()
        done = False
        for c, b, a in cands:
            mb, ma = mirror[b], mirror.get(a)
            if ma is None or not can_collapse(b, a):
                continue
            if mb != b and (mb not in free or ma not in nb[mb] or mb == ma or a == mb):
                continue
            collapse(b, a); removed += 1
            if mb != b and can_collapse(mb, ma):
                collapse(mb, ma); removed += 1
            done = True
            break
        if not done:
            break
    keep = [k for k in range(len(faces)) if alive[k]]
    m["faces"] = [faces[k] for k in keep]; m["fuv"] = [fuv[k] for k in keep]
    tor_before = sum(1 for i in used if is_torso(i))
    tor_after = len({i for f in m["faces"] for i in f if is_torso(i)})
    return (f"胴体: 頂点 {tor_before} → {tor_after} (内側の{start}個のうち{removed}個をまとめた), "
            f"面 {len(faces)} → {len(m['faces'])}")


def compact(m):
    """使われていない頂点と UV を取り除いて番号を詰める"""
    used = sorted({i for f in m["faces"] for i in f})
    remap = {o: n for n, o in enumerate(used)}
    m["verts"] = [m["verts"][o] for o in used]
    m["faces"] = [[remap[i] for i in f] for f in m["faces"]]
    if m["uv"]:
        uused = sorted({u for fu in m["fuv"] for u in fu})
        ur = {o: n for n, o in enumerate(uused)}
        m["uv"] = [c for o in uused for c in m["uv"][2 * o:2 * o + 2]]
        m["fuv"] = [[ur[u] for u in fu] for fu in m["fuv"]]


STEPS = {
    "navel": ("no navel", lambda m, a: remove_navel(m)),
    "groin": ("flat groin", lambda m, a: flatten_groin(m)),
    "waist": ("less waist", lambda m, a: reduce_waist(m)),
    "arms": ("arms down", lambda m, a: pose_arms(m, a.drop, widen=a.widen)),
    "torso": ("fewer torso verts", lambda m, a: decimate_torso(m, a.torso_ratio)),
}
ORDER = ["navel", "groin", "waist", "torso", "arms"]   # 腕はスキンウェイトの頂点番号を使うので最後

if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="Lowpoly_Man.fbx を修正して OBJ とビューアを書き出す")
    ap.add_argument("src"); ap.add_argument("out")
    ap.add_argument("--steps", default="navel,torso,arms",
                    help="行う修正をカンマ区切りで (navel,groin,waist,torso,arms)。"
                         "既定: navel,torso,arms (へそを無くし、胴体の頂点を減らし、腕を下ろす)")
    ap.add_argument("--drop", type=float, default=80.0, help="arms: 腕を下ろす角度 (度)。肩幅そのままなら 82 まで体に食い込まない")
    ap.add_argument("--torso-ratio", type=float, default=0.5, help="torso: 胴体の内側の頂点を減らす割合")
    ap.add_argument("--widen", type=float, default=0.0, help="arms: 肩幅を片側何 m 広げるか (既定 0 = 元のまま)")
    a = ap.parse_args()
    steps = [s.strip() for s in a.steps.split(",") if s.strip()]
    steps = sorted(steps, key=ORDER.index)
    m = read_mesh(a.src)
    for st in steps:
        print(STEPS[st][1](m, a))
    compact(m)
    write_outputs(m, a.out, "Lowpoly_Man_edited", " (edited: " + ", ".join(STEPS[s][0] for s in steps) + ")")
