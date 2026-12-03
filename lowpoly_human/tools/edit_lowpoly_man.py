"""Lowpoly_Man.fbx を読み込み、次の修正をして OBJ とビューアを書き出す。

  1. へそを無くす (へその小さなひし形の頂点を1点にまとめ、周りと同じ高さにする)
  2. 股間のふくらみを抑える (出っ張った頂点を周りと同じ高さにそろえる)
  3. 腕を下ろす (FBX のボーンとスキンウェイトで肩・腕を回転)

使い方: python3 tools/edit_lowpoly_man.py Lowpoly_Man.fbx 出力フォルダ [腕の角度(度, 既定 75)]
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


def soften_groin(m, flat=0.065):
    """股間正面の出っ張った頂点を、周り (下腹部・太ももの付け根 約6.8cm) より少し内側の高さにそろえる"""
    V = m["verts"]
    region = [i for i, p in enumerate(V) if abs(p[0]) < 0.04 and 0.90 < p[1] < 0.95 and p[2] > flat]
    before = max(V[i][2] for i in region)
    for i in region:
        V[i][2] = flat - 0.004 * abs(V[i][0]) / 0.04  # 中央をわずかに高く、なだらかに
    return f"股間: 頂点{len(region)}個の前への出っ張りを {before*100:.1f}cm → {flat*100:.1f}cm に抑制"


def lower_arms(m, angle=75.0, shoulder_part=12.0):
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

    def rotz(p, piv, deg):
        a = math.radians(deg); c, s = math.cos(a), math.sin(a)
        x, y = p[0] - piv[0], p[1] - piv[1]
        return [piv[0] + c * x - s * y, piv[1] + s * x + c * y, p[2]]

    total = [0.0] * len(V)   # 全ボーンの重みの合計 (正規化用)
    for _, wts in bones.values():
        for i, w in wts.items():
            total[i] += w
    moved = [[0.0, 0.0, 0.0] for _ in V]
    for bn, (head, wts) in bones.items():
        side = bn[-2:]
        if side not in (".L", ".R") or bn.startswith(("upper_leg", "lower_leg", "foot", "toe")):
            for i, w in wts.items():   # 腕以外のボーンは動かさない
                for k in range(3):
                    moved[i][k] += w * V[i][k]
            continue
        sgn = 1 if side == ".L" else -1          # .L は +X 側 → 時計回りで下へ
        sh_head = bones["shoulder" + side][0]
        ua_head = bones["upper_arm" + side][0]
        for i, w in wts.items():
            p = rotz(V[i], sh_head, -sgn * shoulder_part)
            if not bn.startswith("shoulder"):    # 上腕より先は肩の回転に加えて上腕の付け根で回す
                p = rotz(p, rotz(ua_head, sh_head, -sgn * shoulder_part), -sgn * (angle - shoulder_part))
            for k in range(3):
                moved[i][k] += w * p[k]
    for i in range(len(V)):
        if total[i] > 0:
            V[i] = [moved[i][k] / total[i] for k in range(3)]
    return f"腕: 肩で{shoulder_part:.0f}°+上腕で{angle - shoulder_part:.0f}° (計{angle:.0f}°) 下ろす"


if __name__ == "__main__":
    src, out = sys.argv[1], sys.argv[2]
    ang = float(sys.argv[3]) if len(sys.argv) > 3 else 75.0
    m = read_mesh(src)
    for msg in (remove_navel(m), soften_groin(m), lower_arms(m, ang)):
        print(msg)
    write_outputs(m, out, "Lowpoly_Man_edited", " (edited: no navel, softened groin, arms down)")
