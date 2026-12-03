"""Blender アドオン「Base Human」のメッシュを、これまでの修正方針で作り直す。

  1. 腰のくびれを元の keep 割に抑える (ウエストの横幅を腰〜胸の直線に近づける)
  2. 肩幅を左右それぞれ widen [m] 広げる
  3. ひじを elbow 度前に曲げ、腕を drop 度下ろす (ボーンが無いので、肩・ひじの輪切りの位置で
     頂点ごとに動かす割合を決めて変形する)
  4. 鼻と耳を付ける (顔の正面と頭の側面の面を押し出す)
  ※ 股間はもともと平らで、へそも無いので変更しない

使い方: python3 tools/edit_basehuman.py base_human_mesh_data.py 出力フォルダ [--original]
        (--original を付けると修正せず元のまま書き出す)
出力:   出力フォルダ/base_human/ (アドオン一式、メッシュだけ差し替え), base_human.zip,
        BaseHuman_edited.obj, BaseHuman_edited_viewer.html
"""
import math
import os
import shutil
import sys
import zipfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import basehuman_io as B  # noqa: E402
from fbx_to_obj import write_outputs  # noqa: E402


def ring_center(V, sel):
    pts = [V[i] for i in sel]
    return [sum(p[k] for p in pts) / len(pts) for k in range(3)]


def reduce_waist(V, keep=0.8, y_hip=1.045, y_chest=1.462, torso_x=0.23):
    """胴体の各輪切り (同じ高さの頂点) の横幅を、腰と胸を直線で結んだ幅に (1-keep) だけ近づける"""
    torso = lambda p: abs(p[0]) < torso_x
    def width(y):
        return max(abs(p[0]) for p in V if torso(p) and abs(p[1] - y) < 0.01)
    w_hip, w_chest = width(y_hip), width(y_chest)
    levels = sorted({round(p[1], 3) for p in V if torso(p) and y_hip + 0.01 < p[1] < y_chest - 0.01})
    msg, done, last = [], set(), -9.0
    for y in levels:
        if y - last < 0.01:      # ほぼ同じ高さの頂点は1つの輪切りとして扱う
            continue
        last = y
        w = width(y)
        line = w_hip + (w_chest - w_hip) * (y - y_hip) / (y_chest - y_hip)
        if line <= w:
            continue
        f = (w + (1 - keep) * (line - w)) / w
        for i, p in enumerate(V):
            if torso(p) and abs(p[1] - y) < 0.01 and i not in done:
                p[0] *= f; done.add(i)
        msg.append(f"高さ{y:.2f}m: {(line - w)*100:.1f}→{(line - w)*keep*100:.1f}cm")
    return "腰: くびれ(片側) " + ", ".join(msg)


def rot(p, piv, axis, deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    q = [p[k] - piv[k] for k in range(3)]
    if axis == "z":
        q = [c * q[0] - s * q[1], s * q[0] + c * q[1], q[2]]
    else:
        q = [c * q[0] - s * q[2], q[1], s * q[0] + c * q[2]]
    return [q[k] + piv[k] for k in range(3)]


def pose_arms(V, drop=78.0, elbow=14.0, widen=0.03, shoulder_share=0.6, armpit_share=0.3, arm_y=1.47):
    """T ポーズの腕を下ろす。輪切りは 肩(x≈0.2)・ひじ(x≈0.48)・手首(x≈0.75)。
    重み: 肩の輪 = 肩の変形 (回転 drop*shoulder_share, 外へ widen*0.6)
          上腕 = 腕全体 (回転 drop, 外へ widen)
          ひじの輪 = 上腕と前腕の中間, 前腕と手 = 前腕 (ひじで elbow 度前へ曲げてから腕全体)"""
    out = [p[:] for p in V]
    for sgn in (1, -1):
        X = lambda p: p[0] * sgn
        shoulder = [i for i, p in enumerate(V) if 0.155 < X(p) < 0.25 and p[1] > 1.54]
        armpit = [i for i, p in enumerate(V) if 0.155 < X(p) < 0.25 and abs(p[1] - 1.462) < 0.01]
        elbow_r = [i for i, p in enumerate(V) if 0.40 < X(p) < 0.56 and p[1] > arm_y]
        piv_s = ring_center(V, shoulder)
        piv_e = ring_center(V, elbow_r)
        def upper(p):
            p = rot(p, piv_s, "z", -sgn * drop)
            return [p[0] + sgn * widen, p[1], p[2]]
        def lower(p):
            return upper(rot(p, piv_e, "y", sgn * elbow))
        def sh(p):
            p = rot(p, piv_s, "z", -sgn * drop * shoulder_share)
            return [p[0] + sgn * widen * 0.6, p[1], p[2]]
        for i, p in enumerate(V):
            x = X(p)
            if (p[1] < arm_y and i not in armpit) or x < 0.155:
                continue
            if i in shoulder:
                out[i] = sh(p)
            elif i in armpit:   # 脇の下: 肩と同じく途中まで回し、胴体側へ寄せる
                q = rot(p, piv_s, "z", -sgn * drop * armpit_share)
                out[i] = [q[0] + sgn * widen * 0.3, q[1], q[2]]
            elif i in elbow_r:
                a, b = upper(p), lower(p)
                out[i] = [(a[k] + b[k]) / 2 for k in range(3)]
            elif x < piv_e[0]:
                out[i] = upper(p)
            else:
                out[i] = lower(p)
    V[:] = out
    return f"腕: {drop:.0f}° 下ろす (肩の輪は{drop*shoulder_share:.0f}°), ひじ{elbow:.0f}° 前へ, 肩幅 +{widen*200:.0f}cm"


def extrude(V, faces, fuvs, patch, move):
    """面の集まり patch (面番号) を押し出す。move(元の頂点座標) → 新しい座標。
    元の面は押し出した先へ置き換え、まわりに側面の四角形を足す (穴のない閉じた形を保つ)。
    UV は元の面の値を使い回す。"""
    pset = set(patch)
    edges = {}
    for k in patch:
        f = faces[k]
        for j in range(len(f)):
            edges[(f[j], f[(j + 1) % len(f)])] = (fuvs[k][j], fuvs[k][(j + 1) % len(f)])
    boundary = [e for e in edges if (e[1], e[0]) not in edges]
    newid = {}
    for k in patch:
        for i in faces[k]:
            if i not in newid:
                newid[i] = len(V); V.append(move(V[i]))
    for k in patch:
        faces[k] = [newid[i] for i in faces[k]]
    for a, b in boundary:
        ua, ub = edges[(a, b)]
        faces.append([a, b, newid[b], newid[a]]); fuvs.append([ua, ub, ub, ua])
    return len(newid)


def face_center(V, f):
    return [sum(V[i][k] for i in f) / len(f) for k in range(3)]


def find_face(V, faces, target, used=()):
    return min((k for k in range(len(faces)) if k not in used),
               key=lambda k: math.dist(face_center(V, faces[k]), target))


def add_nose_and_ears(V, faces, fuvs, nose=0.032, ear=0.016):
    """顔の正面に鼻、頭の左右に耳を押し出して付ける"""
    # 鼻: 正面中央の左右2面 (高さ約1.85m)。下の中央を一番前に出し、上 (鼻筋) は低く
    nf = [find_face(V, faces, [s * 0.016, 1.853, 0.093]) for s in (1, -1)]
    ys = [V[i][1] for k in nf for i in faces[k]]
    y0, y1 = min(ys), max(ys)
    def nose_move(p):
        t = (y1 - p[1]) / (y1 - y0)                  # 上 0 → 下 1
        mid = 1.0 - min(1.0, abs(p[0]) / 0.03)       # 中央 1 → 端 0
        return [p[0] * (1 - 0.35 * t), p[1] - 0.006 * t * mid,
                p[2] + nose * (0.25 + 0.75 * t) * (0.35 + 0.65 * mid)]
    n1 = extrude(V, faces, fuvs, nf, nose_move)
    # 耳: 側面の縦に並んだ2面 (高さ約1.83〜1.92m)。外へ出し、少し後ろへ倒して上を大きく
    n2 = 0
    for s in (1, -1):
        ef = [find_face(V, faces, [s * 0.081, 1.854, -0.015]), find_face(V, faces, [s * 0.081, 1.897, -0.018])]
        c = [sum(V[i][k] for f in ef for i in faces[f]) / sum(len(faces[f]) for f in ef) for k in range(3)]
        def ear_move(p, s=s, c=c):
            up = (p[1] - c[1]) / 0.05
            return [c[0] + s * ear * (1.0 + 0.3 * up) + (p[0] - c[0]) * 0.3,
                    c[1] + 0.005 + (p[1] - c[1]) * 0.75,
                    c[2] + (p[2] - c[2]) * 0.45 - 0.012 - 0.006 * up]
        n2 += extrude(V, faces, fuvs, ef, ear_move)
    return f"鼻と耳: 鼻 (前へ{nose*100:.1f}cm, 頂点+{n1}), 耳 (外へ{ear*100:.1f}cm, 左右で頂点+{n2}) を押し出して追加"


def penetration(V, T):
    """腕・手の頂点が胴体・脚の内側に入り込んだ最大量 [m] (横方向)"""
    arm = {i for i, p in enumerate(T) if abs(p[0]) > 0.3}
    body = [p for i, p in enumerate(V) if abs(T[i][0]) < 0.155]
    worst = 0.0
    for i in arm:
        p = V[i]
        near = [q for q in body if abs(q[1] - p[1]) < 0.04 and abs(q[2] - p[2]) < 0.03 and q[0] * p[0] > 0]
        if near:
            worst = max(worst, max(abs(q[0]) for q in near) - abs(p[0]))
    return worst


def build(src, outdir, drop=78.0, edit=True):
    mesh = B.load(src)[0]
    T = [B.to_yup(v) for v in mesh["vertices"]]
    V = [p[:] for p in T]
    faces = [f[:] for f in mesh["faces"]]
    uvs = mesh["uv_layers"][0][1] if mesh.get("uv_layers") else [[0.0, 0.0]] * sum(len(f) for f in faces)
    fuvs, k = [], 0
    for f in faces:
        fuvs.append([list(u) for u in uvs[k:k + len(f)]]); k += len(f)
    if edit:
        print(reduce_waist(V))
        print(pose_arms(V, drop))
        print(f"腕と体の食い込み: {penetration(V, T)*100:.1f}cm")
        print(add_nose_and_ears(V, faces, fuvs))
    else:
        print("修正なし: 元の Base Human のまま書き出す")
    loops = [u for fu in fuvs for u in fu]

    # アドオン一式 (メッシュデータだけ差し替え)
    srcdir = os.path.dirname(os.path.abspath(src))
    add = os.path.join(outdir, "base_human")
    os.makedirs(add, exist_ok=True)
    name = mesh["uv_layers"][0][0] if mesh.get("uv_layers") else "UVMap"
    edited = dict(mesh, vertices=[B.from_yup(p) for p in V], faces=faces, uv_layers=[(name, loops)])
    B.save(os.path.join(add, "base_human_mesh_data.py"), [edited])
    for name in ("__init__.py", "py2mesh.py", "py_mesh_type.py"):
        cand = [f for f in os.listdir(srcdir) if f.endswith(name) and "mesh_data" not in f]
        if cand and not os.path.exists(os.path.join(add, name)):
            shutil.copy(os.path.join(srcdir, cand[0]), os.path.join(add, name))
    with zipfile.ZipFile(os.path.join(outdir, "base_human.zip"), "w", zipfile.ZIP_DEFLATED) as z:
        for f in sorted(os.listdir(add)):
            if f.endswith(".py"):
                z.write(os.path.join(add, f), "base_human/" + f)

    # OBJ・ビューア (UV は面の角ごとの値をそのまま使う)
    flat_uv, fuv, k = [], [], 0
    for f in faces:
        fuv.append(list(range(k, k + len(f)))); k += len(f)
    for u in loops:
        flat_uv += [u[0], u[1]]
    m = {"ver": "BaseHuman", "objs": None, "verts": [[round(c, 5) for c in p] for p in V],
         "faces": faces, "fuv": fuv, "uv": flat_uv}
    if edit:
        write_outputs(m, outdir, "BaseHuman_edited", " (edited: waist 80%, wider shoulders, arms down, nose, ears)")
    else:
        write_outputs(m, outdir, "BaseHuman", " (original)")


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if a != "--original"]
    build(args[0], args[1], float(args[2]) if len(args) > 2 else 78.0, edit="--original" not in sys.argv)
