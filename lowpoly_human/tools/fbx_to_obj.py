"""バイナリ FBX のメッシュを OBJ と HTML ビューアに変換する。

使い方: python3 tools/fbx_to_obj.py 入力.fbx 出力フォルダ
出力:   <名前>.obj (Y軸上向き・メートル・UV付き), <名前>_viewer.html, <名前>_uv.png (Pillow があれば)
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fbx_reader  # noqa: E402


def prop70(node, name):
    p = node.find("Properties70") if node else None
    for c in (p.children if p else []):
        if c.props and c.props[0] == name:
            return c.props[4:]
    return None


def rot_matrix(rx, ry, rz):
    """FBX 既定の回転順 (XYZ: X→Y→Z の順に適用)"""
    rx, ry, rz = (math.radians(a) for a in (rx, ry, rz))
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    X = [[1, 0, 0], [0, cx, -sx], [0, sx, cx]]
    Y = [[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]
    Z = [[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]
    mul = lambda A, B: [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return mul(Z, mul(Y, X))


def read_mesh(src):
    ver, root = fbx_reader.load(src)
    objs = root.find("Objects")
    unit = (prop70(root.find("GlobalSettings"), "UnitScaleFactor") or [1.0])[0]  # 1単位 = unit cm
    geo = objs.find("Geometry")
    model = next((m for m in objs.findall("Model") if m.props[2] == "Mesh"), None)
    T = prop70(model, "Lcl Translation") or [0, 0, 0]
    Rm = rot_matrix(*(prop70(model, "Lcl Rotation") or [0, 0, 0]))
    S = prop70(model, "Lcl Scaling") or [1, 1, 1]
    k = unit / 100.0  # → メートル

    raw = geo.find("Vertices").props[0]
    verts = []
    for i in range(0, len(raw), 3):
        p = [raw[i] * S[0], raw[i + 1] * S[1], raw[i + 2] * S[2]]
        p = [sum(Rm[r][c] * p[c] for c in range(3)) + T[r] for r in range(3)]
        verts.append([round(c * k, 5) for c in p])

    pvi = geo.find("PolygonVertexIndex").props[0]
    uvl = next((c for c in geo.children if c.name == "LayerElementUV"), None)
    uv, uvi = (uvl.find("UV").props[0], uvl.find("UVIndex").props[0]) if uvl else ([], [])
    faces, fuv, cur, cu = [], [], [], []
    for n, i in enumerate(pvi):
        cur.append(i if i >= 0 else ~i)
        if uvi:
            cu.append(uvi[n])
        if i < 0:
            faces.append(cur); fuv.append(cu); cur, cu = [], []

    return {"ver": ver, "root": root, "objs": objs, "verts": verts, "faces": faces, "fuv": fuv, "uv": uv}


def write_outputs(mesh, outdir, name, note=""):
    ver, objs, verts, faces, fuv, uv = (mesh[k] for k in ("ver", "objs", "verts", "faces", "fuv", "uv"))
    os.makedirs(outdir, exist_ok=True)
    with open(os.path.join(outdir, name + ".obj"), "w") as f:
        src = f"{name}.fbx (FBX {ver})" if objs is not None else str(ver)
        f.write(f"# converted from {src}{note}, Y-up, meters, front = +Z\n")
        for v in verts:
            f.write("v %.5f %.5f %.5f\n" % tuple(v))
        for j in range(0, len(uv), 2):
            f.write("vt %.6f %.6f\n" % (uv[j], uv[j + 1]))
        for fc, fu in zip(faces, fuv):
            f.write("f " + " ".join(f"{a + 1}/{b + 1}" if fu else str(a + 1)
                                    for a, b in zip(fc, fu or fc)) + "\n")

    ys = [v[1] for v in verts]
    tris = sum(len(fc) - 2 for fc in faces)
    bones = sum(1 for m in objs.findall("Model") if m.props[2] == "LimbNode") if objs is not None else 0
    stats = (f"{name}{note} — {len(verts)} 頂点 / {len(faces)} 面 / {tris} 三角形 / "
             + (f"ボーン {bones} / " if bones else "") +
             f"身長 {max(ys) - min(ys):.2f} m")
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    tpl = open(os.path.join(here, "viewer_template.html"), encoding="utf-8").read()
    data = json.dumps({"v": verts, "f": faces, "m": ["body"] * len(faces),
                       "c": {"body": [205, 180, 160]}}, separators=(",", ":"))
    with open(os.path.join(outdir, name + "_viewer.html"), "w", encoding="utf-8") as f:
        f.write(tpl.replace("__MESH__", data).replace("__STATS__", stats))

    try:
        from PIL import Image, ImageDraw
        W = 2048
        im = Image.new("RGB", (W, W), "white"); d = ImageDraw.Draw(im)
        for fu in fuv:
            if fu:
                d.polygon([(uv[2 * j] * W, (1 - uv[2 * j + 1]) * W) for j in fu],
                          fill=(232, 232, 232), outline=(110, 110, 110))
        im.save(os.path.join(outdir, name + "_uv.png"))
    except ImportError:
        pass
    print(stats)


def convert(src, outdir):
    name = os.path.splitext(os.path.basename(src))[0]
    write_outputs(read_mesh(src), outdir, name)


if __name__ == "__main__":
    convert(sys.argv[1], sys.argv[2])
