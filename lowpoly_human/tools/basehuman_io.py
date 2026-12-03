"""Blender アドオン「Base Human」のメッシュデータ (base_human_mesh_data.py) を
実行せずに読み書きする (ast で数値だけを取り出す)。

座標: Blender と同じ Z 上向き・メートル。ビューア/OBJ 用には Y 上向きへ変換する。
"""
import ast
import json
import os


def load(path):
    tree = ast.parse(open(path, encoding="utf-8").read())
    meshes = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, "id", "") == "PyMeshData":
            kw = {k.arg: ast.literal_eval(k.value) for k in node.keywords}
            meshes.append(kw)
    return meshes


def save(path, meshes):
    """アドオンがそのまま読める形式で書き出す"""
    with open(path, "w", encoding="utf-8") as f:
        f.write("from .py_mesh_type import PyMeshData\n\npy_meshes = [\n")
        for m in meshes:
            f.write("    PyMeshData(obj_name=%r,\n" % m["obj_name"])
            f.write("               mesh_name=%r,\n" % m["mesh_name"])
            f.write("               vertices=[\n")
            for v in m["vertices"]:
                f.write("                   [%.6f, %.6f, %.6f],\n" % tuple(v))
            f.write("               ],\n               faces=[\n")
            for fc in m["faces"]:
                f.write("                   %s,\n" % json.dumps(fc))
            f.write("               ],\n               uv_layers=[\n")
            for name, uvs in m.get("uv_layers", []):
                f.write("                   (%r, [\n" % name)
                for u in uvs:
                    f.write("                       [%.6f, %.6f],\n" % tuple(u))
                f.write("                   ]),\n")
            f.write("               ],\n               ),\n")
        f.write("]\n")


def to_yup(v):
    """Blender (Z 上, 正面 -Y) → ビューア/OBJ (Y 上, 正面 +Z)"""
    return [v[0], v[2], -v[1]]


def from_yup(v):
    return [v[0], -v[2], v[1]]
