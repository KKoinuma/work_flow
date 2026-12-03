import bpy
from bpy_extras.object_utils import object_data_add


def main(context=None, py_meshes=None, operator=None):

    if py_meshes is None:
        py_meshes = []
    for py_mesh in py_meshes:
        mesh = bpy.data.meshes.new(name=py_mesh.mesh_name)
        mesh.from_pydata(vertices=py_mesh.vertices, edges=[], faces=py_mesh.faces)
        for uv_layer in py_mesh.uv_layers:
            uv_name = uv_layer[0]
            uv_coord = uv_layer[1]
            mesh.uv_layers.new(name=uv_name)
            for index, mesh_uv in enumerate(mesh.uv_layers[uv_name].data):
                mesh_uv.uv = uv_coord[index]
        object_data_add(context, mesh, operator=operator)


if __name__ == "__main__":
    pass
