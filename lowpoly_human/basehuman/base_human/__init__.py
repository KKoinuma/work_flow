import os
import sys
import importlib
import bpy
from bpy_extras.object_utils import AddObjectHelper
from . import py2mesh as p2m
from . import base_human_mesh_data as bhmd


bl_info = {
    "name": "Base Human",
    "author": "Yonaoshi",
    "version": (1, 0),
    "blender": (2, 80, 0),
    "location": "View3D > Add > Mesh > Base Human",
    "description": "Adds a Base Human Mesh Object",
    "warning": "",
    "doc_url": "",
    "category": "Add Mesh",
}


class BASEHUMAN_OT_AddBaseHuman(bpy.types.Operator, AddObjectHelper):
    """Construct a BaseHuman mesh."""
    bl_idname = "basehuman.addbasehuman"
    bl_label = "Add Base Human"
    bl_options = {'REGISTER', 'UNDO'}

    button_text = "Base Human"
    button_icon = "FILE_3D"

    def execute(self, context):
        importlib.reload(bhmd)
        p2m.main(context, bhmd.py_meshes, self)
        return {'FINISHED'}


def add_object_button(self, context):
    self.layout.operator(
        BASEHUMAN_OT_AddBaseHuman.bl_idname,
        text=BASEHUMAN_OT_AddBaseHuman.button_text,
        icon=BASEHUMAN_OT_AddBaseHuman.button_icon)


# This allows you to right click on a button and link to documentation
def add_object_manual_map():
    url_manual_prefix = "https://docs.blender.org/manual/en/latest/"
    url_manual_mapping = (
        ("bpy.ops.mesh.add_object", "scene_layout/object/types.html"),
    )
    return url_manual_prefix, url_manual_mapping


def register():
    bpy.utils.register_class(BASEHUMAN_OT_AddBaseHuman)
    bpy.utils.register_manual_map(add_object_manual_map)
    bpy.types.VIEW3D_MT_mesh_add.append(add_object_button)


def unregister():
    bpy.utils.unregister_class(BASEHUMAN_OT_AddBaseHuman)
    bpy.utils.unregister_manual_map(add_object_manual_map)
    bpy.types.VIEW3D_MT_mesh_add.remove(add_object_button)


if __name__ == "__main__":
    register()
