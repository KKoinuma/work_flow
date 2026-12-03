from dataclasses import dataclass, field


@dataclass
class PyMeshData:
    obj_name: str = ''
    mesh_name: str = ''
    vertices: list = field(default_factory=list)
    normals: list = field(default_factory=list)
    faces: list = field(default_factory=list)
    uv_layers: list = field(default_factory=list)
