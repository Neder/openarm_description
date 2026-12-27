#!/usr/bin/env python3
# Copyright 2026 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Build meshes/visual/desk_base_link.dae from the station's dimensions.

The frame, desk and profiles are boxes in the base_link frame (desk top plane,
rear face of the portal frame, +x toward the desk). The lifter guide is the
Cell's, stretched from its 600 mm length to 680 mm for the 380 mm stroke:

    source: https://github.com/enactic/openarm_mujoco
    commit: e7deadec (v2/assets/visual/cell/cell_guide.obj, Apache-2.0)

Run from the repository root with the path to that file:

    python3 assets/body/desk/scripts/build_base_link_mesh.py \
        ../openarm_mujoco/v2/assets/visual/cell/cell_guide.obj
"""

import argparse
import math
from pathlib import Path

OUTPUT = Path(__file__).resolve().parents[1]/'meshes/visual/desk_base_link.dae'

# name: (diffuse RGB, specular, shininess)
MATERIALS = {
    'frame': ((0.36, 0.36, 0.33), 0.1675, 22.4),
    'profile': ((0.151704, 0.151704, 0.171844), 0.1675, 22.4),
    'desk_top': ((0.9, 0.89, 0.84), 0.05, 10.0),
    'desk_panel': ((0.8, 0.79, 0.74), 0.05, 10.0),
}

# material, center, size (m)
BOXES = [
    ('desk_top', (0.46, 0, -0.0125), (0.8, 1.4, 0.025)),
    ('desk_panel', (0.46, 0.6875, -0.365), (0.76, 0.025, 0.68)),
    ('desk_panel', (0.46, -0.6875, -0.365), (0.76, 0.025, 0.68)),
    ('desk_panel', (0.14, 0, -0.335), (0.018, 1.35, 0.5)),
    ('profile', (0.14, 0, 0.01), (0.16, 1.4, 0.02)),
    ('frame', (0.03, 0.73, 0.385), (0.06, 0.06, 2.06)),
    ('frame', (0.03, -0.73, 0.385), (0.06, 0.06, 2.06)),
    ('frame', (0.03, 0, 0.385), (0.06, 0.06, 1.94)),
    ('frame', (0.03, 0, 1.385), (0.06, 1.4, 0.06)),
    ('frame', (0.03, 0, -0.04), (0.06, 1.4, 0.06)),
    ('frame', (0.03, 0, -0.615), (0.06, 1.4, 0.06)),
]

# Foot bases: center of the bottom face, radius, height (m)
FEET = [((0.03, y, -0.72), 0.02, 0.075) for y in (0.73, 0.0, -0.73)]

GUIDE_SCALE_Z = 680 / 600
# Keeps the stretched guide's lowest point where the Cell has it (0.215 m),
# then raises the stack by the 20 mm profiles on the desk.
GUIDE_OFFSET_Z = 0.215 * (1 - GUIDE_SCALE_Z) + 0.02


def box(center, size):
    """Return flat-shaded triangles as (normal, three vertices)."""
    half = [s / 2 for s in size]
    triangles = []
    for axis in range(3):
        u, v = (axis + 1) % 3, (axis + 2) % 3
        for sign in (1, -1):
            normal = [0.0, 0.0, 0.0]
            normal[axis] = float(sign)
            corners = []
            for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                point = list(center)
                point[axis] += sign * half[axis]
                point[u] += su * half[u]
                point[v] += sv * half[v]
                corners.append(tuple(point))
            if sign < 0:
                corners.reverse()
            triangles.append((tuple(normal), (corners[0], corners[1], corners[2])))
            triangles.append((tuple(normal), (corners[0], corners[2], corners[3])))
    return triangles


def cylinder(bottom, radius, height, segments=24):
    x, y, z = bottom
    top = z + height
    ring = [(x + radius * math.cos(2 * math.pi * i / segments),
             y + radius * math.sin(2 * math.pi * i / segments))
            for i in range(segments)]
    triangles = []
    for i in range(segments):
        (ax, ay), (bx, by) = ring[i], ring[(i + 1) % segments]
        mid = 2 * math.pi * (i + 0.5) / segments
        normal = (math.cos(mid), math.sin(mid), 0.0)
        triangles.append((normal, ((ax, ay, z), (bx, by, z), (bx, by, top))))
        triangles.append((normal, ((ax, ay, z), (bx, by, top), (ax, ay, top))))
        triangles.append(((0.0, 0.0, 1.0), ((x, y, top), (ax, ay, top), (bx, by, top))))
        triangles.append(((0.0, 0.0, -1.0), ((x, y, z), (bx, by, z), (ax, ay, z))))
    return triangles


def guide(path):
    """Read the Cell guide OBJ, keeping its authored normals."""
    vertices, normals, triangles = [], [], []
    for line in Path(path).read_text().splitlines():
        fields = line.split()
        if not fields:
            continue
        if fields[0] == 'v':
            x, y, z = map(float, fields[1:4])
            vertices.append((x, y, z * GUIDE_SCALE_Z + GUIDE_OFFSET_Z))
        elif fields[0] == 'vn':
            x, y, z = map(float, fields[1:4])
            z /= GUIDE_SCALE_Z
            length = math.sqrt(x * x + y * y + z * z) or 1.0
            normals.append((x / length, y / length, z / length))
        elif fields[0] == 'f':
            corners = [(int(f.split('/')[0]) - 1, int(f.split('/')[2]) - 1)
                       for f in fields[1:]]
            for i in range(1, len(corners) - 1):
                triangles.append([corners[0], corners[i], corners[i + 1]])
    return [(tuple(normals[n] for _, n in t), tuple(vertices[v] for v, _ in t))
            for t in triangles]


def geometry(name, triangles):
    positions, normals, indices = [], [], []
    for normal, corners in triangles:
        per_corner = normal if isinstance(normal[0], tuple) else (normal,) * 3
        for point, n in zip(corners, per_corner):
            indices.append(len(positions))
            positions.append(point)
            normals.append(n)

    def source(kind, values):
        flat = ' '.join(f'{c:.6g}' for value in values for c in value)
        return (f'<source id="{name}_{kind}"><float_array id="{name}_{kind}_array" '
                f'count="{len(values) * 3}">{flat}</float_array><technique_common>'
                f'<accessor source="#{name}_{kind}_array" count="{len(values)}" stride="3">'
                '<param name="X" type="float"/><param name="Y" type="float"/>'
                '<param name="Z" type="float"/></accessor></technique_common></source>')

    faces = ' '.join(f'{i} {i}' for i in indices)
    return (f'<geometry id="{name}_geometry" name="{name}"><mesh>'
            f'{source("positions", positions)}{source("normals", normals)}'
            f'<vertices id="{name}_vertices"><input semantic="POSITION" '
            f'source="#{name}_positions"/></vertices>'
            f'<triangles count="{len(indices) // 3}" material="{name}_material">'
            f'<input semantic="VERTEX" source="#{name}_vertices" offset="0"/>'
            f'<input semantic="NORMAL" source="#{name}_normals" offset="1"/>'
            f'<p>{faces}</p></triangles></mesh></geometry>')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('guide_obj', help='openarm_mujoco v2/assets/visual/cell/cell_guide.obj')
    args = parser.parse_args()

    parts = {name: [] for name in MATERIALS}
    for material, center, size in BOXES:
        parts[material] += box(center, size)
    for bottom, radius, height in FEET:
        parts['profile'] += cylinder(bottom, radius, height)
    parts['profile'] += guide(args.guide_obj)

    effects = materials = geometries = nodes = ''
    for name, ((r, g, b), specular, shininess) in MATERIALS.items():
        color = f'{r} {g} {b} 1'
        effects += (f'<effect id="{name}_effect"><profile_COMMON><technique sid="common">'
                    f'<phong><ambient><color>{color}</color></ambient>'
                    f'<diffuse><color>{color}</color></diffuse>'
                    f'<specular><color>{specular} {specular} {specular} 1</color></specular>'
                    f'<shininess><float>{shininess}</float></shininess></phong>'
                    '</technique></profile_COMMON></effect>')
        materials += (f'<material id="{name}_material" name="{name}">'
                      f'<instance_effect url="#{name}_effect"/></material>')
        geometries += geometry(name, parts[name])
        nodes += (f'<node id="{name}" name="{name}"><instance_geometry '
                  f'url="#{name}_geometry"><bind_material><technique_common>'
                  f'<instance_material symbol="{name}_material" '
                  f'target="#{name}_material"/></technique_common></bind_material>'
                  '</instance_geometry></node>')

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(
        '<?xml version="1.0" encoding="utf-8"?>\n'
        '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">\n'
        '<asset><up_axis>Z_UP</up_axis><unit name="meter" meter="1"/></asset>\n'
        f'<library_effects>{effects}</library_effects>\n'
        f'<library_materials>{materials}</library_materials>\n'
        f'<library_geometries>{geometries}</library_geometries>\n'
        f'<library_visual_scenes><visual_scene id="scene">{nodes}</visual_scene>'
        '</library_visual_scenes>\n'
        '<scene><instance_visual_scene url="#scene"/></scene>\n</COLLADA>\n')
    print(f'wrote {OUTPUT}')


if __name__ == '__main__':
    main()
