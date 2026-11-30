#!/usr/bin/env python3
"""STEP assembly of the Comau SMART5 NJ 110-3.0 -> one STL per URDF link, in the frame of that link.

Source: CAD_Comau/SMART-5 NJ-110-3.0 (3D-STEP).STEP in Motion_Lab_Control/04_Modelling/MotionLab_Sim.
The assembly stands in the home position q = (0, 0, -90, 0, 0, 0) deg (upper arm vertical, forearm horizontal),
y up, reach -x. Robot base (URDF comau_base_link): z up, reach +x, origin at the bottom centre of the foot.
In the home position all link frames are parallel to the base, so a mesh is only moved by the origin of its link.

Needs gmsh, trimesh, numpy, fast-simplification:
    python make_meshes.py "<path>/SMART-5 NJ-110-3.0 (3D-STEP).STEP" ../meshes
"""
import os
import sys

import gmsh
import numpy as np
import trimesh

# origin of the links in the home position [m] in comau_base_link (same values as in the URDF)
A1, D1, A2, A3, D4, D6 = 0.350, 0.830, 1.160, 0.250, 1.492, 0.210
CRANK_END = (0.031, 0.802)                     # pivot crank/rod (x, z), from the assembly
ORIGIN = {
    "base_link": (0, 0, 0),
    "link1": (0, 0, 0),
    "link2": (A1, 0, D1),
    "crank": (A1, 0, D1),
    "rod": (CRANK_END[0], 0, CRANK_END[1]),
    "link3": (A1, 0, D1 + A2),
    "link4": (A1, 0, D1 + A2 + A3),
    "link5": (A1 + D4, 0, D1 + A2 + A3),
    "link6": (A1 + D4 + D6, 0, D1 + A2 + A3),
}
# part of the assembly (name, or name#instance) -> link
PARTS = {
    "p01": "base_link",
    "p02": "link1", "CR82350070#13": "link1", "CR82350070#15": "link1", "CR82350080": "link1",
    "p03": "link2",
    "p04": "crank",
    "p06": "rod",
    "p05": "link3", "CR82350050": "link3",
    "p07": "link4", "p08": "link4", "CR82350030": "link4",
    "p09": "link5",
    "p10": "link6",
}
TO_BASE = np.array([[-1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)
MAX_FACES = 30000


def main(step, out):
    os.makedirs(out, exist_ok=True)
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setString("Geometry.OCCTargetUnit", "M")
    gmsh.option.setNumber("Geometry.OCCImportLabels", 1)
    gmsh.model.occ.importShapes(step)
    gmsh.model.occ.synchronize()
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 12)
    gmsh.option.setNumber("Mesh.MeshSizeMax", 0.03)
    gmsh.option.setNumber("Mesh.MeshSizeMin", 0.002)
    gmsh.option.setNumber("Mesh.Binary", 1)
    per_link = {}
    for _, tag in gmsh.model.getEntities(3):
        name = gmsh.model.getEntityName(3, tag).split("/")[-1]
        name = name.replace("SMART-5 NJ-110-3.0_", "").replace("_SM", "")
        key = name if name in PARTS else f"{name}#{tag}"
        if key not in PARTS:
            continue                               # working area ("Operation Area")
        gmsh.model.mesh.clear()
        gmsh.model.removePhysicalGroups()
        gmsh.model.addPhysicalGroup(2, [s for _, s in gmsh.model.getBoundary([(3, tag)], oriented=False)], 1)
        gmsh.model.mesh.generate(2)
        tmp = os.path.join(out, "_tmp.stl")
        gmsh.write(tmp)
        m = trimesh.load(tmp, force="mesh")
        os.remove(tmp)
        m.apply_transform(TO_BASE)
        link = PARTS[key]
        m.apply_translation(-np.array(ORIGIN[link], float))
        per_link.setdefault(link, []).append(m)
    gmsh.finalize()
    for link, meshes in per_link.items():
        m = trimesh.util.concatenate(meshes)
        if len(m.faces) > MAX_FACES:
            m = m.simplify_quadric_decimation(face_count=MAX_FACES)
        m.export(os.path.join(out, f"comau_{link.removeprefix('comau_')}.stl"))
        print(f"{link}: {len(meshes)} parts, {len(m.faces)} triangles")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
