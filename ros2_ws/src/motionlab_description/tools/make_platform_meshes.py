#!/usr/bin/env python3
"""STEP of the Stewart platforms EM8000 and EM1500 -> STL in the frame of their URDF link.

Source: Motion_Lab_Control/04_Modelling/MotionLab_Sim/CAD_EM8000, CAD_EM1500 (the same files as the Simscape plant).
All CAD frames: z up, x forward (= surge of the platform), origin in the centre.

EM8000 (GENERIC-02-17-0000-ADM-0000-MotionBaseClean.stp is in the retracted position):
  em8000_base.stl   lower joints and foot plates, frame of the CAD assembly (floor of the model, lower joint plane z = 0.25 m)
  em8000_deck.stl   upper joints, wedges and dummy-load triangle in the deck frame of the plant: 40 mm below the upper
                    joint plane (the triangle sits directly in the deck frame, Parameters.m; the upper parts are moved
                    down from the retracted position by the height of their joint plane)
EM1500:
  em1500_base.stl     1400_Derived Baseframe, CAD frame
  em1500_platform.stl 1100_Derived Platfrom, CAD frame (in the neutral pose z0 = 1.777 m above the base frame, Parameters.m)

The cylinders (actuators) are missing: their pose depends on the platform pose (inverse kinematics),
which robot_state_publisher cannot compute.

Needs: trimesh, cascadio (OpenCASCADE tessellation).
    python make_platform_meshes.py <MotionLab_Sim> ../meshes
"""
import os
import sys

import numpy as np
import trimesh

DECK_BELOW_UPPER_JOINTS = 0.040
TOL_LINEAR, TOL_ANGULAR = 1.0, 0.5     # tessellation of OpenCASCADE [CAD unit mm, rad]: 1 mm deviation, no decimation needed


def parts(path):
    """(assembly path, mesh in the assembly frame [m]) for every solid of a STEP file."""
    scene = trimesh.load(path, tol_linear=TOL_LINEAR, tol_angular=TOL_ANGULAR)
    if isinstance(scene, trimesh.Trimesh):
        return [("", scene)]
    g = scene.graph
    parent = {e[1]: e[0] for e in g.to_edgelist()}
    out = []
    for node in g.nodes_geometry:
        chain = [node]
        while chain[-1] in parent:
            chain.append(parent[chain[-1]])
        transform, geometry = g[node]
        mesh = scene.geometry[geometry].copy()
        mesh.apply_transform(transform)
        out.append((" / ".join(reversed(chain)), mesh))
    return out


def save(meshes, path):
    m = trimesh.util.concatenate(meshes)
    m.export(path)
    print(f"{os.path.basename(path)}: {len(m.faces)} triangles, z {m.bounds[0][2]:.3f} .. {m.bounds[1][2]:.3f} m")


def main(sim, out):
    os.makedirs(out, exist_ok=True)
    c8, c15 = os.path.join(sim, "CAD_EM8000"), os.path.join(sim, "CAD_EM1500")

    base = parts(os.path.join(c8, "GENERIC-02-17-0000-ADM-0000-MotionBaseClean.stp"))
    lower = [m for n, m in base if "Lower Joints Assy" in n]
    upper = [m for n, m in base if "Upper Joints Assy" in n or "Platform_Weges" in n]
    housings = [m for n, m in base if "Upper Joints Assy" in n and "CARDANHUIS" in n]
    z_joint = float(np.mean([(m.bounds[0][2] + m.bounds[1][2]) / 2 for m in housings]))
    z_deck = z_joint - DECK_BELOW_UPPER_JOINTS
    print(f"EM8000: upper joint plane in the CAD (retracted) z = {z_joint:.4f} m, deck z = {z_deck:.4f} m "
          f"({len(housings)} joint housings)")
    for m in upper:
        m.apply_translation([0, 0, -z_deck])
    triangle = [m for _, m in parts(os.path.join(c8, "EMotion-8000 - Dummyload triangle_Default_sldprt.STEP"))]
    save(lower, os.path.join(out, "em8000_base.stl"))
    save(upper + triangle, os.path.join(out, "em8000_deck.stl"))

    save([m for _, m in parts(os.path.join(c15, "1400_Derived Baseframe_crdincl.stp_Default_sldprt.STEP"))],
         os.path.join(out, "em1500_base.stl"))
    save([m for _, m in parts(os.path.join(c15, "1100_Derived Platfrom_crdincl.stp_Default_sldprt.STEP"))],
         os.path.join(out, "em1500_platform.stl"))


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
