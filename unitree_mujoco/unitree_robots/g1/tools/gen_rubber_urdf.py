#!/usr/bin/env python3
"""URDF der Rubber-Hand (Unitree-Standardhand) fuer IK, Armplaner, Kollisions-Gate,
Schwerkraft-Feedforward und RViz: g1pilot/description_files/urdf/g1_29dof_rubber.urdf.

Warum ein eigenes URDF (2026-12-03): Rubber lief bisher mit dem Inspire-URDF
(gleicher TCP). Am echten Roboter stimmen damit aber Kollisionsmodell und Masse
nicht (Inspire 0,88 kg je Hand, Rubber 0,17 kg) -> der Schwerkraft-Ausgleich
drueckt die Arme hoch. Sim und real nutzen jetzt dasselbe Rubber-URDF.

Quelle ist das MuJoCo-Modell g1_29dof.xml (dort sitzt die Rubber-Hand als Mesh
am *_wrist_yaw_link, pos 0.0415 +-0.003 0; ihre Masse steckt in der Gesamtmasse
des wrist_yaw-Bodys). Basis-URDF ist das Inspire-URDF ohne Inspire-Baum, wie bei
den eigenen Profilen (gen_hand_profile.py). TCP bleibt wie bisher
(0.0915, +-0.003, 0) im wrist_yaw_link.

  python3 gen_rubber_urdf.py           erzeugen (braucht trimesh + vhacdx)
  python3 gen_rubber_urdf.py --check   nur pruefen, ob aktuell (Exit 0/1)

Alles Erzeugte wird committet; zur Laufzeit braucht niemand trimesh.
"""
import argparse
import hashlib
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import gen_hand_profile as gen

NAME = "rubber"
OUT_URDF = gen.URDF_DIR / "g1_29dof_rubber.urdf"
HULL_DIR = gen.G1_DIR / "generated_rubber"          # Zerlegung (committet, Cache)
MESH = gen.G1_DIR / "meshes" / "{side}_rubber_hand.STL"
POS_Y = {"left": 0.003, "right": -0.003}             # wie g1_29dof.xml
TCP = {"left": (0.0915, 0.003, 0.0), "right": (0.0915, -0.003, 0.0)}
MAX_HULLS = 8
COLOR = (0.7, 0.7, 0.7, 1.0)
GEN_VERSION = "1"


def _mjcf_wrist_yaw(side):
    """(Masse, COM) des *_wrist_yaw_link-Bodys im MuJoCo-Rubber-Modell
    (= Handgelenk-Glied + Rubber-Hand)."""
    root = ET.parse(gen.BASE_MJCF).getroot()
    body = next(b for b in root.iter("body") if b.get("name") == f"{side}_wrist_yaw_link")
    ine = body.find("inertial")
    return float(ine.get("mass")), [float(x) for x in ine.get("pos").split()]


def _urdf_wrist_yaw(side):
    """(Masse, COM) des nackten *_wrist_yaw_link im Basis-URDF."""
    root = ET.parse(gen.BASE_URDF).getroot()
    link = next(l for l in root.findall("link") if l.get("name") == f"{side}_wrist_yaw_link")
    ine = link.find("inertial")
    return (float(ine.find("mass").get("value")),
            [float(x) for x in ine.find("origin").get("xyz").split()])


def hand_mass_com(side):
    """Masse und Schwerpunkt NUR der Rubber-Hand (im wrist_yaw_link-Frame), aus
    Gesamt-Body (MJCF) minus nacktem Glied (URDF)."""
    m_tot, c_tot = _mjcf_wrist_yaw(side)
    m_w, c_w = _urdf_wrist_yaw(side)
    m_h = m_tot - m_w
    if m_h <= 0:
        raise ValueError(f"{side}: Rubber-Masse <= 0 ({m_tot} - {m_w})")
    c_h = [(m_tot * a - m_w * b) / m_h for a, b in zip(c_tot, c_w)]
    return m_h, c_h


def digest():
    h = hashlib.sha1(GEN_VERSION.encode())
    for p in (Path(__file__), gen.BASE_MJCF, gen.BASE_URDF,
              *(Path(str(MESH).format(side=s)) for s in gen.SIDES)):
        h.update(p.read_bytes())
    return h.hexdigest()[:16]


def _mesh_files(side, n_col):
    return ([gen.URDF_MESH_DIR / f"hand_{NAME}_{side}_visual.STL"]
            + [gen.URDF_MESH_DIR / f"hand_{NAME}_{side}_col_{i:02d}.STL" for i in range(n_col)])


def check() -> bool:
    info_f = HULL_DIR / "info.json"
    if not (OUT_URDF.is_file() and info_f.is_file()):
        return False
    try:
        info = json.loads(info_f.read_text())
    except Exception:
        return False
    if info.get("digest") != digest():
        return False
    return all(f.is_file() for s in gen.SIDES
               for f in _mesh_files(s, info["sides"][s]["n_collision_hulls"]))


def build(verbose=True):
    import trimesh
    np = gen._np()
    HULL_DIR.mkdir(exist_ok=True)
    for f in gen.URDF_MESH_DIR.glob(f"hand_{NAME}_*.STL"):
        f.unlink()
    info = {"profile": NAME, "digest": digest(), "sides": {}}
    side_data = {}
    for side in gen.SIDES:
        mesh_f = Path(str(MESH).format(side=side))
        A = np.eye(3)
        b = np.array([gen.FLANGE_X, POS_Y[side], 0.0])
        src = trimesh.load(str(mesh_f), force="mesh")
        hulls = gen.decompose({"mesh": mesh_f, "max_hulls": MAX_HULLS}, HULL_DIR / side)
        vis = gen.transform_mesh(src, A, b)
        cols = [gen.transform_mesh(h, A, b) for h in hulls]
        vis.export(str(gen.URDF_MESH_DIR / f"hand_{NAME}_{side}_visual.STL"))
        for i, c in enumerate(cols):
            c.export(str(gen.URDF_MESH_DIR / f"hand_{NAME}_{side}_col_{i:02d}.STL"))
        mass, com = hand_mass_com(side)
        _, I = gen._inertia(vis, mass)          # Form-Traegheit um den Mesh-Schwerpunkt
        side_data[side] = {"n_col": len(cols), "mass": mass, "com": com, "I": I}
        lo, hi = vis.bounds
        info["sides"][side] = {
            "mass_kg": round(mass, 5),
            "com_wrist_m": [round(float(x), 5) for x in com],
            "tcp_wrist_m": list(TCP[side]),
            "bounds_wrist_m": [[round(float(x), 4) for x in lo], [round(float(x), 4) for x in hi]],
            "n_collision_hulls": len(cols),
        }
    write_urdf(side_data)
    (HULL_DIR / "info.json").write_text(json.dumps(info, indent=2) + "\n")
    if verbose:
        for side in gen.SIDES:
            s = info["sides"][side]
            print(f"  {side:5s}: {s['mass_kg']} kg, {s['n_collision_hulls']} Kollisions-Teile, "
                  f"Spitze bis x={s['bounds_wrist_m'][1][0]:.3f} m")
        print(f"OK: {OUT_URDF.relative_to(gen.REPO)}")
    return info


def write_urdf(side_data):
    t = ET.parse(gen.BASE_URDF)
    root = t.getroot()
    root.set("name", "g1_29dof_rubber")
    joints = root.findall("joint")
    links = {l.get("name"): l for l in root.findall("link")}
    children = {}
    for j in joints:
        children.setdefault(j.find("parent").get("link"), []).append(j)
    for side in gen.SIDES:
        base_j = next(j for j in joints if j.get("name") == f"{side}_base_joint")
        stack = [base_j]
        while stack:
            j = stack.pop()
            child = j.find("child").get("link")
            stack.extend(children.get(child, []))
            root.remove(j)
            if child in links:
                root.remove(links.pop(child))
        sd = side_data[side]
        I = sd["I"]
        link = ET.SubElement(root, "link", {"name": f"{side}_hand_tool_link"})
        ine = ET.SubElement(link, "inertial")
        ET.SubElement(ine, "origin", {"xyz": gen._fmt(*sd["com"]), "rpy": "0 0 0"})
        ET.SubElement(ine, "mass", {"value": f"{sd['mass']:.6g}"})
        ET.SubElement(ine, "inertia", {"ixx": f"{I[0, 0]:.7g}", "iyy": f"{I[1, 1]:.7g}",
                                       "izz": f"{I[2, 2]:.7g}", "ixy": f"{I[0, 1]:.7g}",
                                       "ixz": f"{I[0, 2]:.7g}", "iyz": f"{I[1, 2]:.7g}"})
        vis = ET.SubElement(link, "visual")
        ET.SubElement(vis, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        geo = ET.SubElement(vis, "geometry")
        ET.SubElement(geo, "mesh", {
            "filename": f"package://g1pilot/description_files/meshes/hand_{NAME}_{side}_visual.STL"})
        mat = ET.SubElement(vis, "material", {"name": f"hand_{NAME}"})
        ET.SubElement(mat, "color", {"rgba": gen._fmt(*COLOR)})
        for i in range(sd["n_col"]):
            col = ET.SubElement(link, "collision")
            ET.SubElement(col, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
            geo = ET.SubElement(col, "geometry")
            ET.SubElement(geo, "mesh", {
                "filename": f"package://g1pilot/description_files/meshes/hand_{NAME}_{side}_col_{i:02d}.STL"})
        j = ET.SubElement(root, "joint", {"name": f"{side}_hand_tool_joint", "type": "fixed"})
        ET.SubElement(j, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        ET.SubElement(j, "parent", {"link": f"{side}_wrist_yaw_link"})
        ET.SubElement(j, "child", {"link": f"{side}_hand_tool_link"})
        tj = next(j for j in root.findall("joint")
                  if j.get("name") == f"{side}_hand_point_contact_fix_joint")
        tj.find("origin").set("xyz", gen._fmt(*TCP[side]))
        tj.find("origin").set("rpy", "0 0 0")
    ET.indent(t, space="  ")
    header = ("<?xml version=\"1.0\"?>\n<!-- ERZEUGT von unitree_mujoco/unitree_robots/g1/tools/"
              "gen_rubber_urdf.py (Rubber-Hand aus g1_29dof.xml, Basis: "
              "g1_29dof_inspire_ftp.urdf ohne Inspire-Haende). Nicht von Hand aendern. -->\n")
    OUT_URDF.write_text(header + ET.tostring(root, encoding="unicode") + "\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description="Rubber-Hand-URDF erzeugen")
    ap.add_argument("--check", action="store_true", help="nur pruefen, ob aktuell (Exit 0/1)")
    a = ap.parse_args(argv)
    if a.check:
        ok = check()
        print("aktuell" if ok else "veraltet")
        return 0 if ok else 1
    gen._reexec_in_editor_venv()
    try:
        build()
    except ImportError as e:
        print(f"FEHLER: {e}. Bitte einmal unitree_mujoco/scene_editor/setup.sh ausfuehren "
              "(installiert trimesh + vhacdx).", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
