"""The backrooms (Sketchfab_2022_04_30_13_07_42.blend) as the sim's world, for beni_sim.use_scene (--scene).

backrooms/ holds the blend file's meshes, one OBJ per object and material in the file's own world coordinates
(metres; moved down so the carpet's top is the floor, z 0), its textures as the blend shows them (emission x strength
through the blend's view transform), and scene.json: each piece's material, and the wall meshes' separate pieces
(solids) as vertex lists. The bench floor plane stays as the ground the robot stands on, not drawn; the bench's blocks
are taken out. The walls the robot meets are the wall meshes themselves, a mesh per piece."""
import json
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent / "backrooms"
# where the robot is set down: x -30 ft, y -3.2755 ft in the blend file's (imperial) units
START = (-30 * 0.3048, -3.2755 * 0.3048)
# the colour of the room's light: the blend's Ceiling Lights emission colour (1, 0.833, 0.259 linear), sRGB-encoded.
# Not scene.json's "Ceiling Lights" rgba: that is the panels as the blend shows them at strength 22, near white.
LIGHT = "1.0 0.9225 0.5459 1"


def room(xml, plan=None, seated=False, clutter=False):
    root = ET.fromstring(xml)
    wb, asset = root.find("worldbody"), root.find("asset")
    for g in list(wb.findall("geom")):
        if g.get("name", "").startswith("block"):
            wb.remove(g)
    wb.find('geom[@name="floor"]').set("group", "3")
    # the viewer's camera starts at the model's centre before it follows the robot: the centre is where the robot
    # starts, or the view opens in the middle of the rooms and jumps to the robot
    stat = root.find("statistic") if root.find("statistic") is not None else ET.SubElement(root, "statistic")
    stat.set("center", f"{START[0]:.4f} {START[1]:.4f} 0.1")
    # the renderer's near plane is znear x the model's extent: 0.01 x these rooms' 44.65 m is 0.45 m from the camera,
    # and the view cuts through every wall and the floor the camera is near. znear for the furnished room's 0.137 m.
    stat.set("extent", "44.65")
    root.find("visual").find("map").set("znear", "0.00307")
    # The sun (viewer_ui.dress_scene: directional, from "2 1 5" along "-.3 -.2 -1") throws its shadow from where it
    # stands: what is behind that point casts none, and the ceiling over the rooms' +x +y corner is behind it, so
    # that corner of the floor lay in sunlight. The light itself is as it was (direction, colour, strength: a
    # directional light shines the same from anywhere); it stands 40 m further back along its own direction, so
    # the whole ceiling is in front of it.
    for light in wb.findall("light"):
        p, v = [float(x) for x in light.get("pos").split()], [float(x) for x in light.get("dir").split()]
        n = sum(x * x for x in v) ** .5
        light.set("pos", " ".join(f"{a - 40 * b / n:.3f}" for a, b in zip(p, v)))
    s = json.loads((HERE / "scene.json").read_text())
    for name, mat in s["materials"].items():
        attr = dict(name="br_" + name, specular="0", shininess="0")
        if "texture" in mat:
            tex = "br_tex_" + Path(mat["texture"]).stem
            if asset.find(f'texture[@name="{tex}"]') is None:
                ET.SubElement(asset, "texture", name=tex, type="2d", file=str(HERE / mat["texture"]))
            attr["texture"] = tex
        else:
            attr["rgba"] = " ".join(map(str, mat["rgba"]))
        if mat.get("emission"):
            attr["emission"] = str(mat["emission"])
        ET.SubElement(asset, "material", **attr)
    # the robot's shading: its material takes the colour of the room's light, the ceiling panels' (Ceiling Lights)
    asset.find('material[@name="mat_beni"]').set("rgba", LIGHT)
    for i, p in enumerate(s["pieces"]):
        ET.SubElement(asset, "mesh", name=f"br_mesh{i}", file=str(HERE / p["mesh"]), inertia="shell")
        ET.SubElement(wb, "geom", name=f"br_{Path(p['mesh']).stem}", type="mesh", mesh=f"br_mesh{i}",
                      material="br_" + p["material"], contype="0", conaffinity="0", group="0")
        # the same piece facing the other way: the renderer draws a face from its front only, and the blend shows
        # both sides (the ceiling and its lights from above, a wall from behind)
        back = Path(p["mesh"]).stem + "__back"
        ET.SubElement(asset, "mesh", name=f"br_back{i}", file=str(HERE / (back + ".obj")), inertia="shell")
        ET.SubElement(wb, "geom", name=f"br_{back}", type="mesh", mesh=f"br_back{i}",
                      material="br_" + p["material"], contype="0", conaffinity="0", group="0")
    # what the robot meets: the wall meshes themselves, one mesh per separate piece of them (a mesh collides by its
    # convex hull, and each piece's hull is the piece). Not drawn again: the pieces above are the picture.
    for i, solid in enumerate(s["solids"]):
        ET.SubElement(asset, "mesh", name=f"br_solid{i}", vertex=" ".join(map(str, solid["vertex"])))
        ET.SubElement(wb, "geom", name=f"br_wall{i}", type="mesh", mesh=f"br_solid{i}", group="3")
    return ET.tostring(root, encoding="unicode")
