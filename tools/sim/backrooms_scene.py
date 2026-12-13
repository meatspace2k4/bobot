"""The backrooms (Sketchfab_2022_04_30_13_07_42.blend) as the sim's world, for beni_sim.use_scene (--scene).

backrooms/ holds the blend file's meshes, one OBJ per object and material in the file's own world coordinates
(metres; moved down so the carpet's top is the floor, z 0), its textures as the blend shows them (emission x strength
through the blend's view transform), and scene.json: each piece's material, and the wall meshes' separate pieces
(solids) as vertex lists. The bench floor plane stays as the ground the robot stands on, not drawn; the bench's blocks
are taken out. The walls the robot meets are the wall meshes themselves, a mesh per piece."""
import json
import math
import random
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent / "backrooms"
# where the robot is set down: x -30 ft, y -3.2755 ft in the blend file's (imperial) units
START = (-30 * 0.3048, -3.2755 * 0.3048)
# the colour of the room's light: the blend's Ceiling Lights emission colour (1, 0.833, 0.259 linear), sRGB-encoded.
# Not scene.json's "Ceiling Lights" rgba: that is the panels as the blend shows them at strength 22, near white.
LIGHT = "1.0 0.9225 0.5459 1"
# how bright the cutout's own colours are shown under that light: its picture and what is on its front, which face
# the room, and its plastic back, edges and stand, which stand in its own shadow
SHADE, SHADE_BACK = 0.6, 0.42
BACK = {"plastic"}
DIM = 0.02           # see baked()


def baked(rgba):
    """Material attributes that show a colour (or the texture under it) as it is, whatever lights the viewer has.
    The rooms' textures already hold the rooms' light and shadow (baked in the blend). The renderer adds its own
    lights' share to a material's emission: with the viewer's headlight (viewer_ui.dress_scene: ambient .35, diffuse
    .45) every wall showed up to 1.8 times its baked brightness and the baked shadows washed out. The renderer's
    emission is rgba x emission and its lights' share is rgba x light, so the colour is given DIM times too dark and
    the emission 1 / DIM: the emission is the colour, and the lights add at most DIM x 0.8 of it."""
    r, g, b, a = rgba
    return dict(rgba=f"{r * DIM:.5f} {g * DIM:.5f} {b * DIM:.5f} {a}", emission=f"{1 / DIM:g}")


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
            attr.update(baked(mat.get("rgba", (1, 1, 1, 1))))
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
    cutout(wb, asset, s["solids"])
    return ET.tostring(root, encoding="unicode")


# The caveman cutout (backrooms/cutout/, from caveman_cutout_brmovie.glb: metres, standing on z 0, its picture facing
# -y): a standing board 0.67 m wide and 1.88 m tall with its stand behind it.
CUTOUT = HERE / "cutout"
CLEAR = 0.6          # m of free floor around the cutout's spot (its own reach from its origin is 0.45 m)
WAY = 0.3            # m from the walls a way through the rooms must keep, to count as one the robot can take
AWAY = 1.5           # m from the robot's start, at least
CORNER = 0.5         # m: walls this little further off than the nearest one make a corner with it
CELL = 0.1          # m, the grid the floor is searched on
SPOT = None          # (x, y, yaw) of this launch: chosen once, the first time the scene is built


def hull(p):
    """Convex hull of 2D points, counter-clockwise (monotone chain)."""
    p = sorted(set(map(tuple, p)))
    def half(q):
        h = []
        for a in q:
            while len(h) > 1 and (h[-1][0] - h[-2][0]) * (a[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (a[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(a)
        return h[:-1]
    return np.array(half(p) + half(p[::-1]))


def spots(solids, start=START):
    """The places on the floor the cutout can stand: (x, y) on a CELL grid, each CLEAR of every wall, at least AWAY
    from where the robot starts, and in the part of the rooms the robot can get to from its start."""
    polys = [hull(np.array(s["vertex"]).reshape(-1, 3)[:, :2]) for s in solids]
    lo, hi = np.min([p.min(0) for p in polys], 0), np.max([p.max(0) for p in polys], 0)
    xs, ys = np.arange(lo[0], hi[0], CELL), np.arange(lo[1], hi[1], CELL)
    g = np.stack(np.meshgrid(xs, ys, indexing="ij"), -1)
    dist = np.full(g.shape[:2], np.inf)          # to the nearest wall's footprint (under-read near a corner: safe)
    for p in polys:
        e = np.roll(p, -1, 0) - p
        out = np.stack([e[:, 1], -e[:, 0]], 1) / np.linalg.norm(e, axis=1)[:, None]
        dist = np.minimum(dist, ((g[:, :, None, :] - p) * out).sum(-1).max(-1))
    i0 = (int(round((start[0] - lo[0]) / CELL)), int(round((start[1] - lo[1]) / CELL)))
    seen, todo = np.zeros(dist.shape, bool), [i0]
    seen[i0] = True
    while todo:
        i, k = todo.pop()
        for a, b in ((i + 1, k), (i - 1, k), (i, k + 1), (i, k - 1)):
            if 0 <= a < len(xs) and 0 <= b < len(ys) and not seen[a, b] and dist[a, b] >= WAY:
                seen[a, b] = True
                todo.append((a, b))
    ok = seen & (dist >= CLEAR) & (np.hypot(g[..., 0] - start[0], g[..., 1] - start[1]) >= AWAY)
    return g[ok]


def facing(solids, x, y):
    """The turn (rad about z) that faces the cutout's picture away from the wall nearest to (x, y); with more walls
    about as near (within CORNER of the nearest: a corner), away from them together, each counting by its nearness."""
    p, away = np.array([x, y], float), []
    for s in solids:
        poly = hull(np.array(s["vertex"]).reshape(-1, 3)[:, :2])
        a, b = poly, np.roll(poly, -1, 0)
        t = np.clip(((p - a) * (b - a)).sum(1) / ((b - a) ** 2).sum(1), 0, 1)
        v = p - (a + t[:, None] * (b - a))                   # from the nearest point of each edge to the spot
        away.append(v[np.argmin(np.linalg.norm(v, axis=1))])
    d = np.linalg.norm(away, axis=1)
    f = sum(v / n ** 2 for v, n in zip(away, d) if n <= d.min() + CORNER)
    nearest = away[int(np.argmin(d))]
    if np.dot(f, nearest) <= 1e-9:                           # walls on opposite sides cancel (the middle of a
        f = nearest                                          # corridor): away from the nearest one alone
    return math.atan2(f[0], -f[1])                           # the picture faces the body's -y


def cutout(wb, asset, solids):
    """The cutout, set down at a spot chosen at random for this launch, its picture facing into the room."""
    global SPOT
    if SPOT is None:
        x, y = map(float, random.choice(spots(solids)))
        SPOT = (x, y, facing(solids, x, y))
        print(f"cutout: at x {SPOT[0]:.2f}, y {SPOT[1]:.2f} m, turned {math.degrees(SPOT[2]):.0f} deg", flush=True)
    c = json.loads((CUTOUT / "cutout.json").read_text())
    for name, mat in c["materials"].items():
        # lit as the rooms are: their textures are baked under the ceiling lights and shown by emission alone, so
        # the cutout is shown the same way, in the colour of that light, its back in shadow
        r, g, b, a = mat.get("rgba", (1, 1, 1, 1))
        lr, lg, lb, _ = map(float, LIGHT.split())
        k = SHADE_BACK if name in BACK else SHADE
        attr = dict(name="co_" + name, specular="0", shininess="0", **baked((r * lr * k, g * lg * k, b * lb * k, a)))
        if "texture" in mat:
            ET.SubElement(asset, "texture", name="co_tex_" + name, type="2d", file=str(CUTOUT / mat["texture"]))
            attr["texture"] = "co_tex_" + name
        ET.SubElement(asset, "material", **attr)
    body = ET.SubElement(wb, "body", name="cutout", pos=f"{SPOT[0]:.4f} {SPOT[1]:.4f} 0",
                         quat=f"{math.cos(SPOT[2] / 2):.6f} 0 0 {math.sin(SPOT[2] / 2):.6f}")
    for i, p in enumerate(c["pieces"]):
        for k, stem in enumerate((Path(p["mesh"]).stem, Path(p["mesh"]).stem + "__back")):    # drawn from both sides
            ET.SubElement(asset, "mesh", name=f"co_mesh{i}_{k}", file=str(CUTOUT / (stem + ".obj")), inertia="shell")
            ET.SubElement(body, "geom", name="co_" + stem, type="mesh", mesh=f"co_mesh{i}_{k}",
                          material="co_" + p["material"], contype="0", conaffinity="0", group="0")
    # what the robot meets: the board and its stand, each by its convex hull; it stands where it is put
    for i, solid in enumerate(c["solids"]):
        ET.SubElement(asset, "mesh", name=f"co_solid{i}", vertex=" ".join(map(str, solid["vertex"])))
        ET.SubElement(body, "geom", name=f"co_wall{i}", type="mesh", mesh=f"co_solid{i}", group="3")
