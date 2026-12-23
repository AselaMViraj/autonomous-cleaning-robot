#!/usr/bin/env python3
"""Generates, from ONE layout description, everything the showcase needs:

  worlds/showcase_apartment.world   Gazebo (Ignition Fortress) world
  maps/showcase_apartment.pgm/.yaml occupancy map that matches the world exactly
  config/dirt_spots.yaml            positions of the dirt patches (for dirt_manager)

Because the map is rasterised from the same boxes as the world, AMCL localises
immediately (robot spawns at the map origin, facing +X) and no mapping run is needed.

Design rules for this robot (0.70 x 0.70 m footprint, 2D lidar at 0.20 m):
  * every piece of furniture is solid down to the floor and taller than 0.25 m,
    so the lidar sees it (no open tables the 1 m tall body could drive under)
  * openings between rooms are >= 1.6 m
  * walls are 1.0 m high ("dollhouse" view) so the Gazebo camera sees inside

Run:  python3 tools/gen_showcase_world.py
"""
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)

WALL_H, WALL_T = 1.0, 0.12
RES = 0.05
ORIGIN = (-4.6, -4.6)          # map lower-left corner (m)
SIZE = (11.2, 9.2)             # map width/height (m)
ROBOT_CLEAR = 0.50             # dirt only where the robot centre can get this close
N_DIRT = 26
SEED = 7

# ---------------------------------------------------------------- materials
C = {
    "wall": (0.93, 0.92, 0.89), "skirting": (0.55, 0.52, 0.48),
    "sofa": (0.32, 0.42, 0.52), "cushion": (0.85, 0.72, 0.45),
    "wood_dark": (0.36, 0.25, 0.17), "wood": (0.62, 0.46, 0.31),
    "white": (0.95, 0.95, 0.95), "steel": (0.72, 0.74, 0.76), "stone": (0.80, 0.79, 0.76),
    "plant": (0.22, 0.50, 0.26), "pot": (0.75, 0.48, 0.33), "rug": (0.70, 0.62, 0.55),
    "floor": (0.80, 0.68, 0.52), "dirt": (0.30, 0.22, 0.14), "book1": (0.65, 0.20, 0.18),
    "book2": (0.20, 0.35, 0.60),
}

# Solid obstacles: (name, cx, cy, sx, sy, sz, colour) - all axis aligned so the map is exact
WALLS = []


def wall(name, x0, y0, x1, y1):
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    sx = abs(x1 - x0) + WALL_T if y0 == y1 else WALL_T
    sy = abs(y1 - y0) + WALL_T if x0 == x1 else WALL_T
    WALLS.append((name, cx, cy, sx, sy, WALL_H, "wall"))


# outer shell  x -4..6, y -4..4
wall("wall_s", -4, -4, 6, -4)
wall("wall_n", -4, 4, 6, 4)
wall("wall_w", -4, -4, -4, 4)
wall("wall_e", 6, -4, 6, 4)
# partition between living room and kitchen, 1.8 m opening around y = 0
wall("part_a", 1.5, -4, 1.5, -0.9)
wall("part_b", 1.5, 0.9, 1.5, 4)

FURNITURE = [
    # living room
    ("sofa", -3.50, 0.40, 0.90, 2.20, 0.45, "sofa"),
    ("sofa_back", -3.87, 0.40, 0.16, 2.20, 0.85, "sofa"),
    ("tv_unit", -1.30, 3.72, 1.80, 0.45, 0.50, "wood_dark"),
    ("ottoman", -2.20, 0.40, 0.90, 0.60, 0.42, "cushion"),
    ("armchair", -3.25, -2.95, 0.85, 0.85, 0.45, "sofa"),
    ("armchair_back", -3.60, -2.95, 0.15, 0.85, 0.85, "sofa"),
    ("bookshelf", -0.80, -3.76, 1.20, 0.36, 1.80, "wood"),
    ("plant_living", 1.00, 3.45, 0.50, 0.50, 0.45, "pot"),
    # kitchen / dining
    ("counter", 3.60, 3.68, 3.20, 0.62, 0.92, "white"),
    ("fridge", 5.60, 3.62, 0.72, 0.72, 1.85, "steel"),
    ("island", 3.80, 1.20, 1.70, 0.90, 0.92, "stone"),
    ("sideboard", 5.74, -1.40, 0.48, 1.50, 0.80, "wood"),
    ("plant_kitchen", 5.55, -3.55, 0.50, 0.50, 0.45, "pot"),
    ("cabinet", 2.60, -3.74, 1.40, 0.40, 0.85, "white"),
]


# ---------------------------------------------------------------- SDF helpers
def mat(rgb, spec=0.15):
    r, g, b = rgb
    return (f"<material><ambient>{r*0.6:.3f} {g*0.6:.3f} {b*0.6:.3f} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
            f"<specular>{spec} {spec} {spec} 1</specular></material>")


def box_link(name, pos, size, rgb, collide=True, spec=0.15):
    x, y, z = pos
    sx, sy, sz = size
    col = f"<collision name='c'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>" if collide else ""
    return (f"<link name='{name}'><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>{col}"
            f"<visual name='v'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>{mat(rgb, spec)}</visual></link>")


def model(name, links, static=True):
    return f"<model name='{name}'><static>{'true' if static else 'false'}</static>{''.join(links)}</model>"


def solid(name, cx, cy, sx, sy, sz, colour):
    links = [box_link("body", (cx, cy, sz / 2), (sx, sy, sz), C[colour])]
    # decorative details (visual only) so the room reads as furniture, not boxes
    if name == "sofa":
        for k in (-0.55, 0.55):
            links.append(box_link(f"cushion{k}", (cx + 0.05, cy + k, sz + 0.06), (0.7, 1.0, 0.12), C["cushion"], False))
    if name == "bookshelf":
        for i, z in enumerate((0.45, 0.9, 1.35)):
            links.append(box_link(f"shelf{i}", (cx, cy + 0.19, z), (sx - 0.06, 0.02, 0.03), C["wood_dark"], False))
            links.append(box_link(f"books{i}", (cx - 0.25 + 0.2 * i, cy + 0.19, z + 0.14), (0.45, 0.02, 0.25),
                                  C["book1"] if i % 2 else C["book2"], False))
    if name.startswith("plant"):
        links.append(f"<link name='leaves'><pose>{cx} {cy} {sz + 0.35} 0 0 0</pose><visual name='v'><geometry>"
                     f"<sphere><radius>0.38</radius></sphere></geometry>{mat(C['plant'], 0.05)}</visual></link>")
    if name == "counter":
        links.append(box_link("worktop", (cx, cy, sz + 0.02), (sx + 0.04, sy + 0.04, 0.04), C["stone"], False, 0.4))
        links.append(box_link("sink", (cx + 0.6, cy, sz + 0.041), (0.6, 0.4, 0.005), C["steel"], False, 0.6))
    if name == "island":
        links.append(box_link("top", (cx, cy, sz + 0.02), (sx + 0.1, sy + 0.1, 0.04), C["wood_dark"], False))
    if name == "tv_unit":
        links.append(box_link("tv", (cx, cy + 0.05, sz + 0.40), (1.30, 0.05, 0.75), (0.05, 0.05, 0.06), False, 0.6))
    return model(name, links)


def wall_model(name, cx, cy, sx, sy, sz, colour):
    links = [box_link("wall", (cx, cy, sz / 2), (sx, sy, sz), C["wall"])]
    return model(name, links)


# ---------------------------------------------------------------- map raster
def rasterise():
    w, h = int(round(SIZE[0] / RES)), int(round(SIZE[1] / RES))
    grid = np.full((h, w), -1, dtype=np.int16)                # unknown outside
    xs = ORIGIN[0] + (np.arange(w) + 0.5) * RES
    ys = ORIGIN[1] + (np.arange(h) + 0.5) * RES
    X, Y = np.meshgrid(xs, ys)
    inside = (X > -4 + WALL_T / 2) & (X < 6 - WALL_T / 2) & (Y > -4 + WALL_T / 2) & (Y < 4 - WALL_T / 2)
    grid[inside] = 0
    for (_, cx, cy, sx, sy, _, _) in WALLS + FURNITURE:
        m = (np.abs(X - cx) <= sx / 2 + 1e-6) & (np.abs(Y - cy) <= sy / 2 + 1e-6)
        grid[m] = 100
    return grid


def save_map(grid):
    img = np.where(grid == 100, 0, np.where(grid == 0, 254, 205)).astype(np.uint8)
    img = img[::-1]                                         # PGM row 0 = top of the map
    h, w = img.shape
    os.makedirs(os.path.join(PKG, "maps"), exist_ok=True)
    with open(os.path.join(PKG, "maps", "showcase_apartment.pgm"), "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode())
        f.write(img.tobytes())
    with open(os.path.join(PKG, "maps", "showcase_apartment.yaml"), "w") as f:
        f.write("image: showcase_apartment.pgm\nmode: trinary\nresolution: 0.05\n"
                f"origin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")


def pick_dirt(grid):
    from scipy import ndimage
    free = grid == 0
    r = int(math.ceil(ROBOT_CLEAR / RES))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    reach = ndimage.binary_erosion(free, structure=(xx ** 2 + yy ** 2) <= r * r)
    rows, cols = np.nonzero(reach)
    rng = np.random.default_rng(SEED)
    spots = []
    for i in rng.permutation(len(rows)):
        x = ORIGIN[0] + (cols[i] + 0.5) * RES
        y = ORIGIN[1] + (rows[i] + 0.5) * RES
        if abs(x) < 0.8 and abs(y) < 0.8:
            continue                                         # keep the start pose clean
        if all(math.hypot(x - a, y - b) > 0.9 for a, b, _ in spots):
            spots.append((round(x, 2), round(y, 2), round(float(rng.uniform(0.06, 0.13)), 3)))
        if len(spots) == N_DIRT:
            break
    return spots


def dirt_model(i, x, y, r):
    # flat, visual-only stain; removed by dirt_manager when the robot drives over it
    return (f"<model name='dirt_{i}'><static>true</static><pose>{x} {y} 0.002 0 0 0</pose><link name='l'>"
            f"<visual name='v'><geometry><cylinder><radius>{r}</radius><length>0.002</length></cylinder></geometry>"
            f"{mat(C['dirt'], 0.0)}</visual></link></model>")


def world(spots):
    floor = ("<model name='floor'><static>true</static><link name='l'>"
             "<collision name='c'><geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>"
             "<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>"
             f"<visual name='v'><geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry>{mat((0.55, 0.57, 0.6), 0.0)}</visual></link></model>"
             "<model name='parquet'><static>true</static><link name='l'><pose>1 0 0.0005 0 0 0</pose>"
             f"<visual name='v'><geometry><box><size>10 8 0.001</size></box></geometry>{mat(C['floor'], 0.25)}</visual></link></model>"
             "<model name='rug'><static>true</static><link name='l'><pose>-1.8 0.4 0.001 0 0 0</pose>"
             f"<visual name='v'><geometry><box><size>3.0 2.4 0.001</size></box></geometry>{mat(C['rug'], 0.0)}</visual></link></model>")
    walls = "".join(wall_model(*w) for w in WALLS)
    furn = "".join(solid(*f) for f in FURNITURE)
    dirt = "".join(dirt_model(i, *s) for i, s in enumerate(spots))
    return f"""<?xml version="1.0" ?>
<!-- generated by cleaning_robot_showcase/tools/gen_showcase_world.py - edit that file, not this one -->
<sdf version="1.6">
  <world name="default">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>
    <scene><ambient>0.55 0.55 0.55 1</ambient><background>0.82 0.86 0.90 1</background><shadows>true</shadows><grid>false</grid></scene>
    <gui fullscreen="0">
      <camera name="user_camera"><pose>-6.5 -8.5 9.0 0 0.78 0.85</pose></camera>
    </gui>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose>
      <diffuse>0.85 0.85 0.82 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.3 -0.85</direction></light>
    <light type="point" name="lamp_living"><pose>-2 0 2.4 0 0 0</pose><diffuse>0.35 0.33 0.30 1</diffuse>
      <attenuation><range>8</range><constant>0.5</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation><cast_shadows>false</cast_shadows></light>
    <light type="point" name="lamp_kitchen"><pose>3.8 1 2.4 0 0 0</pose><diffuse>0.35 0.33 0.30 1</diffuse>
      <attenuation><range>8</range><constant>0.5</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation><cast_shadows>false</cast_shadows></light>
    {floor}
    {walls}
    {furn}
    {dirt}
  </world>
</sdf>
"""


def save_dirt(spots):
    with open(os.path.join(PKG, "config", "dirt_spots.yaml"), "w") as f:
        f.write("# generated by tools/gen_showcase_world.py: x, y, radius (m) of each dirt_<i> model\n")
        f.write("dirt_manager:\n  ros__parameters:\n")
        f.write("    dirt_x: [" + ", ".join(str(s[0]) for s in spots) + "]\n")
        f.write("    dirt_y: [" + ", ".join(str(s[1]) for s in spots) + "]\n")
        f.write("    dirt_r: [" + ", ".join(str(s[2]) for s in spots) + "]\n")


if __name__ == "__main__":
    g = rasterise()
    save_map(g)
    spots = pick_dirt(g)
    os.makedirs(os.path.join(PKG, "worlds"), exist_ok=True)
    os.makedirs(os.path.join(PKG, "config"), exist_ok=True)
    with open(os.path.join(PKG, "worlds", "showcase_apartment.world"), "w") as f:
        f.write(world(spots))
    save_dirt(spots)
    free = int((g == 0).sum())
    print(f"map {g.shape[1]}x{g.shape[0]} cells, free {free * RES * RES:.1f} m2, dirt spots {len(spots)}")
