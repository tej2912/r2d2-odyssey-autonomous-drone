"""Generate the Gazebo world: textured 1 m maze, Iris quad, simulated X4 Pro / OAK-D Lite / TF-Luna.

World frame: +Y is the inward grid axis. The launch pad is the world origin, so
grid cell (cx, cy) has its centre at world (cx - 7, cy + 1). Entry cell is (7, 0).
"""
import argparse
import json
import re
from pathlib import Path

import cv2
import numpy as np

DIRS = dict(N=(0, 1), E=(1, 0), S=(0, -1), W=(-1, 0))
PAD = (7, -1)
WALL_T, WALL_H = 0.05, 2.0

LOOP = [(7, 0), (7, 1), (7, 2), (8, 2), (8, 1), (8, 0)]
MAZES = {
    # cells, extra walls between adjacent open cells
    "loop": (LOOP, [((7, 0), (8, 0))]),
    "corridor": ([(7, 0), (7, 1)], []),
}


def texture(path, seed):
    """Speckled plaster-like texture: corners for visual odometry, no large person-shaped blocks."""
    rng = np.random.default_rng(seed)
    img = np.zeros((512, 512, 3), np.float32)
    for size, weight in ((64, .45), (128, .35), (256, .2)):
        img += weight * cv2.resize(rng.random((size, size, 3)).astype(np.float32), (512, 512),
                                   interpolation=cv2.INTER_LINEAR)
    cv2.imwrite(str(path), (70 + 170 * img).clip(0, 255).astype(np.uint8))


def box(name, x, y, z, sx, sy, sz, tex):
    geom = f"<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>"
    return f"""
    <model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose><link name="l">
      <collision name="c">{geom}</collision>
      <visual name="v">{geom}<material><diffuse>1 1 1 1</diffuse><pbr><metal>
        <albedo_map>{tex}</albedo_map><roughness>0.9</roughness><metalness>0.0</metalness></metal></pbr></material></visual>
    </link></model>"""


def wall_list(cells, extra):
    """Walls as (x, y, 'h' or 'v') in world coordinates, one metre long each."""
    cells, blocked, out = set(cells), {frozenset(e) for e in extra}, set()
    for (cx, cy) in cells:
        for dx, dy in DIRS.values():
            n = (cx + dx, cy + dy)
            if n == PAD or (n in cells and frozenset(((cx, cy), n)) not in blocked):
                continue
            if n[1] < 0:
                continue        # part of the arena front wall
            out.add((round(cx - 7 + dx / 2, 2), round(cy + 1 + dy / 2, 2), "h" if dy else "v"))
    return sorted(out)


def person(name, x, y, yaw):
    """Standing human mesh with a simple collision box."""
    mesh = "/opt/airmouse-sim/models/MaleVisitorOnPhone/meshes/MaleVisitorStatic.obj"
    return f"""
    <model name="{name}"><static>true</static><pose>{x} {y} 0 0 0 {yaw}</pose><link name="l">
      <collision name="c"><pose>0 0 0.9 0 0 0</pose><geometry><box><size>.45 .35 1.8</size></box></geometry></collision>
      <visual name="v"><geometry><mesh><uri>file://{mesh}</uri></mesh></geometry></visual></link></model>"""


SENSORS = """
    <link name="sensors">
      <inertial><mass>0.02</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>
      <sensor name="x4pro" type="gpu_lidar"><pose>0 0 0.12 0 0 0</pose><topic>/sim/scan</topic>
        <update_rate>10</update_rate><lidar><scan><horizontal><samples>500</samples>
        <min_angle>-3.14159</min_angle><max_angle>3.12903</max_angle></horizontal></scan>
        <range><min>0.12</min><max>10</max></range>
        <noise><type>gaussian</type><mean>0</mean><stddev>0.008</stddev></noise></lidar></sensor>
      <sensor name="tfluna" type="gpu_lidar"><pose>0 0 -0.05 0 1.5708 0</pose><topic>/sim/floor</topic>
        <update_rate>50</update_rate><lidar><scan><horizontal><samples>3</samples>
        <min_angle>-0.01</min_angle><max_angle>0.01</max_angle></horizontal></scan>
        <range><min>0.05</min><max>8</max></range></lidar></sensor>
      <sensor name="oak" type="rgbd_camera"><pose>0.17 0 0 0 0.174533 0</pose><topic>/sim/oak</topic>
        <update_rate>15</update_rate><camera><horizontal_fov>1.2043</horizontal_fov>
        <image><width>640</width><height>480</height></image><clip><near>0.2</near><far>15</far></clip></camera></sensor>
    </link>
    <joint name="sensors_joint" type="fixed"><parent>iris_with_standoffs::base_link</parent><child>sensors</child></joint>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_topic>/sim/truth</odom_topic><odom_frame>world</odom_frame><robot_base_frame>base_link</robot_base_frame>
      <dimensions>3</dimensions><odom_publish_frequency>50</odom_publish_frequency></plugin>
"""


def main():
    p = argparse.ArgumentParser()
    p.add_argument("out")
    p.add_argument("--plugin", default="/opt/airmouse-sim/ardupilot_gazebo")
    p.add_argument("--maze", choices=MAZES, default="loop")
    p.add_argument("--hall", type=float, default=5., help="distance from pad to surrounding hall walls, m")
    p.add_argument("--person", action="append", default=[], help="grid position x,y of a standing person")
    p.add_argument("--low", action="store_true", help="1.25 m high block between (7,1) and (8,1), below the lidar plane")
    a = p.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    tex = []
    for i in range(6):
        tex.append(out / f"tex{i}.png")
        texture(tex[-1], i)

    cells, extra = MAZES[a.maze]
    walls = wall_list(cells, extra)
    models = [box("floor", 0, 0, -.05, 40, 40, .1, tex[0])]
    segs = []
    for i, (x, y, k) in enumerate(walls):
        sx, sy = (1 + WALL_T, WALL_T) if k == "h" else (WALL_T, 1 + WALL_T)
        models.append(box(f"wall{i}", x, y, WALL_H / 2, sx, sy, WALL_H, tex[1 + i % 5]))
        segs.append([x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2])
    # Arena front wall either side of the doorway, as a 15 m wide competition arena would have
    for i, x in enumerate((-4, 4)):
        models.append(box(f"front{i}", x, .5, WALL_H / 2, 7, WALL_T, WALL_H, tex[2 + i]))
        segs.append([x - 3.5, .5 - WALL_T / 2, x + 3.5, .5 + WALL_T / 2])
    h = a.hall
    for i, (x, y, sx, sy) in enumerate([(0, -h, 2 * h, .1), (-h, 0, .1, 2 * h), (h, 0, .1, 2 * h), (0, max(h, 5), 2 * h, .1)]):
        models.append(box(f"hall{i}", x, y, 1.5, sx, sy, 3, tex[1 + i]))
    for i, xy in enumerate(a.person):
        gx, gy = map(float, xy.split(","))
        models.append(person(f"person{i}", gx - 7, gy + 1, 0))
    if a.low:
        models.append(box("low_block", .5, 2, .625, .10, .9, 1.25, tex[3]))
        segs.append([.45, 1.55, .55, 2.45])

    sdf = (Path(a.plugin) / "models/iris_with_ardupilot/model.sdf").read_text()
    body = re.search(r"<model name=\"iris_with_ardupilot\">(.*)</model>", sdf, re.S).group(1)
    quad = f'<model name="iris"><pose>0 0 0.2 0 0 1.570796</pose>{body}{SENSORS}</model>'
    world = f"""<?xml version="1.0"?>
<sdf version="1.9"><world name="airmouse">
  <physics name="1ms" type="ignore"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
  <scene><ambient>0.7 0.7 0.7</ambient><background>0.8 0.8 0.8</background><shadows>false</shadows></scene>
  <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
    <diffuse>0.7 0.7 0.7 1</diffuse><specular>0 0 0 1</specular><direction>-0.4 0.3 -0.85</direction></light>
  {''.join(models)}
  {quad}
</world></sdf>"""
    (out / "airmouse.sdf").write_text(world)
    (out / "layout.json").write_text(json.dumps(dict(cells=cells, walls=segs, maze=a.maze, hall=h, low=a.low)))
    print("world", out / "airmouse.sdf", len(walls), "walls,", len(cells), "cells")


if __name__ == "__main__":
    main()
