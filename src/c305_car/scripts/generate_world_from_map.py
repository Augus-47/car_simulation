#!/usr/bin/env python3
"""Generate a Gazebo Classic world and collision mesh from a ROS map."""

import argparse
import struct
from pathlib import Path
from xml.sax.saxutils import escape

import cv2
import numpy as np
import yaml


def load_map(yaml_path):
    with yaml_path.open("r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    image_path = yaml_path.parent / config["image"]
    if not image_path.exists():
        image_path = yaml_path.with_suffix(".pgm")
    image = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise RuntimeError(f"Unable to read map image: {image_path}")
    occupancy = image.astype(np.float32) / 255.0
    if not bool(config.get("negate", 0)):
        occupancy = 1.0 - occupancy
    occupied = (occupancy >= float(config.get("occupied_thresh", 0.65))).astype(np.uint8)
    resolution = float(config["resolution"])
    origin = tuple(float(value) for value in config["origin"][:3])
    return occupied, resolution, origin, image_path


def clean_occupancy(occupied, min_component_pixels, inflate_pixels):
    count, labels, stats, _ = cv2.connectedComponentsWithStats(occupied, 8)
    cleaned = np.zeros_like(occupied)
    for component in range(1, count):
        if stats[component, cv2.CC_STAT_AREA] >= min_component_pixels:
            cleaned[labels == component] = 1
    if inflate_pixels > 0:
        size = inflate_pixels * 2 + 1
        cleaned = cv2.dilate(cleaned, np.ones((size, size), dtype=np.uint8))
    return cleaned


def rectangles_from_mask(mask):
    """Merge identical horizontal runs in adjacent rows."""
    active = {}
    rectangles = []
    for row_index, row in enumerate(mask):
        transitions = np.diff(np.r_[0, row, 0])
        starts = np.flatnonzero(transitions == 1)
        ends = np.flatnonzero(transitions == -1)
        current = {}
        for start, end in zip(starts, ends):
            run = (int(start), int(end))
            current[run] = active.get(run, row_index)
        for run, first_row in active.items():
            if run not in current:
                rectangles.append((run[0], run[1], first_row, row_index))
        active = current
    for run, first_row in active.items():
        rectangles.append((run[0], run[1], first_row, mask.shape[0]))
    return rectangles


def box_triangles(x0, x1, y0, y1, z0, z1):
    vertices = [
        (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
        (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
    ]
    faces = [
        (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
        (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5),
        (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7),
    ]
    return [[vertices[index] for index in face] for face in faces]


def write_binary_stl(path, rectangles, height, resolution, origin, wall_height):
    with path.open("wb") as stream:
        stream.write(b"c305 map occupancy mesh".ljust(80, b" "))
        stream.write(struct.pack("<I", len(rectangles) * 12))
        for col0, col1, row0, row1 in rectangles:
            x0 = origin[0] + col0 * resolution
            x1 = origin[0] + col1 * resolution
            y0 = origin[1] + (height - row1) * resolution
            y1 = origin[1] + (height - row0) * resolution
            for triangle in box_triangles(x0, x1, y0, y1, 0.0, wall_height):
                a, b, c = (np.asarray(vertex, dtype=np.float32) for vertex in triangle)
                normal = np.cross(b - a, c - a)
                length = float(np.linalg.norm(normal))
                if length:
                    normal /= length
                values = normal.tolist() + a.tolist() + b.tolist() + c.tolist()
                stream.write(struct.pack("<12fH", *values, 0))


def write_world(path, mesh_name, width, height, resolution, origin):
    map_width = width * resolution
    map_height = height * resolution
    center_x = origin[0] + map_width / 2.0
    center_y = origin[1] + map_height / 2.0
    camera_z = max(map_width, map_height) * 0.9
    # gazebo_c305_car.launch.py adds the package share directory to
    # GAZEBO_RESOURCE_PATH, so this URI works from both source and install trees.
    mesh_uri = escape(f"file://worlds/{mesh_name}")
    world = f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="map4">
    <physics name="ode_physics" default="1" type="ode"><real_time_update_rate>1000</real_time_update_rate><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <scene><ambient>0.55 0.55 0.55 1</ambient><background>0.78 0.86 0.94 1</background><shadows>true</shadows></scene>
    <light name="sun" type="directional"><cast_shadows>true</cast_shadows><pose>0 0 30 0 0 0</pose><diffuse>0.9 0.9 0.85 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.25 -0.88</direction></light>
    <model name="map4_ground"><static>true</static><pose>{center_x:.6f} {center_y:.6f} -0.05 0 0 0</pose><link name="ground">
      <collision name="collision"><surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface><geometry><box><size>{map_width + 4.0:.6f} {map_height + 4.0:.6f} 0.1</size></box></geometry></collision>
      <visual name="visual"><geometry><box><size>{map_width + 4.0:.6f} {map_height + 4.0:.6f} 0.1</size></box></geometry><material><ambient>0.32 0.34 0.35 1</ambient><diffuse>0.45 0.47 0.48 1</diffuse></material></visual>
    </link></model>
    <model name="map4_obstacles"><static>true</static><link name="walls">
      <collision name="collision"><geometry><mesh><uri>{mesh_uri}</uri></mesh></geometry></collision>
      <visual name="visual"><geometry><mesh><uri>{mesh_uri}</uri></mesh></geometry><material><ambient>0.48 0.48 0.50 1</ambient><diffuse>0.66 0.66 0.68 1</diffuse></material></visual>
    </link></model>
    <gui fullscreen="0"><camera name="map4_overview"><pose>{center_x:.6f} {center_y - map_height * 0.65:.6f} {camera_z:.6f} 0 0.82 1.5708</pose><view_controller>orbit</view_controller></camera></gui>
  </world>
</sdf>
"""
    path.write_text(world, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("map_yaml", type=Path)
    parser.add_argument("world_output", type=Path)
    parser.add_argument("--wall-height", type=float, default=2.2)
    parser.add_argument("--min-component-pixels", type=int, default=4)
    parser.add_argument("--inflate-pixels", type=int, default=1)
    args = parser.parse_args()
    occupied, resolution, origin, image_path = load_map(args.map_yaml.resolve())
    cleaned = clean_occupancy(occupied, args.min_component_pixels, args.inflate_pixels)
    rectangles = rectangles_from_mask(cleaned)
    args.world_output.parent.mkdir(parents=True, exist_ok=True)
    mesh_path = args.world_output.with_name(f"{args.world_output.stem}_walls.stl")
    height, width = cleaned.shape
    write_binary_stl(mesh_path, rectangles, height, resolution, origin, args.wall_height)
    write_world(args.world_output, mesh_path.name, width, height, resolution, origin)
    print(f"source image: {image_path}")
    print(f"map size: {width} x {height} pixels ({width * resolution:.2f} x {height * resolution:.2f} m)")
    print(f"wall rectangles: {len(rectangles)}")
    print(f"world: {args.world_output}")
    print(f"mesh: {mesh_path}")


if __name__ == "__main__":
    main()
