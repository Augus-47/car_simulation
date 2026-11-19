#!/usr/bin/env python3
"""Create a clean map containing one square enclosure and a circle."""

import argparse
import math
from pathlib import Path

import cv2
import numpy as np
import yaml


def rotated_square(center, half_size, angle_degrees):
    angle = math.radians(angle_degrees)
    cosine = math.cos(angle)
    sine = math.sin(angle)
    corners = []
    for x, y in ((-half_size, -half_size), (half_size, -half_size),
                 (half_size, half_size), (-half_size, half_size)):
        corners.append((
            center[0] + x * cosine - y * sine,
            center[1] + x * sine + y * cosine,
        ))
    return np.rint(corners).astype(np.int32)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source_yaml", type=Path)
    parser.add_argument("output_yaml", type=Path)
    parser.add_argument("--center", type=float, nargs=2, default=(436, 503))
    parser.add_argument("--circle-radius", type=float, default=83)
    parser.add_argument("--square-half-size", type=float, default=185)
    parser.add_argument("--square-angle", type=float, default=23)
    parser.add_argument("--wall-thickness", type=int, default=5)
    parser.add_argument("--crop", type=int, nargs=4, default=(150, 210, 730, 800),
                        metavar=("LEFT", "TOP", "RIGHT", "BOTTOM"))
    args = parser.parse_args()

    with args.source_yaml.open("r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    source_image = args.source_yaml.parent / config["image"]
    if not source_image.exists():
        source_image = args.source_yaml.with_suffix(".pgm")
    source = cv2.imread(str(source_image), cv2.IMREAD_GRAYSCALE)
    if source is None:
        raise RuntimeError(f"Unable to read source map: {source_image}")

    height, width = source.shape
    square = rotated_square(args.center, args.square_half_size, args.square_angle)
    clean = np.full((height, width), 128, dtype=np.uint8)
    cv2.fillPoly(clean, [square], 254, lineType=cv2.LINE_8)
    cv2.polylines(clean, [square], True, 0, args.wall_thickness, cv2.LINE_8)
    center = tuple(np.rint(args.center).astype(int))
    cv2.circle(clean, center, round(args.circle_radius), 0,
               args.wall_thickness, cv2.LINE_8)

    left, top, right, bottom = args.crop
    if not (0 <= left < right <= width and 0 <= top < bottom <= height):
        raise ValueError(f"Crop {args.crop} is outside {width}x{height}")
    clean = clean[top:bottom, left:right]

    resolution = float(config["resolution"])
    origin = [float(value) for value in config["origin"]]
    output_origin = [
        origin[0] + left * resolution,
        origin[1] + (height - bottom) * resolution,
        origin[2],
    ]
    args.output_yaml.parent.mkdir(parents=True, exist_ok=True)
    output_pgm = args.output_yaml.with_suffix(".pgm")
    output_png = args.output_yaml.with_suffix(".png")
    cv2.imwrite(str(output_pgm), clean)
    cv2.imwrite(str(output_png), clean)

    output_config = dict(config)
    output_config["image"] = output_pgm.name
    output_config["origin"] = output_origin
    with args.output_yaml.open("w", encoding="utf-8") as stream:
        yaml.safe_dump(output_config, stream, sort_keys=False)

    out_height, out_width = clean.shape
    print(f"output: {out_width}x{out_height} pixels")
    print(f"size: {out_width * resolution:.2f} x {out_height * resolution:.2f} m")
    print(f"origin: {output_origin}")
    print(f"square corners in source pixels: {square.tolist()}")


if __name__ == "__main__":
    main()
