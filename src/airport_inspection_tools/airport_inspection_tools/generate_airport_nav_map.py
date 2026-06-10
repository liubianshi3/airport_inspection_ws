import argparse
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np


def parse_pose(text):
    vals = [float(x) for x in (text or "").split()]
    vals += [0.0] * (6 - len(vals))
    return vals[:6]


def yaw_to_rot(yaw):
    c = math.cos(yaw)
    s = math.sin(yaw)
    return np.array([[c, -s], [s, c]], dtype=float)


def local_to_world_xy(points, x, y, yaw):
    rot = yaw_to_rot(yaw)
    pts = np.asarray(points, dtype=float)
    return pts @ rot.T + np.array([x, y], dtype=float)


def z_bounds_for_box(size, z):
    return z - size[2] * 0.5, z + size[2] * 0.5


def z_bounds_for_cylinder(radius, length, roll, pitch, z):
    # SDF cylinders are aligned along local Z. For this scene, only roll is used
    # to lay aircraft tires sideways, so this axis transform is sufficient.
    axis = np.array([
        math.sin(pitch),
        -math.sin(roll) * math.cos(pitch),
        math.cos(roll) * math.cos(pitch),
    ])
    z_half = abs(axis[2]) * length * 0.5 + math.sqrt(max(0.0, 1.0 - axis[2] ** 2)) * radius
    return z - z_half, z + z_half


def box_polygon(size, x, y, yaw, padding):
    hx = size[0] * 0.5 + padding
    hy = size[1] * 0.5 + padding
    return local_to_world_xy([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]], x, y, yaw)


def circle_polygon(radius, x, y, padding, samples=48):
    r = radius + padding
    return np.array([
        [x + math.cos(2.0 * math.pi * i / samples) * r, y + math.sin(2.0 * math.pi * i / samples) * r]
        for i in range(samples)
    ])


def capsule_polygon(length, radius, x, y, yaw, padding, samples=24):
    r = radius + padding
    half = length * 0.5
    pts = []
    for i in range(samples + 1):
        a = math.pi * 0.5 - math.pi * i / samples
        pts.append([half + math.cos(a) * r, math.sin(a) * r])
    for i in range(samples + 1):
        a = -math.pi * 0.5 - math.pi * i / samples
        pts.append([-half + math.cos(a) * r, math.sin(a) * r])
    return local_to_world_xy(pts, x, y, yaw)


def point_in_poly(xs, ys, poly):
    inside = np.zeros(xs.shape, dtype=bool)
    xj, yj = poly[-1]
    for xi, yi in poly:
        crosses = ((yi > ys) != (yj > ys)) & (xs < (xj - xi) * (ys - yi) / ((yj - yi) + 1e-12) + xi)
        inside ^= crosses
        xj, yj = xi, yi
    return inside


def draw_polygon(grid, origin_x, origin_y, resolution, poly):
    height, width = grid.shape
    min_x, min_y = poly.min(axis=0)
    max_x, max_y = poly.max(axis=0)
    c0 = max(0, int(math.floor((min_x - origin_x) / resolution)) - 1)
    c1 = min(width - 1, int(math.ceil((max_x - origin_x) / resolution)) + 1)
    r0 = max(0, int(math.floor((min_y - origin_y) / resolution)) - 1)
    r1 = min(height - 1, int(math.ceil((max_y - origin_y) / resolution)) + 1)
    if c1 < c0 or r1 < r0:
        return 0
    cols = np.arange(c0, c1 + 1)
    rows = np.arange(r0, r1 + 1)
    xs = origin_x + (cols + 0.5) * resolution
    ys = origin_y + (rows + 0.5) * resolution
    xx, yy = np.meshgrid(xs, ys)
    mask = point_in_poly(xx, yy, poly)
    before = int(np.count_nonzero(grid))
    pgm_rows = height - 1 - rows
    grid[np.ix_(pgm_rows, cols)] |= mask
    return int(np.count_nonzero(grid)) - before


def element_pose(elem):
    pose = elem.find("pose")
    return parse_pose(pose.text if pose is not None else "")


def geometry_shape(geometry):
    box = geometry.find("box")
    if box is not None:
        size_el = box.find("size")
        if size_el is None:
            return None
        return "box", [float(x) for x in size_el.text.split()]
    cyl = geometry.find("cylinder")
    if cyl is not None:
        radius = float(cyl.findtext("radius", "0"))
        length = float(cyl.findtext("length", "0"))
        return "cylinder", {"radius": radius, "length": length}
    sphere = geometry.find("sphere")
    if sphere is not None:
        radius = float(sphere.findtext("radius", "0"))
        return "sphere", {"radius": radius}
    return None


def collect_collisions_from_model_element(model, model_name, model_pose):
    collisions = []
    for link in model.findall(".//link"):
        lx, ly, lz, lr, lp, lyaw = element_pose(link)
        for collision in link.findall("collision"):
            name = collision.get("name", "")
            if "ground" in name.lower():
                continue
            geometry = collision.find("geometry")
            if geometry is None:
                continue
            shape = geometry_shape(geometry)
            if shape is None:
                continue
            cx, cy, cz, cr, cp, cyaw = element_pose(collision)
            collisions.append({
                "model": model_name,
                "shape": shape,
                "pose": [
                    model_pose[0] + lx + cx,
                    model_pose[1] + ly + cy,
                    model_pose[2] + lz + cz,
                    model_pose[3] + lr + cr,
                    model_pose[4] + lp + cp,
                    model_pose[5] + lyaw + cyaw,
                ],
            })
    return collisions


def collect_collisions_from_model(model_path, model_name, model_pose, model_dir):
    root = ET.parse(model_path).getroot()
    model = root.find("model")
    if model is None:
        return []
    return collect_collisions_from_model_element(model, model_name, model_pose)


def collect_world_collisions(world_path, models_dir):
    root = ET.parse(world_path).getroot()
    world = root.find("world")
    collisions = []
    for model in world.findall("model"):
        name = model.get("name", "")
        model_pose = element_pose(model)
        collisions.extend(collect_collisions_from_model_element(model, name, model_pose))

    for include in world.findall("include"):
        name = include.findtext("name", "included_model")
        uri = include.findtext("uri", "")
        pose = parse_pose(include.findtext("pose", ""))
        if not uri.startswith("model://"):
            continue
        model_name = uri.replace("model://", "", 1)
        model_sdf = models_dir / model_name / "model.sdf"
        if model_sdf.exists():
            collisions.extend(collect_collisions_from_model(model_sdf, name, pose, models_dir))
    return collisions


def z_bounds(shape, pose):
    _, _, z, roll, pitch, _ = pose
    kind, data = shape
    if kind == "box":
        return z_bounds_for_box(data, z)
    if kind == "cylinder":
        return z_bounds_for_cylinder(data["radius"], data["length"], roll, pitch, z)
    if kind == "sphere":
        r = data["radius"]
        return z - r, z + r
    return 999.0, 999.0


def footprint_polygon(shape, pose, padding):
    x, y, _, roll, pitch, yaw = pose
    kind, data = shape
    if kind == "box":
        return box_polygon(data, x, y, yaw, padding)
    if kind == "sphere":
        return circle_polygon(data["radius"], x, y, padding)
    if kind == "cylinder":
        axis_is_vertical = abs(math.cos(roll) * math.cos(pitch)) > 0.7
        if axis_is_vertical:
            return circle_polygon(data["radius"], x, y, padding)
        return capsule_polygon(data["length"], data["radius"], x, y, yaw, padding)
    return None


def write_pgm(path, occupied):
    image = np.where(occupied, 0, 254).astype(np.uint8)
    with path.open("wb") as f:
        f.write(f"P5\n{image.shape[1]} {image.shape[0]}\n255\n".encode("ascii"))
        f.write(image.tobytes())


def write_yaml(path, image_name, resolution, origin_x, origin_y):
    path.write_text(
        "\n".join([
            f"image: {image_name}",
            "mode: trinary",
            f"resolution: {resolution}",
            f"origin: [{origin_x}, {origin_y}, 0.0]",
            "negate: 0",
            "occupied_thresh: 0.65",
            "free_thresh: 0.25",
            "",
        ]),
        encoding="utf-8",
    )


def main():
    parser = argparse.ArgumentParser(description="Generate a Nav2 occupancy map from low static Gazebo collisions.")
    parser.add_argument("--world", default="/home/dell/airport_inspection_ws/src/airport_worlds/worlds/airport_visual_demo.world")
    parser.add_argument("--models-dir", default="/home/dell/airport_inspection_ws/src/airport_worlds/models")
    parser.add_argument("--output-prefix", default="/home/dell/airport_inspection_ws/src/airport_worlds/maps/airport_visual_demo_nav_map")
    parser.add_argument("--origin-x", type=float, default=-8.0)
    parser.add_argument("--origin-y", type=float, default=-16.0)
    parser.add_argument("--width", type=float, default=24.0)
    parser.add_argument("--height", type=float, default=22.0)
    parser.add_argument("--resolution", type=float, default=0.05)
    parser.add_argument("--height-threshold", type=float, default=0.35)
    parser.add_argument("--padding", type=float, default=0.08)
    args = parser.parse_args()

    cols = int(round(args.width / args.resolution))
    rows = int(round(args.height / args.resolution))
    occupied = np.zeros((rows, cols), dtype=bool)
    collisions = collect_world_collisions(Path(args.world), Path(args.models_dir))

    used = []
    skipped = []
    for collision in collisions:
        z_min, z_max = z_bounds(collision["shape"], collision["pose"])
        if z_min > args.height_threshold:
            skipped.append((collision["model"], z_min, z_max))
            continue
        poly = footprint_polygon(collision["shape"], collision["pose"], args.padding)
        if poly is None:
            continue
        added = draw_polygon(occupied, args.origin_x, args.origin_y, args.resolution, poly)
        used.append((collision["model"], collision["shape"][0], z_min, z_max, added))

    prefix = Path(args.output_prefix)
    pgm_path = prefix.with_suffix(".pgm")
    yaml_path = prefix.with_suffix(".yaml")
    write_pgm(pgm_path, occupied)
    write_yaml(yaml_path, pgm_path.name, args.resolution, args.origin_x, args.origin_y)

    print(f"output_yaml={yaml_path}")
    print(f"output_pgm={pgm_path}")
    print(f"grid={cols}x{rows} resolution={args.resolution} origin=({args.origin_x},{args.origin_y})")
    print(f"height_threshold={args.height_threshold} padding={args.padding}")
    print(f"occupied_cells={int(np.count_nonzero(occupied))} free_cells={int(occupied.size - np.count_nonzero(occupied))}")
    print("used_collisions:")
    for model, kind, z_min, z_max, added in used:
        print(f"  {model:24s} {kind:8s} z=[{z_min:.3f},{z_max:.3f}] added_cells={added}")
    print("skipped_high_collisions:")
    for model, z_min, z_max in skipped:
        print(f"  {model:24s} z=[{z_min:.3f},{z_max:.3f}]")


if __name__ == "__main__":
    main()
