"""Fuse FM811 RGB-D capture into camera-frame table/object geometry."""

import argparse
import ctypes
import json
import os
from collections import deque
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont


def read_ppm(path: Path) -> Image.Image:
    return Image.open(path).convert("RGB")


def sdk_register_legacy_capture(folder: Path, metadata: dict, raw: np.ndarray) -> Image.Image:
    """Use the installed Camport4 mapper to register older captures on replay."""
    sdk_dir = folder.parents[2] / "camport4" / "lib" / "win" / "hostapp" / "x64"
    with os.add_dll_directory(str(sdk_dir)):
        mapper = ctypes.CDLL(str(sdk_dir / "tyimgproc.dll"))
        depth_info, rgb_info = metadata["depth"], metadata["rgb"]
        f9, f16, f12 = ctypes.c_float * 9, ctypes.c_float * 16, ctypes.c_float * 12

        class CameraCalib(ctypes.Structure):
            _fields_ = [("intrinsicWidth", ctypes.c_int32), ("intrinsicHeight", ctypes.c_int32),
                        ("intrinsic", f9), ("extrinsic", f16), ("distortion", f12)]

        def calib(info: dict) -> CameraCalib:
            return CameraCalib(info["width"], info["height"], f9(*info["intrinsics"]),
                               f16(*info["sdk_extrinsic"]), f12(*info["distortion"]))

        depth_calib, rgb_calib = calib(depth_info), calib(rgb_info)
        depth = (ctypes.c_uint16 * raw.size)(*raw.tolist())
        rgb_bytes = np.asarray(read_ppm(folder / "rgb.ppm"), dtype=np.uint8).tobytes()
        rgb = (ctypes.c_uint8 * len(rgb_bytes)).from_buffer_copy(rgb_bytes)
        mapped = (ctypes.c_uint8 * (raw.size * 3))()
        func = mapper.TYMapRGBImageToDepthCoordinate
        func.argtypes = [ctypes.POINTER(CameraCalib), ctypes.c_uint32, ctypes.c_uint32,
            ctypes.POINTER(ctypes.c_uint16), ctypes.POINTER(CameraCalib), ctypes.c_uint32,
            ctypes.c_uint32, ctypes.POINTER(ctypes.c_uint8), ctypes.POINTER(ctypes.c_uint8), ctypes.c_float]
        func.restype = ctypes.c_int32
        status = func(ctypes.byref(depth_calib), depth_info["width"], depth_info["height"], depth,
            ctypes.byref(rgb_calib), rgb_info["width"], rgb_info["height"], rgb, mapped,
            ctypes.c_float(metadata["depth_scale_mm"]))
        if status != 0:
            raise RuntimeError(f"Camport4 RGB-to-depth registration failed with status {status}")
        result = Image.frombytes("RGB", (depth_info["width"], depth_info["height"]), bytes(mapped))
        result.save(folder / "rgb_on_depth.ppm")
        return result


def fit_table_plane(points: np.ndarray, valid: np.ndarray, iterations: int,
                    threshold_mm: float, seed: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """RANSAC plane fit with a preference for the plane whose normal faces the camera."""
    flat = points.reshape(-1, 3)
    candidates = np.flatnonzero(valid.reshape(-1))
    if len(candidates) < 100:
        raise ValueError(f"Only {len(candidates)} valid points, insufficient for a plane fit")
    # Subsample for quick model scoring while refitting against all valid points later.
    rng = np.random.default_rng(seed)
    score_ids = rng.choice(candidates, min(18000, len(candidates)), replace=False)
    score_points = flat[score_ids]
    best_count, best_normal, best_offset = 0, None, 0.0
    for _ in range(iterations):
        sample = flat[rng.choice(candidates, 3, replace=False)]
        normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
        norm = np.linalg.norm(normal)
        if norm < 1e-8:
            continue
        normal /= norm
        # In the camera frame Z points away from the camera. The table's outward
        # normal therefore points approximately towards the camera.
        if normal[2] > 0:
            normal = -normal
        if normal[2] > -0.55:
            continue
        offset = -float(normal @ sample[0])
        count = int(np.count_nonzero(np.abs(score_points @ normal + offset) <= threshold_mm))
        if count > best_count:
            best_count, best_normal, best_offset = count, normal.copy(), offset
    if best_normal is None:
        raise ValueError("No dominant tabletop plane found. Try a clean, unobstructed table view.")
    inliers = valid & (np.abs(points @ best_normal + best_offset) <= threshold_mm)
    plane_points = points[inliers]
    if len(plane_points) < 100:
        raise ValueError("Plane fit produced too few inliers")
    center = np.median(plane_points, axis=0)
    _, _, vh = np.linalg.svd(plane_points - center, full_matrices=False)
    normal = vh[-1]
    if normal[2] > 0:
        normal = -normal
    offset = -float(normal @ center)
    residual = points @ normal + offset
    inliers = valid & (np.abs(residual) <= threshold_mm)
    return normal, offset, inliers


def connected_components(mask: np.ndarray, minimum: int) -> list[np.ndarray]:
    """8-connected components over a boolean organized depth image."""
    h, w = mask.shape
    seen = np.zeros((h, w), dtype=bool)
    components = []
    ys, xs = np.nonzero(mask)
    for y0, x0 in zip(ys.tolist(), xs.tolist()):
        if seen[y0, x0]:
            continue
        seen[y0, x0] = True
        q = deque([(y0, x0)])
        pixels = []
        while q:
            y, x = q.popleft()
            pixels.append(y * w + x)
            for ny in range(max(0, y - 1), min(h, y + 2)):
                for nx in range(max(0, x - 1), min(w, x + 2)):
                    if mask[ny, nx] and not seen[ny, nx]:
                        seen[ny, nx] = True
                        q.append((ny, nx))
        if len(pixels) >= minimum:
            components.append(np.asarray(pixels, dtype=np.int32))
    return components


def color_name(rgb: np.ndarray) -> str:
    r, g, b = (float(v) for v in rgb)
    if max(r, g, b) < 55:
        return "dark"
    if max(r, g, b) - min(r, g, b) < 22:
        return "light" if (r + g + b) / 3 > 175 else "gray"
    if r > g * 1.25 and r > b * 1.2:
        return "red/orange"
    if g > r * 1.18 and g > b * 1.15:
        return "green"
    if b > r * 1.18 and b > g * 1.1:
        return "blue"
    return "mixed"


def analyze(folder: Path, plane_threshold: float, object_height: float,
            minimum_pixels: int, iterations: int, seed: int) -> dict:
    metadata = json.loads((folder / "capture.json").read_text(encoding="utf-8"))
    width, height = int(metadata["depth"]["width"]), int(metadata["depth"]["height"])
    raw = np.fromfile(folder / "depth16.raw", dtype="<u2")
    if raw.size != width * height:
        raise ValueError("depth16.raw size differs from capture metadata")
    depth_mm = raw.reshape(height, width).astype(np.float32) * float(metadata["depth_scale_mm"])
    intrinsics = np.asarray(metadata["depth"]["intrinsics"], dtype=np.float64).reshape(3, 3)
    u, v = np.meshgrid(np.arange(width), np.arange(height))
    z = depth_mm
    points = np.stack(((u - intrinsics[0, 2]) * z / intrinsics[0, 0],
                       (v - intrinsics[1, 2]) * z / intrinsics[1, 1], z), axis=-1)
    raw_image = raw.reshape(height, width)
    valid = (raw_image != 0) & np.isfinite(points).all(axis=-1) & (z > 0)
    registered_path = folder / "rgb_on_depth.ppm"
    rgb_image = read_ppm(registered_path) if registered_path.exists() else sdk_register_legacy_capture(folder, metadata, raw)
    if rgb_image.size != (width, height):
        raise ValueError("rgb_on_depth.ppm is not registered to the depth image")
    rgb = np.asarray(rgb_image, dtype=np.uint8)

    normal, offset, plane_inliers = fit_table_plane(points, valid, iterations, plane_threshold, seed)
    signed_height = points @ normal + offset
    foreground = valid & ~plane_inliers & (signed_height > object_height)
    # Suppress isolated noise without losing the 3-cm scale objects under test.
    components = connected_components(foreground, minimum_pixels)
    objects = []
    for index, flat_ids in enumerate(components, start=1):
        yy, xx = np.unravel_index(flat_ids, (height, width))
        xyz = points[yy, xx]
        heights = signed_height[yy, xx]
        colors = rgb[yy, xx].astype(np.float32)
        median_rgb = np.median(colors, axis=0).round().astype(int)
        objects.append({
            "id": index,
            "class": "unknown_object",
            "detection_method": "table_plane_height_connected_component_with_registered_rgb",
            "bbox_depth_px_xyxy": [int(xx.min()), int(yy.min()), int(xx.max() + 1), int(yy.max() + 1)],
            "center_camera_mm_xyz": np.median(xyz, axis=0).round(2).tolist(),
            "bounds_camera_mm_xyz_min": xyz.min(axis=0).round(2).tolist(),
            "bounds_camera_mm_xyz_max": xyz.max(axis=0).round(2).tolist(),
            "height_above_table_mm": {
                "p10": round(float(np.percentile(heights, 10)), 2),
                "median": round(float(np.median(heights)), 2),
                "p90": round(float(np.percentile(heights, 90)), 2),
            },
            "point_count": int(len(flat_ids)),
            "median_rgb": median_rgb.tolist(),
            "visual_color_hint": color_name(median_rgb),
        })

    plane_values = signed_height[plane_inliers]
    result = {
        "schema": "fm811_rgbd_scene_v1",
        "units": {"position": "mm", "height": "mm", "image": "pixel"},
        "coordinate_frame": "camera_optical_frame_from_Camport4_depth_intrinsics",
        "robot_frame_transform": None,
        "capture": {"folder": folder.name, "rgb_timestamp_us": metadata["rgb"]["timestamp_us"],
                    "depth_timestamp_us": metadata["depth"]["timestamp_us"],
                    "depth_size_px": [width, height], "valid_depth_points": int(valid.sum())},
        "registration": "Camport4 TYMapRGBImageToDepthCoordinate, color aligned to depth pixels",
        "table_plane": {"normal_camera": normal.round(8).tolist(), "offset_mm": round(offset, 6),
                        "inlier_count": int(plane_inliers.sum()),
                        "residual_mad_mm": round(float(np.median(np.abs(plane_values - np.median(plane_values)))), 3)},
        "object_detection": {"semantic_model": None,
                             "note": "Geometric object candidates are detected and RGB color features are attached. No pretrained semantic detector is bundled, so object names remain unknown_object."},
        "objects": objects,
    }

    overlay = rgb_image.copy()
    draw = ImageDraw.Draw(overlay)
    try:
        font = ImageFont.truetype("arial.ttf", 14)
    except OSError:
        font = ImageFont.load_default()
    for obj in objects:
        x0, y0, x1, y1 = obj["bbox_depth_px_xyxy"]
        draw.rectangle((x0, y0, x1 - 1, y1 - 1), outline=(255, 40, 30), width=2)
        draw.text((x0, max(0, y0 - 16)), f"{obj['id']} {obj['visual_color_hint']} {obj['height_above_table_mm']['median']}mm",
                  fill=(255, 255, 0), stroke_width=1, stroke_fill=(0, 0, 0), font=font)
    overlay.save(folder / "scene_overlay.png")
    (folder / "scene.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--plane-threshold-mm", type=float, default=4.0)
    parser.add_argument("--object-height-mm", type=float, default=8.0)
    parser.add_argument("--minimum-pixels", type=int, default=18)
    parser.add_argument("--iterations", type=int, default=500)
    parser.add_argument("--seed", type=int, default=2026)
    args = parser.parse_args()
    result = analyze(args.folder.resolve(), args.plane_threshold_mm, args.object_height_mm,
                     args.minimum_pixels, args.iterations, args.seed)
    print(f"Table plane inliers: {result['table_plane']['inlier_count']}")
    print(f"Geometric object candidates: {len(result['objects'])}")
    for obj in result["objects"]:
        print(f"#{obj['id']} {obj['visual_color_hint']}: center={obj['center_camera_mm_xyz']} mm, "
              f"height={obj['height_above_table_mm']['median']} mm, points={obj['point_count']}")
    print(f"Saved {args.folder / 'scene.json'} and {args.folder / 'scene_overlay.png'}")


if __name__ == "__main__":
    main()
