"""
Interactively match camera images to point-cloud files.

Default data layout:
  data/imgs/image_N.jpg
  data/pcl/pclN.pcd

Open3D point loading uses a different handedness than the LiDAR capture path here,
so the utility flips the point-cloud Y axis before projection by default. Override
with --axis-scale 1,1,1 if the raw point-cloud coordinates should be used.

Controls in the preview window:
  a / left      previous PCD
  d / right     next PCD
  w / up        previous image
  x / down      next image
  - / +         jump PCD backward/forward by --jump
  space/enter   accept current image -> PCD match and advance
  o             save current overlay preview
  r             reload current PCD from disk
  q / esc       quit
"""

from __future__ import annotations

import argparse
import csv
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import open3d as o3d


IMAGE_EXTENSIONS = {".bmp", ".jpeg", ".jpg", ".png", ".tif", ".tiff"}
PCD_EXTENSIONS = {".pcd", ".ply"}
LEFT_KEYS = {81, 2424832}
RIGHT_KEYS = {83, 2555904}
UP_KEYS = {82, 2490368}
DOWN_KEYS = {84, 2621440}


@dataclass(frozen=True)
class IndexedFile:
    path: Path
    index: int


@dataclass
class MatchRecord:
    image_index: int
    image_file: str
    pcl_index: int
    pcl_file: str
    offset: int
    image_path: str
    pcl_path: str


def repo_root() -> Path:
    return Path(__file__).resolve().parents[2]


def extract_last_int(path: Path) -> int | None:
    matches = re.findall(r"\d+", path.stem)
    if not matches:
        return None
    return int(matches[-1])


def collect_indexed_files(directory: Path, extensions: set[str]) -> list[IndexedFile]:
    if not directory.exists():
        raise FileNotFoundError(f"Directory does not exist: {directory}")

    files: list[IndexedFile] = []
    for path in directory.iterdir():
        if not path.is_file() or path.suffix.lower() not in extensions:
            continue
        index = extract_last_int(path)
        if index is None:
            continue
        files.append(IndexedFile(path=path, index=index))

    files.sort(key=lambda item: (item.index, item.path.name.lower()))
    return files


def parse_vector(text: str, expected_len: int, name: str) -> np.ndarray:
    parts = [part.strip() for part in text.split(",") if part.strip()]
    if len(parts) != expected_len:
        raise argparse.ArgumentTypeError(
            f"{name} must contain {expected_len} comma-separated numbers"
        )
    try:
        return np.array([float(part) for part in parts], dtype=np.float64)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"{name} contains a non-numeric value") from exc


def nearest_file_position(files: list[IndexedFile], target_index: int) -> int:
    best_pos = 0
    best_distance = abs(files[0].index - target_index)
    for pos, item in enumerate(files[1:], start=1):
        distance = abs(item.index - target_index)
        if distance < best_distance:
            best_pos = pos
            best_distance = distance
    return best_pos


def position_for_exact_or_nearest(files: list[IndexedFile], target_index: int | None) -> int:
    if target_index is None:
        return 0
    return nearest_file_position(files, target_index)


def camera_intrinsics(width: int, height: int, fov_degrees: float) -> np.ndarray:
    focal_length = width / (2.0 * math.tan(math.radians(fov_degrees) / 2.0))
    cx = width / 2.0
    cy = height / 2.0
    return np.array(
        [
            [focal_length, 0.0, cx],
            [0.0, focal_length, cy],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def world_to_camera_transform(translation: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation
    transform[:3, 3] = -rotation @ translation
    return transform


def load_points(path: Path) -> np.ndarray:
    point_cloud = o3d.io.read_point_cloud(str(path))
    if point_cloud.is_empty():
        raise ValueError(f"Point cloud is empty or unreadable: {path}")
    return np.asarray(point_cloud.points).astype(np.float64, copy=False)


def project_points(
    points: np.ndarray,
    intrinsics: np.ndarray,
    transform: np.ndarray,
    width: int,
    height: int,
    max_points: int,
    axis_scale: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    if points.shape[0] > max_points:
        stride = max(1, int(math.ceil(points.shape[0] / max_points)))
        points = points[::stride]

    points = points * axis_scale
    ones = np.ones((points.shape[0], 1), dtype=np.float64)
    homogeneous = np.hstack((points, ones))
    camera_points = (transform @ homogeneous.T).T[:, :3]

    depth_mask = camera_points[:, 2] > 0.0
    camera_points = camera_points[depth_mask]
    if camera_points.size == 0:
        return np.empty((0, 2), dtype=np.int32), np.empty((0,), dtype=np.float64)

    projected = (intrinsics @ camera_points.T).T
    projected[:, 0] /= projected[:, 2]
    projected[:, 1] /= projected[:, 2]

    xy = np.rint(projected[:, :2]).astype(np.int32)
    in_bounds = (
        (xy[:, 0] >= 0)
        & (xy[:, 0] < width)
        & (xy[:, 1] >= 0)
        & (xy[:, 1] < height)
    )
    return xy[in_bounds], camera_points[in_bounds, 2]


def depth_colors(depths: np.ndarray) -> np.ndarray:
    if depths.size == 0:
        return np.empty((0, 3), dtype=np.uint8)

    low = float(np.percentile(depths, 5))
    high = float(np.percentile(depths, 95))
    if high <= low:
        high = low + 1.0

    normalized = np.clip((depths - low) / (high - low), 0.0, 1.0)
    gray = (255 - (normalized * 255)).astype(np.uint8).reshape(-1, 1)
    return cv2.applyColorMap(gray, cv2.COLORMAP_TURBO).reshape(-1, 3)


def draw_points(image: np.ndarray, points_2d: np.ndarray, depths: np.ndarray, radius: int) -> None:
    colors = depth_colors(depths)
    for (x, y), color in zip(points_2d, colors):
        cv2.circle(image, (int(x), int(y)), radius, tuple(int(v) for v in color), -1)


def draw_label(image: np.ndarray, lines: list[str]) -> None:
    font = cv2.FONT_HERSHEY_SIMPLEX
    font_scale = 0.48
    thickness = 1
    line_height = 20
    pad = 8
    width = max(cv2.getTextSize(line, font, font_scale, thickness)[0][0] for line in lines)
    height = line_height * len(lines) + pad

    overlay = image.copy()
    cv2.rectangle(overlay, (0, 0), (width + pad * 2, height + pad), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.6, image, 0.4, 0.0, image)

    for row, line in enumerate(lines):
        y = pad + 15 + row * line_height
        cv2.putText(image, line, (pad, y), font, font_scale, (255, 255, 255), thickness, cv2.LINE_AA)


def load_image(path: Path, preview_width: int, preview_height: int) -> np.ndarray:
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"Image is unreadable: {path}")
    if preview_width > 0 and preview_height > 0:
        image = cv2.resize(image, (preview_width, preview_height), interpolation=cv2.INTER_AREA)
    return image


def render_overlay(
    image_file: IndexedFile,
    pcl_file: IndexedFile,
    image_pos: int,
    image_count: int,
    pcl_pos: int,
    pcl_count: int,
    args: argparse.Namespace,
    point_cache: dict[Path, np.ndarray],
) -> np.ndarray:
    image = load_image(image_file.path, args.preview_width, args.preview_height)
    height, width = image.shape[:2]

    intrinsics = camera_intrinsics(width, height, args.fov)
    transform = world_to_camera_transform(args.translation, args.rotation)

    status = "projection ok"
    projected_count = 0
    try:
        points = point_cache.get(pcl_file.path)
        if points is None:
            points = load_points(pcl_file.path)
            point_cache[pcl_file.path] = points
        points_2d, depths = project_points(
            points,
            intrinsics,
            transform,
            width,
            height,
            args.max_points,
            args.axis_scale,
        )
        projected_count = len(points_2d)
        draw_points(image, points_2d, depths, args.point_radius)
        if projected_count == 0:
            status = "no visible projected points"
    except Exception as exc:
        status = f"PCD error: {exc}"

    offset = pcl_file.index - image_file.index
    draw_label(
        image,
        [
            f"Image {image_pos + 1}/{image_count}: {image_file.path.name} (idx {image_file.index})",
            f"PCD list pos {pcl_pos + 1}/{pcl_count}: {pcl_file.path.name} (file idx {pcl_file.index})",
            f"File index offset pcl-image: {offset} | visible points: {projected_count} | {status}",
            "a/d pcl  w/x image  +/- jump  space accept  o save  r reload  q quit",
        ],
    )
    return image


def write_matches(path: Path, matches: dict[str, MatchRecord]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    rows = sorted(matches.values(), key=lambda row: (row.image_index, row.image_file))
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(
            handle,
            fieldnames=[
                "image_index",
                "image_file",
                "pcl_index",
                "pcl_file",
                "offset",
                "image_path",
                "pcl_path",
            ],
        )
        writer.writeheader()
        for row in rows:
            writer.writerow(row.__dict__)


def read_matches(path: Path) -> dict[str, MatchRecord]:
    if not path.exists():
        return {}

    matches: dict[str, MatchRecord] = {}
    with path.open("r", newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            image_path = row["image_path"]
            matches[image_path] = MatchRecord(
                image_index=int(row["image_index"]),
                image_file=row["image_file"],
                pcl_index=int(row["pcl_index"]),
                pcl_file=row["pcl_file"],
                offset=int(row["offset"]),
                image_path=image_path,
                pcl_path=row["pcl_path"],
            )
    return matches


def save_overlay(path: Path, overlay: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), overlay)


def accepted_record(image_file: IndexedFile, pcl_file: IndexedFile) -> MatchRecord:
    return MatchRecord(
        image_index=image_file.index,
        image_file=image_file.path.name,
        pcl_index=pcl_file.index,
        pcl_file=pcl_file.path.name,
        offset=pcl_file.index - image_file.index,
        image_path=str(image_file.path),
        pcl_path=str(pcl_file.path),
    )


def print_summary(images: list[IndexedFile], pcls: list[IndexedFile], output: Path) -> None:
    print(f"Images: {len(images)}")
    print(f"PCDs:   {len(pcls)}")
    print(f"Output: {output}")
    if images:
        print(f"Image index range: {images[0].index}..{images[-1].index}")
    if pcls:
        print(f"PCD index range:   {pcls[0].index}..{pcls[-1].index}")


def parse_args() -> argparse.Namespace:
    root = repo_root()
    parser = argparse.ArgumentParser(
        description="Interactively find and save image-to-point-cloud index matches."
    )
    parser.add_argument("--image-dir", type=Path, default=root / "data" / "imgs")
    parser.add_argument("--pcl-dir", type=Path, default=root / "data" / "pcl")
    parser.add_argument("--output", type=Path, default=root / "data" / "image_pcl_matches.csv")
    parser.add_argument("--preview-dir", type=Path, default=root / "data" / "matched_previews")
    parser.add_argument("--start-image-index", type=int, default=None)
    parser.add_argument("--start-pcl-index", type=int, default=None)
    parser.add_argument("--offset", type=int, default=-1, help="Initial PCD index guess: image_index + offset.")
    parser.add_argument("--jump", type=int, default=10, help="PCD step size for +/- keys.")
    parser.add_argument("--preview-width", type=int, default=720)
    parser.add_argument("--preview-height", type=int, default=480)
    parser.add_argument("--fov", type=float, default=90.0)
    parser.add_argument("--translation", type=str, default="105.941,-0.13,118.285")
    parser.add_argument("--rotation", type=str, default="0,1,0,0,0,-1,1,0,0")
    parser.add_argument(
        "--axis-scale",
        type=str,
        default="1,-1,1",
        help=(
            "Per-axis point-cloud scale applied before projection. "
            "Default flips LiDAR Y to account for Open3D/LiDAR handedness."
        ),
    )
    parser.add_argument("--max-points", type=int, default=60000)
    parser.add_argument("--point-radius", type=int, default=2)
    parser.add_argument("--save-on-accept", action="store_true")
    parser.add_argument("--list", action="store_true", help="Print file counts and exit without opening a window.")
    args = parser.parse_args()

    args.image_dir = args.image_dir.resolve()
    args.pcl_dir = args.pcl_dir.resolve()
    args.output = args.output.resolve()
    args.preview_dir = args.preview_dir.resolve()
    args.translation = parse_vector(args.translation, 3, "--translation")
    args.rotation = parse_vector(args.rotation, 9, "--rotation").reshape(3, 3)
    args.axis_scale = parse_vector(args.axis_scale, 3, "--axis-scale")
    return args


def main() -> int:
    args = parse_args()
    images = collect_indexed_files(args.image_dir, IMAGE_EXTENSIONS)
    pcls = collect_indexed_files(args.pcl_dir, PCD_EXTENSIONS)

    if not images:
        print(f"No indexed images found in {args.image_dir}", file=sys.stderr)
        return 1
    if not pcls:
        print(f"No indexed point clouds found in {args.pcl_dir}", file=sys.stderr)
        return 1

    print_summary(images, pcls, args.output)
    print(f"Point axis scale before projection: {args.axis_scale.tolist()}")
    if args.list:
        return 0

    image_pos = position_for_exact_or_nearest(images, args.start_image_index)
    if args.start_pcl_index is None:
        pcl_pos = nearest_file_position(pcls, images[image_pos].index + args.offset)
    else:
        pcl_pos = position_for_exact_or_nearest(pcls, args.start_pcl_index)

    matches = read_matches(args.output)
    point_cache: dict[Path, np.ndarray] = {}
    cv2.namedWindow("Image to PCD matcher", cv2.WINDOW_NORMAL)

    last_overlay: np.ndarray | None = None
    try:
        while 0 <= image_pos < len(images):
            image_file = images[image_pos]
            pcl_file = pcls[pcl_pos]
            last_overlay = render_overlay(
                image_file,
                pcl_file,
                image_pos,
                len(images),
                pcl_pos,
                len(pcls),
                args,
                point_cache,
            )
            cv2.imshow("Image to PCD matcher", last_overlay)
            key = cv2.waitKeyEx(0)
            key_char = key & 0xFF

            if key_char in (27, ord("q")):
                break
            if key_char == ord("a") or key in LEFT_KEYS:
                pcl_pos = max(0, pcl_pos - 1)
            elif key_char == ord("d") or key in RIGHT_KEYS:
                pcl_pos = min(len(pcls) - 1, pcl_pos + 1)
            elif key_char == ord("-"):
                pcl_pos = max(0, pcl_pos - args.jump)
            elif key_char in (ord("+"), ord("=")):
                pcl_pos = min(len(pcls) - 1, pcl_pos + args.jump)
            elif key_char == ord("w") or key in UP_KEYS:
                image_pos = max(0, image_pos - 1)
                pcl_pos = nearest_file_position(pcls, images[image_pos].index + args.offset)
            elif key_char == ord("x") or key in DOWN_KEYS:
                image_pos = min(len(images) - 1, image_pos + 1)
                pcl_pos = nearest_file_position(pcls, images[image_pos].index + args.offset)
            elif key_char == ord("r"):
                point_cache.pop(pcl_file.path, None)
            elif key_char == ord("o"):
                preview_name = f"preview_image_{image_file.index}_pcl_{pcl_file.index}.jpg"
                save_overlay(args.preview_dir / preview_name, last_overlay)
                print(f"Saved preview: {args.preview_dir / preview_name}")
            elif key_char in (ord(" "), ord("m"), 13, 10):
                record = accepted_record(image_file, pcl_file)
                matches[record.image_path] = record
                write_matches(args.output, matches)
                print(
                    f"Accepted image {record.image_index} -> pcl {record.pcl_index} "
                    f"(offset {record.offset}); wrote {args.output}"
                )
                if args.save_on_accept and last_overlay is not None:
                    preview_name = f"match_image_{record.image_index}_pcl_{record.pcl_index}.jpg"
                    save_overlay(args.preview_dir / preview_name, last_overlay)
                args.offset = record.offset
                image_pos += 1
                if image_pos < len(images):
                    pcl_pos = nearest_file_position(pcls, images[image_pos].index + args.offset)
            else:
                print(f"Ignored key code: {key}")
    finally:
        cv2.destroyAllWindows()

    print(f"Done. Saved {len(matches)} match records to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
