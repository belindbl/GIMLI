"""
Improved live camera/LiDAR overlay for GIMLI.

This is a standalone rewrite of Python/CustomScripts/GIMLI/RTDP11.py for safer
experimentation. It keeps the original script untouched.

Major differences:
  - Camera and LiDAR frames are paired by receive timestamp before processing.
  - Projection, clustering, tracking, and distance/bearing tags use the same LiDAR frame.
  - Point-cloud handedness correction is explicit via --axis-scale.
  - Sensor ports are read from the simulator sensor list unless overridden.
  - Tracks use one-to-one greedy association with stale-track pruning.
  - YOLO is optional and synchronous, so it cannot draw stale detections on a new frame.
"""

from __future__ import annotations

import argparse
import json
import math
import queue
import struct
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
from sklearn.cluster import DBSCAN

import ALSLib.ALSClient as ALSClient
import ALSLib.ALSHelperFunctionLibrary as ALSFunc
import ALSLib.TCPClient as TCPClient


HOST = "127.0.0.1"
CAMERA_PATH = "Sensors.[0]"
LIDAR_PATH = "Sensors.[1]"


@dataclass
class SensorEndpoint:
    host: str
    port: int
    path: str


@dataclass
class CameraFrame:
    sequence: int
    received_at: float
    data: bytes


@dataclass
class LidarFrame:
    sequence: int
    received_at: float
    data: bytes


@dataclass
class PairedFrame:
    camera: CameraFrame
    lidar: LidarFrame
    skew_seconds: float


@dataclass
class Track:
    track_id: int
    centroid: np.ndarray
    age: int = 0
    misses: int = 0
    last_seen: float = field(default_factory=time.time)


class CentroidTracker:
    def __init__(self, max_match_distance: float, max_misses: int) -> None:
        self.max_match_distance = max_match_distance
        self.max_misses = max_misses
        self.next_track_id = 0
        self.tracks: dict[int, Track] = {}

    def update(self, detections: list[np.ndarray]) -> dict[int, int]:
        assignments: dict[int, int] = {}
        unmatched_detections = set(range(len(detections)))
        unmatched_tracks = set(self.tracks.keys())

        candidates: list[tuple[float, int, int]] = []
        for detection_index, detection in enumerate(detections):
            for track_id, track in self.tracks.items():
                distance = float(np.linalg.norm(detection - track.centroid))
                if distance <= self.max_match_distance:
                    candidates.append((distance, detection_index, track_id))

        for _, detection_index, track_id in sorted(candidates, key=lambda item: item[0]):
            if detection_index not in unmatched_detections or track_id not in unmatched_tracks:
                continue
            track = self.tracks[track_id]
            track.centroid = detections[detection_index]
            track.age += 1
            track.misses = 0
            track.last_seen = time.time()
            assignments[detection_index] = track_id
            unmatched_detections.remove(detection_index)
            unmatched_tracks.remove(track_id)

        for track_id in unmatched_tracks:
            self.tracks[track_id].misses += 1

        for detection_index in sorted(unmatched_detections):
            track_id = self.next_track_id
            self.next_track_id += 1
            self.tracks[track_id] = Track(track_id=track_id, centroid=detections[detection_index])
            assignments[detection_index] = track_id

        stale_ids = [
            track_id
            for track_id, track in self.tracks.items()
            if track.misses > self.max_misses
        ]
        for track_id in stale_ids:
            del self.tracks[track_id]

        return assignments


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


def camera_intrinsics(width: int, height: int, fov_degrees: float) -> np.ndarray:
    focal_length = width / (2.0 * math.tan(math.radians(fov_degrees) / 2.0))
    return np.array(
        [
            [focal_length, 0.0, width / 2.0],
            [0.0, focal_length, height / 2.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def world_to_camera_transform(translation: np.ndarray, rotation: np.ndarray) -> np.ndarray:
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = rotation
    transform[:3, 3] = -rotation @ translation
    return transform


def decode_camera_image(frame: CameraFrame, width: int, height: int) -> np.ndarray:
    image, _, _, _ = ALSFunc.ReadImage_Stream(frame.data, 0)
    if len(image.shape) == 2:
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
    elif image.shape[2] == 4:
        image = cv2.cvtColor(image, cv2.COLOR_RGBA2BGR)
    if image.shape[1] != width or image.shape[0] != height:
        image = cv2.resize(image, (width, height), interpolation=cv2.INTER_LINEAR)
    return image


def decode_lidar_points(frame: LidarFrame, axis_scale: np.ndarray) -> np.ndarray:
    header_format = "<fffffffffff"
    header_size = struct.calcsize(header_format)
    if len(frame.data) < header_size:
        raise ValueError("LiDAR frame is shorter than expected header")

    point_data = frame.data[header_size:]
    point_array = np.frombuffer(point_data, dtype=np.float32)
    if point_array.size % 4 != 0:
        point_array = point_array[: point_array.size - (point_array.size % 4)]
    point_array = point_array.reshape((-1, 4))
    return point_array[:, :3].astype(np.float64, copy=False) * axis_scale


def project_points(
    points: np.ndarray,
    intrinsics: np.ndarray,
    transform: np.ndarray,
    width: int,
    height: int,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    if points.size == 0:
        empty_xy = np.empty((0, 2), dtype=np.int32)
        empty_mask = np.empty((0,), dtype=bool)
        empty_depth = np.empty((0,), dtype=np.float64)
        return empty_xy, empty_mask, empty_depth

    homogeneous = np.hstack((points, np.ones((points.shape[0], 1), dtype=np.float64)))
    camera_points = (transform @ homogeneous.T).T[:, :3]
    depth_mask = camera_points[:, 2] > 0.0

    projected = np.full((points.shape[0], 2), -1, dtype=np.int32)
    depths = np.full((points.shape[0],), np.nan, dtype=np.float64)
    if not np.any(depth_mask):
        return projected, np.zeros((points.shape[0],), dtype=bool), depths

    visible_camera_points = camera_points[depth_mask]
    visible_projection = (intrinsics @ visible_camera_points.T).T
    visible_projection[:, 0] /= visible_projection[:, 2]
    visible_projection[:, 1] /= visible_projection[:, 2]

    xy = np.rint(visible_projection[:, :2]).astype(np.int32)
    in_bounds_visible = (
        (xy[:, 0] >= 0)
        & (xy[:, 0] < width)
        & (xy[:, 1] >= 0)
        & (xy[:, 1] < height)
    )

    source_indices = np.where(depth_mask)[0]
    in_bounds_indices = source_indices[in_bounds_visible]
    projected[in_bounds_indices] = xy[in_bounds_visible]
    depths[in_bounds_indices] = visible_camera_points[in_bounds_visible, 2]

    in_image_mask = np.zeros((points.shape[0],), dtype=bool)
    in_image_mask[in_bounds_indices] = True
    return projected, in_image_mask, depths


def filter_ego_points(points: np.ndarray, min_coords: np.ndarray, max_coords: np.ndarray) -> np.ndarray:
    inside = (
        (points[:, 0] >= min_coords[0])
        & (points[:, 0] <= max_coords[0])
        & (points[:, 1] >= min_coords[1])
        & (points[:, 1] <= max_coords[1])
        & (points[:, 2] >= min_coords[2])
        & (points[:, 2] <= max_coords[2])
    )
    return ~inside


def cluster_visible_points(
    points: np.ndarray,
    valid_mask: np.ndarray,
    eps: float,
    min_samples: int,
) -> tuple[np.ndarray, list[np.ndarray], list[int]]:
    labels = np.full((points.shape[0],), -1, dtype=np.int32)
    visible_indices = np.where(valid_mask)[0]
    if visible_indices.size < min_samples:
        return labels, [], []

    visible_points = points[visible_indices]
    visible_labels = DBSCAN(eps=eps, min_samples=min_samples).fit_predict(visible_points)
    labels[visible_indices] = visible_labels

    centroids: list[np.ndarray] = []
    cluster_labels: list[int] = []
    for cluster_label in sorted(set(int(label) for label in visible_labels if label != -1)):
        cluster_indices = visible_indices[visible_labels == cluster_label]
        centroids.append(points[cluster_indices].mean(axis=0))
        cluster_labels.append(cluster_label)
    return labels, centroids, cluster_labels


def track_colors(track_id: int) -> tuple[int, int, int]:
    palette = [
        (0, 0, 255),
        (0, 255, 0),
        (255, 0, 0),
        (0, 255, 255),
        (255, 0, 255),
        (255, 255, 0),
        (80, 180, 255),
        (180, 80, 255),
        (255, 180, 80),
    ]
    if track_id < len(palette):
        return palette[track_id]
    rng = np.random.default_rng(track_id)
    return tuple(int(value) for value in rng.integers(40, 255, size=3))


def draw_cluster_points(
    image: np.ndarray,
    projected: np.ndarray,
    valid_mask: np.ndarray,
    labels: np.ndarray,
    cluster_to_track: dict[int, int],
    point_radius: int,
) -> None:
    valid_indices = np.where(valid_mask)[0]
    for index in valid_indices:
        label = int(labels[index])
        if label == -1:
            color = (80, 80, 80)
        else:
            color = track_colors(cluster_to_track.get(label, label))
        x, y = projected[index]
        cv2.circle(image, (int(x), int(y)), point_radius, color, -1)


def project_centroid(centroid: np.ndarray, intrinsics: np.ndarray, transform: np.ndarray) -> tuple[int, int] | None:
    centroid_h = np.append(centroid, 1.0)
    camera_point = transform @ centroid_h
    if camera_point[2] <= 0.0:
        return None
    projected = intrinsics @ camera_point[:3]
    x = int(round(projected[0] / projected[2]))
    y = int(round(projected[1] / projected[2]))
    return x, y


def draw_tags(
    image: np.ndarray,
    centroids: list[np.ndarray],
    cluster_labels: list[int],
    cluster_to_track: dict[int, int],
    origin: np.ndarray,
    intrinsics: np.ndarray,
    transform: np.ndarray,
) -> None:
    for centroid, cluster_label in zip(centroids, cluster_labels):
        position = project_centroid(centroid, intrinsics, transform)
        if position is None:
            continue

        relative = centroid - origin
        distance_m = float(np.linalg.norm(relative[:2]) * 0.01)
        bearing_deg = float(np.degrees(np.arctan2(relative[1], relative[0])))
        track_id = cluster_to_track.get(cluster_label, cluster_label)
        text = f"ID {track_id}  {distance_m:.1f}m  {bearing_deg:+.1f} deg"

        x, y = position
        if not (0 <= x < image.shape[1] and 0 <= y < image.shape[0]):
            continue

        color = track_colors(track_id)
        cv2.circle(image, (x, y), 5, color, -1)
        text_pos = (max(4, x + 8), max(18, y - 12))
        cv2.putText(image, text, text_pos, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(image, text, text_pos, cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)


def draw_status(image: np.ndarray, lines: list[str]) -> None:
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = 0.45
    thickness = 1
    line_height = 19
    pad = 7
    width = max(cv2.getTextSize(line, font, scale, thickness)[0][0] for line in lines)
    height = pad * 2 + line_height * len(lines)
    overlay = image.copy()
    cv2.rectangle(overlay, (0, 0), (width + pad * 2, height), (0, 0, 0), -1)
    cv2.addWeighted(overlay, 0.58, image, 0.42, 0.0, image)
    for row, line in enumerate(lines):
        cv2.putText(
            image,
            line,
            (pad, pad + 14 + row * line_height),
            font,
            scale,
            (255, 255, 255),
            thickness,
            cv2.LINE_AA,
        )


def put_latest_bounded(target_queue: queue.Queue, item: object) -> None:
    while True:
        try:
            target_queue.put_nowait(item)
            return
        except queue.Full:
            try:
                target_queue.get_nowait()
            except queue.Empty:
                return


def sensor_reader(
    endpoint: SensorEndpoint,
    frame_type: type[CameraFrame] | type[LidarFrame],
    output_queue: queue.Queue,
    stop_event: threading.Event,
    read_timeout: int,
) -> None:
    client = ALSLib.TCPClient.TCPClient(endpoint.host, endpoint.port, read_timeout)
    client.connect(read_timeout)
    sequence = 0
    while not stop_event.is_set():
        try:
            data = client.read()
            if data:
                put_latest_bounded(output_queue, frame_type(sequence, time.time(), data))
                sequence += 1
        except Exception as exc:
            print(f"{endpoint.path} read error: {exc}", flush=True)
            time.sleep(0.1)


def pair_frames(
    camera_queue: queue.Queue,
    lidar_queue: queue.Queue,
    paired_queue: queue.Queue,
    stop_event: threading.Event,
    max_skew_seconds: float,
) -> None:
    camera_buffer: list[CameraFrame] = []
    lidar_buffer: list[LidarFrame] = []

    while not stop_event.is_set():
        try:
            while True:
                camera_buffer.append(camera_queue.get_nowait())
        except queue.Empty:
            pass
        try:
            while True:
                lidar_buffer.append(lidar_queue.get_nowait())
        except queue.Empty:
            pass

        camera_buffer = camera_buffer[-20:]
        lidar_buffer = lidar_buffer[-20:]

        if not camera_buffer or not lidar_buffer:
            time.sleep(0.005)
            continue

        camera = camera_buffer[-1]
        best_lidar = min(lidar_buffer, key=lambda item: abs(item.received_at - camera.received_at))
        skew = abs(best_lidar.received_at - camera.received_at)
        if skew <= max_skew_seconds:
            put_latest_bounded(paired_queue, PairedFrame(camera, best_lidar, skew))
            camera_buffer = [item for item in camera_buffer if item.sequence > camera.sequence]
            lidar_buffer = [item for item in lidar_buffer if item.sequence > best_lidar.sequence]
        else:
            oldest_time = min(camera_buffer[0].received_at, lidar_buffer[0].received_at)
            camera_buffer = [item for item in camera_buffer if item.received_at > oldest_time]
            lidar_buffer = [item for item in lidar_buffer if item.received_at > oldest_time]
            time.sleep(0.005)


def load_yolo_model(enabled: bool, weights: str | None):
    if not enabled:
        return None
    if not weights:
        raise ValueError("--enable-yolo requires --yolo-weights")

    import torch

    model = torch.hub.load("ultralytics/yolov5", "custom", path=weights, force_reload=False, source="github")
    model.conf = 0.4
    model.iou = 0.5
    if torch.cuda.is_available():
        model = model.to("cuda")
    return model


def apply_yolo_overlay(image: np.ndarray, model) -> np.ndarray:
    if model is None:
        return image
    results = model(image)
    rendered = results.render()[0]
    if rendered.shape[2] == 3:
        return cv2.cvtColor(rendered, cv2.COLOR_RGB2BGR)
    return rendered


def process_pairs(args: argparse.Namespace, paired_queue: queue.Queue, stop_event: threading.Event) -> None:
    intrinsics = camera_intrinsics(args.image_width, args.image_height, args.fov)
    transform = world_to_camera_transform(args.translation, args.rotation)
    tracker = CentroidTracker(args.track_distance, args.max_track_misses)
    yolo_model = load_yolo_model(args.enable_yolo, args.yolo_weights)
    ego_min = args.ego_min
    ego_max = args.ego_max
    origin = args.origin

    last_report = time.time()
    processed_count = 0

    cv2.namedWindow("RTDP11 Improved", cv2.WINDOW_NORMAL)
    while not stop_event.is_set():
        try:
            pair = paired_queue.get(timeout=0.1)
        except queue.Empty:
            continue

        try:
            image = decode_camera_image(pair.camera, args.image_width, args.image_height)
            image = apply_yolo_overlay(image, yolo_model)
            points = decode_lidar_points(pair.lidar, args.axis_scale)

            projected, in_image_mask, depths = project_points(
                points,
                intrinsics,
                transform,
                args.image_width,
                args.image_height,
            )
            ego_mask = filter_ego_points(points, ego_min, ego_max)
            valid_mask = in_image_mask & ego_mask

            labels, centroids, cluster_labels = cluster_visible_points(
                points,
                valid_mask,
                args.dbscan_eps,
                args.dbscan_min_samples,
            )
            detection_to_track = tracker.update(centroids)
            cluster_to_track = {
                cluster_label: detection_to_track[detection_index]
                for detection_index, cluster_label in enumerate(cluster_labels)
                if detection_index in detection_to_track
            }

            draw_cluster_points(image, projected, valid_mask, labels, cluster_to_track, args.point_radius)
            draw_tags(image, centroids, cluster_labels, cluster_to_track, origin, intrinsics, transform)

            processed_count += 1
            now = time.time()
            fps = processed_count / max(0.001, now - last_report)
            if now - last_report >= 2.0:
                processed_count = 0
                last_report = now

            draw_status(
                image,
                [
                    f"cam #{pair.camera.sequence} lidar #{pair.lidar.sequence} skew {pair.skew_seconds * 1000:.1f} ms",
                    f"points {points.shape[0]} visible {int(valid_mask.sum())} clusters {len(centroids)} tracks {len(tracker.tracks)}",
                    f"fps window {fps:.1f} axis-scale {args.axis_scale.tolist()}",
                    "q/esc quit",
                ],
            )

            cv2.imshow("RTDP11 Improved", image)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                stop_event.set()
        except Exception as exc:
            print(f"processing error: {exc}", flush=True)

    cv2.destroyAllWindows()


def find_endpoint(sensor_list: dict, sensor_path: str) -> SensorEndpoint:
    for sensor in sensor_list.get("sensors", []):
        if sensor.get("path") == sensor_path:
            return SensorEndpoint(
                host=sensor["sensor_ip"],
                port=int(sensor["sensor_port"]),
                path=sensor_path,
            )
    raise ValueError(f"Could not find sensor path {sensor_path}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Improved synchronized RTDP11 camera/LiDAR overlay.")
    parser.add_argument("--host", default=HOST)
    parser.add_argument("--scenario", default="Aboat")
    parser.add_argument("--camera-path", default=CAMERA_PATH)
    parser.add_argument("--lidar-path", default=LIDAR_PATH)
    parser.add_argument("--camera-port", type=int, default=None)
    parser.add_argument("--lidar-port", type=int, default=None)
    parser.add_argument("--image-width", type=int, default=720)
    parser.add_argument("--image-height", type=int, default=480)
    parser.add_argument("--fov", type=float, default=90.0)
    parser.add_argument("--translation", default="105.941,-0.13,118.285")
    parser.add_argument("--rotation", default="0,1,0,0,0,-1,1,0,0")
    parser.add_argument("--axis-scale", default="1,-1,1")
    parser.add_argument("--origin", default="153.5,0,241.5")
    parser.add_argument("--ego-min", default="-206,-159,162")
    parser.add_argument("--ego-max", default="513,159,321")
    parser.add_argument("--dbscan-eps", type=float, default=250.0)
    parser.add_argument("--dbscan-min-samples", type=int, default=4)
    parser.add_argument("--track-distance", type=float, default=600.0)
    parser.add_argument("--max-track-misses", type=int, default=5)
    parser.add_argument("--max-skew-ms", type=float, default=80.0)
    parser.add_argument("--queue-size", type=int, default=8)
    parser.add_argument("--read-timeout", type=int, default=5)
    parser.add_argument("--point-radius", type=int, default=2)
    parser.add_argument("--enable-yolo", action="store_true")
    parser.add_argument("--yolo-weights", default=None)
    args = parser.parse_args()

    args.translation = parse_vector(args.translation, 3, "--translation")
    args.rotation = parse_vector(args.rotation, 9, "--rotation").reshape(3, 3)
    args.axis_scale = parse_vector(args.axis_scale, 3, "--axis-scale")
    args.origin = parse_vector(args.origin, 3, "--origin")
    args.ego_min = parse_vector(args.ego_min, 3, "--ego-min")
    args.ego_max = parse_vector(args.ego_max, 3, "--ego-max")
    args.max_skew_seconds = args.max_skew_ms / 1000.0
    return args


def main() -> int:
    args = parse_args()
    stop_event = threading.Event()

    control_client = ALSLib.ALSClient.Client((args.host, 9000), lambda message: None)
    control_client.connect()
    control_client.request_load_scenario(args.scenario)
    time.sleep(1.0)

    sensor_list = json.loads(control_client.get_sensor_list())
    camera_endpoint = find_endpoint(sensor_list, args.camera_path)
    lidar_endpoint = find_endpoint(sensor_list, args.lidar_path)
    if args.camera_port is not None:
        camera_endpoint.port = args.camera_port
    if args.lidar_port is not None:
        lidar_endpoint.port = args.lidar_port

    print(f"Camera: {camera_endpoint.host}:{camera_endpoint.port} ({camera_endpoint.path})")
    print(f"LiDAR:  {lidar_endpoint.host}:{lidar_endpoint.port} ({lidar_endpoint.path})")
    print(f"Max pairing skew: {args.max_skew_ms:.1f} ms")
    print(f"Axis scale: {args.axis_scale.tolist()}")

    camera_queue: queue.Queue[CameraFrame] = queue.Queue(maxsize=args.queue_size)
    lidar_queue: queue.Queue[LidarFrame] = queue.Queue(maxsize=args.queue_size)
    paired_queue: queue.Queue[PairedFrame] = queue.Queue(maxsize=2)

    threads = [
        threading.Thread(
            target=sensor_reader,
            args=(camera_endpoint, CameraFrame, camera_queue, stop_event, args.read_timeout),
            daemon=True,
        ),
        threading.Thread(
            target=sensor_reader,
            args=(lidar_endpoint, LidarFrame, lidar_queue, stop_event, args.read_timeout),
            daemon=True,
        ),
        threading.Thread(
            target=pair_frames,
            args=(camera_queue, lidar_queue, paired_queue, stop_event, args.max_skew_seconds),
            daemon=True,
        ),
    ]
    for thread in threads:
        thread.start()

    try:
        process_pairs(args, paired_queue, stop_event)
    except KeyboardInterrupt:
        stop_event.set()

    stop_event.set()
    for thread in threads:
        thread.join(timeout=2.0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
