#!/usr/bin/env python3
import argparse
import json
import os
import sys
from pathlib import Path
from typing import Any, Iterable, Optional


ROS_HUMBLE_PYTHON = "/usr/bin/python3"
ROS_HUMBLE_DIST = "/opt/ros/humble/local/lib/python3.10/dist-packages"
ROS_HUMBLE_SITE = "/opt/ros/humble/lib/python3.10/site-packages"


def _ensure_ros_python_runtime() -> None:
    for path in (ROS_HUMBLE_DIST, ROS_HUMBLE_SITE):
        if os.path.isdir(path) and path not in sys.path:
            sys.path.insert(0, path)


def _maybe_reexec_for_ros_python(import_error: Exception) -> None:
    if os.environ.get("SPOTATS_BAG_REEXEC") == "1":
        raise import_error

    current = Path(sys.executable).resolve()
    target = Path(ROS_HUMBLE_PYTHON)
    if not target.exists() or current == target:
        raise import_error

    env = os.environ.copy()
    env["SPOTATS_BAG_REEXEC"] = "1"

    python_paths = [ROS_HUMBLE_DIST, ROS_HUMBLE_SITE]
    existing = env.get("PYTHONPATH", "")
    env["PYTHONPATH"] = ":".join([p for p in python_paths if os.path.isdir(p)] + ([existing] if existing else []))

    os.execve(str(target), [str(target), __file__, *sys.argv[1:]], env)


_ensure_ros_python_runtime()

try:
    import rosbag2_py
    from cv_bridge import CvBridge
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
except ModuleNotFoundError as exc:
    _maybe_reexec_for_ros_python(exc)
    raise


def open_reader(bag_path: str) -> tuple[rosbag2_py.SequentialReader, dict[str, str]]:
    metadata_path = Path(bag_path) / "metadata.yaml"
    metadata_text = metadata_path.read_text(encoding="utf-8") if metadata_path.exists() else ""

    if "compression_mode: FILE" in metadata_text:
        reader = rosbag2_py.SequentialCompressionReader()
    else:
        reader = rosbag2_py.SequentialReader()

    reader.open(
        rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("", ""),
    )
    topic_types = {
        topic.name: topic.type for topic in reader.get_all_topics_and_types()
    }
    return reader, topic_types


def format_message(msg: Any) -> str:
    if hasattr(msg, "pose") and hasattr(msg.pose, "pose"):
        pos = msg.pose.pose.position
        return f"position=({pos.x:.3f}, {pos.y:.3f}, {pos.z:.3f})"

    if hasattr(msg, "linear") and hasattr(msg, "angular"):
        return (
            f"linear=({msg.linear.x:.3f}, {msg.linear.y:.3f}, {msg.linear.z:.3f}), "
            f"angular=({msg.angular.x:.3f}, {msg.angular.y:.3f}, {msg.angular.z:.3f})"
        )

    if hasattr(msg, "name") and hasattr(msg, "position"):
        return f"joints={len(msg.name)}, first_names={list(msg.name[:4])}"

    if hasattr(msg, "data") and isinstance(msg.data, str):
        text = msg.data.strip()
        return text[:240] + ("..." if len(text) > 240 else "")

    if hasattr(msg, "format") and hasattr(msg, "data"):
        return f"compressed_image bytes={len(msg.data)}, format={msg.format}"

    if hasattr(msg, "width") and hasattr(msg, "height"):
        return f"image {msg.width}x{msg.height}, encoding={getattr(msg, 'encoding', 'unknown')}"

    return str(msg)[:240]


def iter_messages(
    bag_path: str,
    selected_topic: Optional[str] = None,
    limit: Optional[int] = None,
) -> Iterable[tuple[str, Any, int]]:
    reader, topic_types = open_reader(bag_path)
    type_cache: dict[str, Any] = {}
    yielded = 0

    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        if selected_topic and topic != selected_topic:
            continue

        msg_type = topic_types.get(topic)
        if msg_type is None:
            continue

        if msg_type not in type_cache:
            type_cache[msg_type] = get_message(msg_type)

        message = deserialize_message(data, type_cache[msg_type])
        yield topic, message, timestamp

        yielded += 1
        if limit is not None and yielded >= limit:
            return


def command_list(bag_path: str) -> None:
    _, topic_types = open_reader(bag_path)
    print("[Topics]")
    for topic, type_name in sorted(topic_types.items()):
        print(f"- {topic}: {type_name}")


def command_preview(bag_path: str, topic: str, limit: int) -> None:
    found = False
    for index, (_, message, timestamp) in enumerate(
        iter_messages(bag_path, selected_topic=topic, limit=limit),
        start=1,
    ):
        found = True
        print(f"[{index}] t={timestamp} {format_message(message)}")

    if not found:
        print(f"토픽을 찾지 못했거나 메시지가 없습니다: {topic}")


def command_export_images(bag_path: str, topic: str, out_dir: str, limit: Optional[int]) -> None:
    import cv2

    bridge = CvBridge()
    output_dir = Path(out_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    exported = 0
    for _, message, timestamp in iter_messages(bag_path, selected_topic=topic, limit=limit):
        if hasattr(message, "format") and hasattr(message, "data"):
            image = bridge.compressed_imgmsg_to_cv2(message)
            ext = ".jpg"
        elif hasattr(message, "encoding") and hasattr(message, "data"):
            image = bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            ext = ".png"
        else:
            raise RuntimeError(f"이미지 토픽이 아닙니다: {topic}")

        out_path = output_dir / f"frame_{exported:06d}_{timestamp}{ext}"
        cv2.imwrite(str(out_path), image)
        exported += 1

    print(f"이미지 {exported}개 저장: {output_dir}")


def command_export_json(bag_path: str, topic: str, out_file: str, limit: Optional[int]) -> None:
    rows = []
    for _, message, timestamp in iter_messages(bag_path, selected_topic=topic, limit=limit):
        rows.append(
            {
                "timestamp": timestamp,
                "summary": format_message(message),
            }
        )

    output_path = Path(out_file)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"JSON 저장 완료: {output_path}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="ROS2 .db3 bag 열람 도구")
    parser.add_argument("bag_path", help="bag 디렉토리 경로")

    subparsers = parser.add_subparsers(dest="command", required=True)

    subparsers.add_parser("list", help="토픽 목록 보기")

    preview = subparsers.add_parser("preview", help="토픽 메시지 요약 보기")
    preview.add_argument("topic", help="예: /odom")
    preview.add_argument("--limit", type=int, default=10, help="출력 개수")

    export_images = subparsers.add_parser("export-images", help="이미지 프레임 저장")
    export_images.add_argument("topic", help="예: /yolo/image_raw")
    export_images.add_argument("out_dir", help="저장 폴더")
    export_images.add_argument("--limit", type=int, default=None, help="저장 개수 제한")

    export_json = subparsers.add_parser("export-json", help="토픽 요약 JSON 저장")
    export_json.add_argument("topic", help="예: /odom")
    export_json.add_argument("out_file", help="예: ./odom_preview.json")
    export_json.add_argument("--limit", type=int, default=None, help="저장 개수 제한")

    return parser


def main() -> None:
    args = build_parser().parse_args()

    if args.command == "list":
        command_list(args.bag_path)
    elif args.command == "preview":
        command_preview(args.bag_path, args.topic, args.limit)
    elif args.command == "export-images":
        command_export_images(args.bag_path, args.topic, args.out_dir, args.limit)
    elif args.command == "export-json":
        command_export_json(args.bag_path, args.topic, args.out_file, args.limit)


if __name__ == "__main__":
    main()