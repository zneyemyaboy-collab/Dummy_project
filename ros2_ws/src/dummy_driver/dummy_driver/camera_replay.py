"""ROS 2 Humble offline dual-camera JSONL replay node.

Reads ONLY local JSONL replay files (no network, USB, or live hardware access)
and publishes exclusively under the ``/dummy_replay`` namespace:
- ``/dummy_replay/cam_top/image_raw/compressed`` (``sensor_msgs/CompressedImage``)
- ``/dummy_replay/cam_wrist/image_raw/compressed`` (``sensor_msgs/CompressedImage``)
- ``/dummy_replay/camera_pairs`` (``std_msgs/String`` JSON)

Timing guarantees:
- Replay pacing scales original relative ``received_ns`` intervals by ``speed``.
- ROS message timestamps are anchored to the current ROS clock at replay start
  and preserve exact original inter-frame time differences regardless of ``speed``.
- Pairing is software nearest-neighbor matching on host ``received_ns`` and is
  explicitly labeled as offline replay (not hardware-synchronized live capture).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import time
from typing import Optional

from builtin_interfaces.msg import Time
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from dummy_driver.camera_pair import (
    BadFrameError,
    CAMERA_TOP,
    CAMERA_WRIST,
    CameraFrame,
    CameraPair,
    DEFAULT_MAX_SKEW_MS,
    DualCameraPairer,
    parse_frame_line,
)

TOPIC_CAM_TOP = "/dummy_replay/cam_top/image_raw/compressed"
TOPIC_CAM_WRIST = "/dummy_replay/cam_wrist/image_raw/compressed"
TOPIC_CAMERA_PAIRS = "/dummy_replay/camera_pairs"

FRAME_ID_BY_CAMERA = {
    CAMERA_TOP: "dummy_replay_cam_top_optical_frame",
    CAMERA_WRIST: "dummy_replay_cam_wrist_optical_frame",
}

DEFAULT_REPLAY_SPEED = 1.0
DEFAULT_STARTUP_DELAY_SEC = 1.0
_SHUTDOWN_FLUSH_SEC = 0.2
_SLEEP_SLICE_SEC = 0.02
_NS_PER_SEC = 1_000_000_000


def validate_local_replay_file(file_param: str) -> Path:
    """Validate that ``file_param`` points to an existing local regular file."""
    if not isinstance(file_param, str) or not file_param.strip():
        raise FileNotFoundError(
            "Parameter 'file' is required and must point to a local JSONL replay file."
        )
    raw = file_param.strip()
    if "://" in raw or raw.startswith(("/dev/", "\\\\.\\")):
        raise ValueError(
            f"Offline replay only accepts local regular files, refusing non-file source: {raw!r}"
        )
    path = Path(raw).expanduser()
    if not path.exists():
        raise FileNotFoundError(f"Replay file does not exist: {path}")
    if not path.is_file():
        raise FileNotFoundError(f"Replay path is not a regular file: {path}")
    return path


def compute_replay_ros_stamp_ns(
    ros_base_ns: int,
    orig_base_ns: int,
    frame_received_ns: int,
) -> int:
    """Construct ROS timestamp anchored at ``ros_base_ns`` preserving exact real deltas."""
    stamp_ns = ros_base_ns + (frame_received_ns - orig_base_ns)
    return max(0, int(stamp_ns))


def ns_to_ros_time_msg(stamp_ns: int) -> Time:
    """Convert integer nanoseconds into ``builtin_interfaces.msg.Time``."""
    clamped = max(0, int(stamp_ns))
    sec, nanosec = divmod(clamped, _NS_PER_SEC)
    return Time(sec=sec, nanosec=nanosec)


class CameraReplayNode(Node):
    """Offline dual-camera replay node publishing under ``/dummy_replay``."""

    def __init__(self) -> None:
        super().__init__("camera_replay")
        try:
            self._init_node()
        except Exception:
            self.destroy_node()
            raise

    def _init_node(self) -> None:
        self.declare_parameter("file", "")
        self.declare_parameter("speed", DEFAULT_REPLAY_SPEED)
        self.declare_parameter("max_skew_ms", DEFAULT_MAX_SKEW_MS)
        self.declare_parameter("startup_delay_sec", DEFAULT_STARTUP_DELAY_SEC)

        file_param = str(self.get_parameter("file").value)
        self._replay_path = validate_local_replay_file(file_param)

        raw_speed = self.get_parameter("speed").value
        if isinstance(raw_speed, bool) or not isinstance(raw_speed, (int, float)):
            raise ValueError(f"Parameter 'speed' must be a positive number, got {raw_speed!r}")
        self._speed = float(raw_speed)
        if not math.isfinite(self._speed) or self._speed <= 0.0:
            raise ValueError(f"Parameter 'speed' must be finite and > 0, got {raw_speed!r}")

        raw_skew = self.get_parameter("max_skew_ms").value
        if isinstance(raw_skew, bool) or not isinstance(raw_skew, (int, float)):
            raise ValueError(
                f"Parameter 'max_skew_ms' must be a non-negative number, got {raw_skew!r}"
            )
        self._max_skew_ms = float(raw_skew)
        if not math.isfinite(self._max_skew_ms) or self._max_skew_ms < 0.0:
            raise ValueError(
                f"Parameter 'max_skew_ms' must be finite and >= 0, got {raw_skew!r}"
            )

        raw_delay = self.get_parameter("startup_delay_sec").value
        if isinstance(raw_delay, bool) or not isinstance(raw_delay, (int, float)):
            raise ValueError(
                f"Parameter 'startup_delay_sec' must be a non-negative number, got {raw_delay!r}"
            )
        self._startup_delay_sec = float(raw_delay)
        if not math.isfinite(self._startup_delay_sec) or self._startup_delay_sec < 0.0:
            raise ValueError(
                f"Parameter 'startup_delay_sec' must be finite and >= 0, got {raw_delay!r}"
            )

        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        pairs_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
        )

        self._image_pubs = {
            CAMERA_TOP: self.create_publisher(CompressedImage, TOPIC_CAM_TOP, image_qos),
            CAMERA_WRIST: self.create_publisher(CompressedImage, TOPIC_CAM_WRIST, image_qos),
        }
        self._pairs_pub = self.create_publisher(String, TOPIC_CAMERA_PAIRS, pairs_qos)
        self._pairer = DualCameraPairer(max_skew_ms=self._max_skew_ms)

    def _sleep_interruptible(self, duration_sec: float) -> bool:
        """Sleep up to ``duration_sec`` while pumping callbacks and checking ``rclpy.ok()``."""
        if duration_sec <= 0.0:
            return rclpy.ok()
        deadline = time.monotonic() + duration_sec
        while rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return True
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(min(_SLEEP_SLICE_SEC, remaining))
        return False

    def _wait_until_monotonic(self, target_monotonic: float) -> bool:
        return self._sleep_interruptible(target_monotonic - time.monotonic())

    def _publish_frame(
        self,
        frame: CameraFrame,
        ros_base_ns: int,
        orig_base_ns: int,
    ) -> int:
        stamp_ns = compute_replay_ros_stamp_ns(ros_base_ns, orig_base_ns, frame.received_ns)
        msg = CompressedImage()
        msg.header.stamp = ns_to_ros_time_msg(stamp_ns)
        msg.header.frame_id = FRAME_ID_BY_CAMERA[frame.name]
        msg.format = "jpeg"
        msg.data = frame.jpeg_bytes
        self._image_pubs[frame.name].publish(msg)
        return stamp_ns

    def _publish_pair(
        self,
        pair: CameraPair,
        ros_base_ns: int,
        orig_base_ns: int,
    ) -> None:
        ros_stamp_top_ns = compute_replay_ros_stamp_ns(
            ros_base_ns, orig_base_ns, pair.cam_top.received_ns
        )
        ros_stamp_wrist_ns = compute_replay_ros_stamp_ns(
            ros_base_ns, orig_base_ns, pair.cam_wrist.received_ns
        )
        ros_stamp_pair_ns = max(ros_stamp_top_ns, ros_stamp_wrist_ns)

        payload = pair.to_metadata_dict(stats=self._pairer.get_stats().to_dict())
        payload.update(
            {
                "replay": True,
                "source": "offline_jsonl_replay",
                "replay_file": self._replay_path.name,
                "replay_speed": self._speed,
                "ros_stamp_top_ns": ros_stamp_top_ns,
                "ros_stamp_wrist_ns": ros_stamp_wrist_ns,
                "ros_stamp_pair_ns": ros_stamp_pair_ns,
                "ros_skew_ns": abs(ros_stamp_top_ns - ros_stamp_wrist_ns),
                "ros_signed_skew_ns": ros_stamp_top_ns - ros_stamp_wrist_ns,
            }
        )
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"), sort_keys=True)
        self._pairs_pub.publish(msg)

    def run_replay(self) -> None:
        """Execute offline replay from local JSONL file once."""
        self.get_logger().info(
            f"Starting offline camera replay (NOT live hardware): "
            f"file={self._replay_path}, speed={self._speed}, "
            f"max_skew_ms={self._max_skew_ms}, startup_delay_sec={self._startup_delay_sec}"
        )

        if self._startup_delay_sec > 0.0:
            self.get_logger().info(
                f"Waiting {self._startup_delay_sec:.2f}s for ROS 2 subscriber discovery..."
            )
            if not self._sleep_interruptible(self._startup_delay_sec):
                return

        self.get_logger().info(
            "Subscriber discovery complete: "
            f"cam_top={self._image_pubs[CAMERA_TOP].get_subscription_count()}, "
            f"cam_wrist={self._image_pubs[CAMERA_WRIST].get_subscription_count()}, "
            f"camera_pairs={self._pairs_pub.get_subscription_count()}"
        )

        orig_base_ns: Optional[int] = None
        ros_base_ns: Optional[int] = None
        wall_base: Optional[float] = None
        published_frames = 0

        with self._replay_path.open("r", encoding="utf-8") as handle:
            for line_no, raw_line in enumerate(handle, start=1):
                if not rclpy.ok():
                    break
                if not raw_line.strip():
                    continue

                try:
                    frame = parse_frame_line(raw_line)
                except BadFrameError as exc:
                    self._pairer.push_line(raw_line)
                    self.get_logger().warning(
                        f"Rejected bad frame at line {line_no} ({exc.reason}): {exc}"
                    )
                    continue

                accepted_before = self._pairer.get_stats().accepted_frames
                pairs = self._pairer.push_frame(frame)
                accepted_after = self._pairer.get_stats().accepted_frames
                if accepted_after == accepted_before:
                    self.get_logger().warning(
                        f"Skipped duplicate or out-of-order frame at line {line_no}: "
                        f"camera={frame.name}, seq={frame.seq}, received_ns={frame.received_ns}"
                    )
                    continue

                if orig_base_ns is None:
                    orig_base_ns = frame.received_ns
                    ros_base_ns = self.get_clock().now().nanoseconds
                    wall_base = time.monotonic()

                assert ros_base_ns is not None and wall_base is not None
                orig_delta_ns = frame.received_ns - orig_base_ns
                if orig_delta_ns > 0:
                    target_wall = wall_base + (orig_delta_ns / _NS_PER_SEC) / self._speed
                    if not self._wait_until_monotonic(target_wall):
                        break

                self._publish_frame(frame, ros_base_ns, orig_base_ns)
                published_frames += 1

                for pair in pairs:
                    self._publish_pair(pair, ros_base_ns, orig_base_ns)

                rclpy.spin_once(self, timeout_sec=0.0)

        if rclpy.ok():
            tail_pairs = self._pairer.flush()
            if orig_base_ns is not None and ros_base_ns is not None:
                for pair in tail_pairs:
                    self._publish_pair(pair, ros_base_ns, orig_base_ns)

            stats = self._pairer.get_stats()
            if published_frames == 0:
                self.get_logger().warning(
                    f"Replay finished with 0 valid frames published (stats={stats.to_dict()})."
                )
            else:
                self.get_logger().info(
                    f"Replay finished: published_frames={published_frames}, "
                    f"paired={stats.paired_count}, "
                    f"expired_dropped={stats.expired_dropped}, "
                    f"duplicate_dropped={stats.duplicate_dropped}, "
                    f"bad_data_dropped={stats.bad_data_dropped}"
                )
            self._sleep_interruptible(_SHUTDOWN_FLUSH_SEC)


def main(args: Optional[list[str]] = None) -> int:
    rclpy.init(args=args)
    node: Optional[CameraReplayNode] = None
    try:
        node = CameraReplayNode()
        node.run_replay()
        return 0
    except (FileNotFoundError, ValueError) as exc:
        logger = rclpy.logging.get_logger("camera_replay")
        logger.error(f"Refusing to start camera_replay: {exc}")
        return 2
    except KeyboardInterrupt:
        return 0
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
