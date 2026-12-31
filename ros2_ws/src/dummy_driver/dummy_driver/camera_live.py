"""ROS 2 Humble read-only live dual-camera + joint sync receiver node.

Reads JSON lines or bounded JPEG blocks from stdin sent by an external host over
SSH (all ``received_ns`` from the same host's ``perf_counter_ns``) and
publishes exclusively under ``/dummy_observe``:
- ``/dummy_observe/cam_top/image_raw/compressed`` (``sensor_msgs/CompressedImage``)
- ``/dummy_observe/cam_wrist/image_raw/compressed`` (``sensor_msgs/CompressedImage``)
- ``/dummy_observe/camera_pairs`` (``std_msgs/String`` JSON)

Safety guarantees:
- Read-only observation only: NEVER publishes ``/joint_states`` and NEVER
  accepts motion, trajectory, or gripper commands.
- Never writes images to disk and never logs raw image payloads or sensitive data.
- Routes all ``rclpy`` logging strictly to ``stderr``.
"""

from __future__ import annotations

import array
import io
import json
import math
import os
import queue
import sys
import threading
import time
from typing import Any, Optional, TextIO

from builtin_interfaces.msg import Time
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

if __package__:
    from . import live_wire
    from .camera_pair import (
        CAMERA_TOP,
        CAMERA_WRIST,
        CameraFrame,
        DEFAULT_MAX_BUFFER_SIZE,
        DEFAULT_MAX_SKEW_MS,
    )
    from .fusion import (
        CameraJointFuser,
        DEFAULT_MAX_JOINT_BUFFER_SIZE,
        DEFAULT_MAX_JOINT_GAP_MS,
        DEFAULT_MAX_JOINT_LATENCY_MS,
        DEFAULT_MAX_PENDING_PAIRS,
        DEFAULT_MAX_TRANSPORT_LATENCY_MS,
        DEFAULT_PENDING_PAIR_TIMEOUT_MS,
        FusedCameraPair,
        PAIR_BASIS_SENT,
        RelativeRosClockMapper,
        VALID_PAIR_BASES,
        ns_to_ros_sec_nanosec,
    )
    from .relay_age import DEFAULT_MAX_RELAY_DELAY_MS, RelayAgeFilter
else:
    import live_wire
    from camera_pair import (  # type: ignore[no-redef]
        CAMERA_TOP,
        CAMERA_WRIST,
        CameraFrame,
        DEFAULT_MAX_BUFFER_SIZE,
        DEFAULT_MAX_SKEW_MS,
    )
    from fusion import (  # type: ignore[no-redef]
        CameraJointFuser,
        DEFAULT_MAX_JOINT_BUFFER_SIZE,
        DEFAULT_MAX_JOINT_GAP_MS,
        DEFAULT_MAX_JOINT_LATENCY_MS,
        DEFAULT_MAX_PENDING_PAIRS,
        DEFAULT_MAX_TRANSPORT_LATENCY_MS,
        DEFAULT_PENDING_PAIR_TIMEOUT_MS,
        FusedCameraPair,
        PAIR_BASIS_SENT,
        RelativeRosClockMapper,
        VALID_PAIR_BASES,
        ns_to_ros_sec_nanosec,
    )
    from relay_age import (  # type: ignore[no-redef]
        DEFAULT_MAX_RELAY_DELAY_MS,
        RelayAgeFilter,
    )

TOPIC_CAM_TOP = "/dummy_observe/cam_top/image_raw/compressed"
TOPIC_CAM_WRIST = "/dummy_observe/cam_wrist/image_raw/compressed"
TOPIC_CAMERA_PAIRS = "/dummy_observe/camera_pairs"

FRAME_ID_BY_CAMERA = {
    CAMERA_TOP: "dummy_observe_cam_top_optical_frame",
    CAMERA_WRIST: "dummy_observe_cam_wrist_optical_frame",
}

DEFAULT_STARTUP_DELAY_SEC = 1.0
DEFAULT_LIVE_PAIR_BASIS = PAIR_BASIS_SENT
_SHUTDOWN_FLUSH_SEC = 0.2
_POLL_SLICE_SEC = 0.02
_STDIN_QUEUE_MAXSIZE = 256
_EOF_SENTINEL = object()


def _ns_to_ros_time(stamp_ns: int) -> Time:
    sec, nanosec = ns_to_ros_sec_nanosec(stamp_ns)
    return Time(sec=sec, nanosec=nanosec)


def _validate_float_param(name: str, value: Any, *, allow_zero: bool = True) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"Parameter {name!r} must be a finite number")
    fval = float(value)
    if not math.isfinite(fval) or (fval < 0.0 if allow_zero else fval <= 0.0):
        raise ValueError(f"Parameter {name!r} out of range")
    return fval


def _validate_int_param(name: str, value: Any, *, minimum: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise ValueError(f"Parameter {name!r} must be an integer >= {minimum}")
    return value


def _validate_pair_basis_param(value: Any) -> str:
    if not isinstance(value, str) or value not in VALID_PAIR_BASES:
        raise ValueError(
            f"Parameter 'pair_basis' must be one of {sorted(VALID_PAIR_BASES)}, got {value!r}"
        )
    return value


class CameraLiveNode(Node):
    """Read-only live dual-camera + joint stdin receiver publishing under ``/dummy_observe``."""

    def __init__(self) -> None:
        super().__init__("camera_live")
        try:
            self._init_node()
        except Exception:
            self.destroy_node()
            raise

    def _init_node(self) -> None:
        self.declare_parameter("early_skew_ms", 0.0)
        early_skew_ms = _validate_float_param("early_skew_ms", self.get_parameter("early_skew_ms").value)
        self.declare_parameter("wire_format", "json")
        self._wire_format = self.get_parameter("wire_format").value
        if self._wire_format not in ("json", "binary"):
            raise ValueError("unknown observation format")
        self._stale_pairs = 0
        self._pairs_sent = 0
        self._early_sent = 0
        self._uninterpolated_sent: dict[str, int] = {}
        self._sealed = False
        self.declare_parameter("pair_basis", DEFAULT_LIVE_PAIR_BASIS)
        self.declare_parameter("max_skew_ms", DEFAULT_MAX_SKEW_MS)
        self.declare_parameter("max_transport_latency_ms", DEFAULT_MAX_TRANSPORT_LATENCY_MS)
        self.declare_parameter("max_joint_gap_ms", DEFAULT_MAX_JOINT_GAP_MS)
        self.declare_parameter("max_joint_latency_ms", DEFAULT_MAX_JOINT_LATENCY_MS)
        self.declare_parameter("startup_delay_sec", DEFAULT_STARTUP_DELAY_SEC)
        self.declare_parameter("max_camera_buffer_size", DEFAULT_MAX_BUFFER_SIZE)
        self.declare_parameter("max_joint_buffer_size", DEFAULT_MAX_JOINT_BUFFER_SIZE)
        self.declare_parameter("max_pending_pairs", DEFAULT_MAX_PENDING_PAIRS)
        self.declare_parameter("pending_pair_timeout_ms", DEFAULT_PENDING_PAIR_TIMEOUT_MS)
        self.declare_parameter("max_relay_delay_ms", DEFAULT_MAX_RELAY_DELAY_MS)

        self._pair_basis = _validate_pair_basis_param(
            self.get_parameter("pair_basis").value
        )
        max_skew_ms = _validate_float_param(
            "max_skew_ms", self.get_parameter("max_skew_ms").value, allow_zero=True
        )
        max_transport_latency_ms = _validate_float_param(
            "max_transport_latency_ms",
            self.get_parameter("max_transport_latency_ms").value,
            allow_zero=True,
        )
        max_joint_gap_ms = _validate_float_param(
            "max_joint_gap_ms",
            self.get_parameter("max_joint_gap_ms").value,
            allow_zero=True,
        )
        max_joint_latency_ms = _validate_float_param(
            "max_joint_latency_ms",
            self.get_parameter("max_joint_latency_ms").value,
            allow_zero=False,
        )
        self._startup_delay_sec = _validate_float_param(
            "startup_delay_sec",
            self.get_parameter("startup_delay_sec").value,
            allow_zero=True,
        )
        max_camera_buffer_size = _validate_int_param(
            "max_camera_buffer_size",
            self.get_parameter("max_camera_buffer_size").value,
            minimum=2,
        )
        max_joint_buffer_size = _validate_int_param(
            "max_joint_buffer_size",
            self.get_parameter("max_joint_buffer_size").value,
            minimum=2,
        )
        max_pending_pairs = _validate_int_param(
            "max_pending_pairs",
            self.get_parameter("max_pending_pairs").value,
            minimum=1,
        )
        pending_pair_timeout_ms = _validate_float_param(
            "pending_pair_timeout_ms",
            self.get_parameter("pending_pair_timeout_ms").value,
            allow_zero=True,
        )
        max_relay_delay_ms = _validate_float_param(
            "max_relay_delay_ms",
            self.get_parameter("max_relay_delay_ms").value,
            allow_zero=True,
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

        self._clock_mapper = RelativeRosClockMapper()
        self._fuser = CameraJointFuser(
            max_skew_ms=max_skew_ms,
            max_joint_gap_ms=max_joint_gap_ms,
            max_joint_latency_ms=max_joint_latency_ms,
            max_camera_buffer_size=max_camera_buffer_size,
            max_joint_buffer_size=max_joint_buffer_size,
            max_pending_pairs=max_pending_pairs,
            pending_pair_timeout_ms=pending_pair_timeout_ms,
            pair_basis=self._pair_basis,
            max_transport_latency_ms=max_transport_latency_ms,
            early_skew_ms=early_skew_ms,
        )
        self._relay_filter = RelayAgeFilter(max_relay_delay_ms=max_relay_delay_ms)
        self._published_frames = {CAMERA_TOP: 0, CAMERA_WRIST: 0}
        self._invalid_json = 0

    def _sleep_interruptible(self, duration_sec: float) -> bool:
        if duration_sec <= 0.0:
            return rclpy.ok()
        deadline = time.monotonic() + duration_sec
        while rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return True
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(min(_POLL_SLICE_SEC, remaining))
        return False

    def _publish_frame(self, frame: CameraFrame) -> None:
        stamp_ns = self._clock_mapper.map_ns(frame.received_ns)
        msg = CompressedImage()
        msg.header.stamp = _ns_to_ros_time(stamp_ns)
        msg.header.frame_id = FRAME_ID_BY_CAMERA[frame.name]
        msg.format = "jpeg"
        msg.data = array.array("B", frame.jpeg_bytes)
        self._image_pubs[frame.name].publish(msg)
        self._published_frames[frame.name] += 1

    def _publish_fused_pair(self, fused: FusedCameraPair) -> None:
        # Pairing and joint interpolation may have waited after the input
        # check. Never re-emit a seconds-old pair when the pipe finally closes.
        if self._relay_filter.expired_at_publish(fused.mid_ns):
            self._stale_pairs += 1
            return
        msg = String()
        msg.data = fused.to_metadata_json(clock_mapper=self._clock_mapper)
        self._pairs_pub.publish(msg)
        self._pairs_sent += 1
        if getattr(fused.pair, "committed_early", False):
            self._early_sent += 1
        if fused.q_deg is None:
            reasons = self._uninterpolated_sent
            reasons[fused.reason] = reasons.get(fused.reason, 0) + 1

    def _handle_line(self, line_no: int, raw_line: str | dict) -> None:
        if isinstance(raw_line, dict):
            record = raw_line
        else:
            if not raw_line.strip():
                return
            try:
                record = json.loads(raw_line)
            except json.JSONDecodeError:
                self._invalid_json += 1
                self.get_logger().warning(f"Rejected input at line {line_no}: invalid_json")
                return

        relay_check = self._relay_filter.check_record(record)
        if not relay_check.keep:
            return

        result = self._fuser.push_dict(record)
        if result.accepted_frame is not None:
            if not self._clock_mapper.anchored:
                self._clock_mapper.anchor(
                    result.accepted_frame.received_ns,
                    self.get_clock().now().nanoseconds,
                )
            self._publish_frame(result.accepted_frame)
        elif result.accepted_joint is not None:
            if not self._clock_mapper.anchored:
                self._clock_mapper.anchor(
                    result.accepted_joint.received_ns,
                    self.get_clock().now().nanoseconds,
                )
        elif result.rejected_reason is not None:
            # Never log raw lines or image payloads; report only safe metadata.
            self.get_logger().warning(
                f"Rejected input at line {line_no}: "
                f"stream={result.stream_name or 'unknown'}, reason={result.rejected_reason}"
            )

        for fused in result.fused_pairs:
            self._publish_fused_pair(fused)

    def run_stdin(self, stream: Optional[TextIO] = None) -> None:
        """Read JSONL or framed records from stdin and publish observations."""
        binary = self._wire_format == "binary"
        if stream is None:
            if binary:
                raw = sys.stdin.buffer
                stream = io.BufferedReader(raw, buffer_size=65536) if isinstance(raw, io.RawIOBase) else raw
            else:
                stream = sys.stdin
        input_stream = live_wire.blocks(stream) if binary else stream
        read_failed = threading.Event()
        pairing_label = "sent_ns" if self._pair_basis == PAIR_BASIS_SENT else "received_ns"
        self.get_logger().info(
            "Starting read-only live camera+joint observer "
            f"(pair_basis={self._pair_basis}, software {pairing_label} pairing, "
            f"no hardware sync, startup_delay_sec={self._startup_delay_sec})"
        )

        if self._startup_delay_sec > 0.0:
            self.get_logger().info(
                f"Waiting {self._startup_delay_sec:.2f}s for ROS 2 subscriber discovery..."
            )
            if not self._sleep_interruptible(self._startup_delay_sec):
                return

        self.get_logger().info(
            "Subscriber counts after initial discovery delay: "
            f"cam_top={self._image_pubs[CAMERA_TOP].get_subscription_count()}, "
            f"cam_wrist={self._image_pubs[CAMERA_WRIST].get_subscription_count()}, "
            f"camera_pairs={self._pairs_pub.get_subscription_count()}"
        )

        line_queue: queue.Queue[object] = queue.Queue(maxsize=_STDIN_QUEUE_MAXSIZE)
        stop_event = threading.Event()
        peak_stdin_queue = 0

        def _reader() -> None:
            nonlocal peak_stdin_queue
            try:
                for raw_line in input_stream:
                    if stop_event.is_set():
                        break
                    while not stop_event.is_set():
                        try:
                            line_queue.put(raw_line, timeout=_POLL_SLICE_SEC)
                            qsize = max(1, line_queue.qsize())
                            if qsize > peak_stdin_queue:
                                peak_stdin_queue = qsize
                            break
                        except queue.Full:
                            continue
            except (OSError, ValueError):
                read_failed.set()
            finally:
                while not stop_event.is_set():
                    try:
                        line_queue.put(_EOF_SENTINEL, timeout=_POLL_SLICE_SEC)
                        break
                    except queue.Full:
                        continue

        reader_thread = threading.Thread(target=_reader, name="camera_live_stdin", daemon=True)
        reader_thread.start()

        line_no = 0
        last_spin = time.monotonic()
        try:
            while rclpy.ok():
                try:
                    item = line_queue.get(timeout=_POLL_SLICE_SEC)
                except queue.Empty:
                    rclpy.spin_once(self, timeout_sec=0.0)
                    last_spin = time.monotonic()
                    continue

                if item is _EOF_SENTINEL:
                    break

                if item is None and binary:
                    # End of acquisition. Do not wait for sensor cleanup or SSH EOF.
                    for fused in self._fuser.flush():
                        self._publish_fused_pair(fused)
                    self._sealed = True
                    continue
                line_no += 1
                assert isinstance(item, (str, dict))
                self._handle_line(line_no, item)
                now = time.monotonic()
                if now - last_spin >= _POLL_SLICE_SEC:
                    rclpy.spin_once(self, timeout_sec=0.0)
                    last_spin = now
        finally:
            stop_event.set()

        if rclpy.ok():
            if read_failed.is_set() or (binary and not self._sealed):
                raise ValueError("incomplete or invalid observation stream")
            if not self._sealed:
                for fused in self._fuser.flush():
                    self._publish_fused_pair(fused)

            stats = self._fuser.get_stats()
            stats["paired_before_publish_guard"] = stats["emitted_pairs"]
            stats["emitted_pairs"] = self._pairs_sent
            stats["stale_pairs"] = self._stale_pairs
            stats["early_pairs"] = self._early_sent
            stats["uninterpolated_reasons"] = self._uninterpolated_sent
            stats["uninterpolated_pairs"] = sum(self._uninterpolated_sent.values())
            stats["interpolated_pairs"] = self._pairs_sent - stats["uninterpolated_pairs"]
            stats["wire_format"] = self._wire_format
            stats["total_lines"] = line_no
            stats["bad_json"] = self._invalid_json
            stats["published_frames"] = dict(self._published_frames)
            stats["peak_stdin_queue"] = peak_stdin_queue
            stats["relay_dropped"] = self._relay_filter.dropped_count
            stats["relay_peak_extra_ms"] = self._relay_filter.peak_extra_ms
            self.get_logger().info(
                "Live stdin stream finished (EOF); stats="
                + json.dumps(stats, separators=(",", ":"), sort_keys=True)
            )
            self._sleep_interruptible(_SHUTDOWN_FLUSH_SEC)


def main(args: Optional[list[str]] = None) -> int:
    # Ensure rclpy/rcutils logs go strictly to stderr, never stdout.
    os.environ["RCUTILS_LOGGING_USE_STDOUT"] = "0"
    rclpy.init(args=args)
    node: Optional[CameraLiveNode] = None
    try:
        node = CameraLiveNode()
        node.run_stdin()
        return 0
    except ValueError as exc:
        logger = rclpy.logging.get_logger("camera_live")
        logger.error(f"Refusing to start camera_live: {exc}")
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
