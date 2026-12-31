# Dual-Camera Offline Pairing & ROS 2 Replay (`dummy_driver`)

本模块实现双相机（`cam_top` / `cam_wrist`）离线 JSONL 接入、校验、软配对与 ROS 2 Humble 本地回放。

## 1. 边界与安全说明

- **仅离线本地回放**：节点只读取本地常规 JSONL 文件，拒绝空路径、不存在路径、目录、设备路径及网络 URI，不接入任何网络、USB、真实相机或机械臂。
- **不把回放冒充实拍**：所有 ROS 2 话题均固定发布在 `/dummy_replay/...` 命名空间，图像 `frame_id` 为 `dummy_replay_cam_top_optical_frame` / `dummy_replay_cam_wrist_optical_frame`，配对 JSON 中显式标记 `"replay": true` 与 `"source": "offline_jsonl_replay"`。
- **时间语义明确区分（非硬件同步）**：
  - `received_ns` 是同一宿主机高精度计时器收齐完整帧的时刻（整数 ns）。双路配对**只使用 `received_ns`**，属于**宿主机接收时刻的软件最近邻配对**，不是硬件触发或快门同步（`hardware_synced: false`，`time_source: "host_received_ns_software_nearest"`）。
  - `sent_ns`（可选）是已映射到同一宿主机时钟的板端发送时刻，**不等于传感器曝光时刻**，仅用于计算传输延迟 `transport_latency_ns = received_ns - sent_ns`，绝不参与配对决策。

## 2. 输入 JSONL 格式

每行一个 JSON 对象（空行忽略）：

```json
{
  "name": "cam_top",
  "seq": 42,
  "received_ns": 1700000000123456789,
  "sent_ns": 1700000000115000000,
  "jpeg_b64": "/9j/4AAQ.../+Q=="
}
```

字段与坏数据拒绝规则：
- `name`：必须为 `"cam_top"` 或 `"cam_wrist"`。
- `seq`：非负整数（拒绝布尔值），同路必须单调递增；已见 `seq` 记为 `duplicate_dropped`，乱序回退记为 `bad_data_dropped`。
- `received_ns`：非负整数（拒绝布尔值），同路不得回退。
- `sent_ns`：可选或 `null`；若提供，必须为非负整数且满足 `sent_ns <= received_ns`。
- `jpeg_b64`：非空有效 base64 字符串，解码后必须包含合法 JPEG SOI（`0xFF 0xD8`）、段标记（`0xFF`）与 EOI（`0xFF 0xD9`）。

## 3. 纯 Python 配对核心（`dummy_driver/camera_pair.py`）

无任何 ROS 依赖，核心接口：
- `parse_frame_dict(record)` / `parse_frame_line(line)`：单帧校验并构造 `CameraFrame`。
- `DualCameraPairer(max_skew_ms=30.0, max_buffer_size=32, stale_timeout_ms=None)`：
  - **两路有限缓存**：每路队列严格受 `max_buffer_size`（至少为 2）与 `stale_timeout_ms` 约束，超时、断流或突发流量不会无限堆积。
  - **看后一帧再决策（非贪心配对）**：当两路队头时间差 `<= max_skew_ms` 且非 0 时，等待较早一路的下一帧到达后再比较；若后一帧更接近另一路队头，则将较早旧帧以 `superseded` 丢弃并重新评估，否则确认互为最近邻并输出配对。
  - **不重复使用同帧**：每帧配对或丢弃后立即出队，并跟踪去重窗口。
  - **完整审计记录**：`CameraPair.to_metadata_dict()` 与 `PairerStats` 记录双路原始 `received_ns`、`sent_ns`、`seq`、绝对/有符号时间差、传输延迟、过期/重复/坏数据丢弃计数及时间来源。
  - 方法：`push_line()`、`push_dict()`、`push_frame()`、`advance_time(now_ns)`、`flush()`、`get_stats()`。
- `pair_jsonl_file(path, ...)`：离线批量读取 JSONL 文件并完成配对与 `flush()`。

## 4. ROS 2 Humble 回放节点（`dummy_driver/camera_replay.py`）

已在 `setup.py` 注册入口 `camera_replay = dummy_driver.camera_replay:main`。

### 参数
- `file`（`string`，必填）：本地 JSONL 回放文件路径；为空或文件不存在时明确拒绝启动并返回非零退出码。
- `speed`（`double`，默认 `1.0`）：回放倍率（必须 `> 0`），按原始相对时间 `orig_delta / speed` 控制发送节奏。
- `max_skew_ms`（`double`，默认 `30.0`）：双路软配对最大允许时间差（ms）。
- `startup_delay_sec`（`double`，默认 `1.0`）：启动后等待 DDS 订阅者发现的时间（秒）。

### 话题（仅回放命名空间）
- `/dummy_replay/cam_top/image_raw/compressed`（`sensor_msgs/msg/CompressedImage`）
- `/dummy_replay/cam_wrist/image_raw/compressed`（`sensor_msgs/msg/CompressedImage`）
- `/dummy_replay/camera_pairs`（`std_msgs/msg/String`，JSON 格式配对元数据与统计）

### 时标构造规则
- 回放开始时从当前 ROS 时钟采样基准 `ros_base_ns`，以首帧原始 `received_ns` 为 `orig_base_ns`。
- 每帧 ROS `header.stamp` 构造为 `ros_base_ns + (received_ns - orig_base_ns)`，无论 `speed` 缩放倍率如何，**帧间真实时差均按纳秒原样保留**。

## 5. 验收测试参考命令

```bash
# 纯 Python 单元测试（无需 ROS 环境）
pytest ros2_ws/src/dummy_driver/test/test_camera_pair.py

# ROS 2 Humble 编译与本地回放
colcon build --packages-select dummy_driver
source install/setup.bash
ros2 run dummy_driver camera_replay --ros-args \
  -p file:=/path/to/local_capture.jsonl \
  -p speed:=1.0 \
  -p max_skew_ms:=30.0
```
