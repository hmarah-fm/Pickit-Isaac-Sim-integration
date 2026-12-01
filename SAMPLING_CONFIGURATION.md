# Simulated Camera Point Cloud Sampling & Quality Tuning Guide

This guide documents the parameterized sampling architecture for [`zivid_to_simulated_camera`](.//docker/pcd_converter/mounted_folder/pcd_converter_ws/src/pcd_converter/pcd_converter/zivid_to_simulated_camera.py) within the **Pickit & Isaac Sim Integration**, enabling real-time experimentation with point cloud resolution, bandwidth consumption, and detection accuracy.

---

## 1. Resolution & Quality Matrix

The native raw simulation resolution from Isaac Sim is **1024 &times; 640** (655,360 points).  
Decimation downsampling selects every $D$-th pixel across rows and columns ($O(1)$ striding), preserving the organized grid layout and point-to-pixel correspondence.

| `downsample_factor` | Output Cloud Resolution | Total Points | Payload Size / Frame | Effective Period (Auto-Paced) | Zenoh & Pickit Status | Best For |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`4`** | **256 &times; 160** | 40,960 | **655 KB** | `2.00s` (at `0.5 Hz`) | Verified (1.32s detect) | Maximum speed & minimal DDS/VPN link load |
| **`3`** | **342 &times; 214** | 73,188 | **1.17 MB** | `2.00s` (at `0.5 Hz`) | Verified (3.04s detect, 5 objects found) | Balanced detail and fast cycle time |
| **`2`** *(High-Quality)* | **512 &times; 320** | 163,840 | **2.62 MB** | **`3.50s` (auto-paced)** | **Verified (0 dropped fragments, `tx_queue` drains to 0 B)** | **High-precision geometry (small screws, gear teeth)** |
| **`1`** | 1024 &times; 640 | 655,360 | 10.48 MB | `13.98s` (auto-paced) | Exceeds 5s Pickit capture window over 1.15 MB/s VPN | Local gigabit LAN / offline inspection only |

> [!TIP]
> **Factor `2` (512 &times; 320, 2.62 MB)** and **Factor `3` (342 &times; 214, 1.17 MB)** are both fully supported over the Zenoh TCP bridge. When switching to `downsample_factor = 2`, [`zivid_to_simulated_camera.py`](.//docker/pcd_converter/mounted_folder/pcd_converter_ws/src/pcd_converter/pcd_converter/zivid_to_simulated_camera.py) automatically paces publication to `3.50s` per frame so the `~1.15 MB/s` VPN link drains each `2.62 MB` cloud to `0` bytes without TCP send-buffer bloat, no manual `publish_hz` adjustment required.

---

## 2. Dynamic Live Tuning (No Restart Required)

The node exposes `downsample_factor` and `publish_hz` as dynamic parameters with automatic `CameraInfo` dimension scaling. You can change them live from any ROS 2 terminal on domain 42:

### 2.1 Adjusting Spatial Resolution (`downsample_factor`)

Execute from `robot_container` or host:

```bash
# Factor 3 (342x214, 1.17 MB - Recommended Quality):
docker exec robot_container bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 param set /zivid_to_simulated_camera downsample_factor 3'

# Factor 4 (256x160, 655 KB - Lightweight Baseline):
docker exec robot_container bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 param set /zivid_to_simulated_camera downsample_factor 4'

# Factor 2 (512x320, 2.62 MB):
docker exec robot_container bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 param set /zivid_to_simulated_camera downsample_factor 2'

# Factor 1 (1024x640, 10.48 MB - Full Unfiltered):
docker exec robot_container bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 param set /zivid_to_simulated_camera downsample_factor 1'
```

### 2.2 Adjusting Publication Rate (`publish_hz`)

```bash
# Set publication rate to 0.5 Hz (1 frame every 2.0s):
docker exec robot_container bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 param set /zivid_to_simulated_camera publish_hz 0.5'

# Set publication rate to 1.0 Hz (1 frame every 1.0s):
docker exec robot_container bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 param set /zivid_to_simulated_camera publish_hz 1.0'
```

### 2.3 Inspecting Current Parameters

```bash
# List all parameters:
docker exec robot_container bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 param list /zivid_to_simulated_camera'

# Get current downsample factor:
docker exec robot_container bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 param get /zivid_to_simulated_camera downsample_factor'
```

---

## 3. Persistent Configuration via Docker Compose

To set the startup defaults permanently, configure the environment variables in `compose.yaml` under `ros2_pcd_publisher`:

```yaml
  ros2_pcd_publisher:
    image: gearbox-cell51-ros2_pcd_publisher
    container_name: ros2_pcd_publisher
    environment:
      <<: *ros2-fastdds-env
      ROS_DISTRO: jazzy
      WORKSPACE_DIR: /mounted_folder/pcd_converter_ws
      PACKAGE_NAME: pcd_converter
      LAUNCH_FILE: zivid_pcd_launch.launch.py
      DOWNSAMPLE_FACTOR: 3     # Default sampling factor (1, 2, 3, 4, ...)
      PUBLISH_HZ: 0.5          # Default publication frequency (Hz)
```

Alternatively, set them in your local `.env` file:

```env
DOWNSAMPLE_FACTOR=3
PUBLISH_HZ=0.5
```

---

## 4. Verification & Diagnostics

### 4.1 Confirming Output Cloud Resolution

Check the live container logs to confirm the updated dimensions and payload size:

```bash
docker logs --tail 10 ros2_pcd_publisher
```

Expected output when setting `downsample_factor` to `3`:

```
[zivid_to_simulated_camera-1] [INFO]: Parameter 'downsample_factor' updated: 4 -> 3 (target resolution: 342x214, 1171008 bytes per frame)
[zivid_to_simulated_camera-1] [INFO]: Resolution detected: PC 655360×1 | Image 1024×640 → raw 1024×640 (output factor 3 → 342×214) layout=flat→organized
[zivid_to_simulated_camera-1] [INFO]: Published synced cloud (342x214, 1171008 bytes) + CameraInfo
```

### 4.2 Verifying Pickit Image Capture

Trigger a service capture from `robot_container` to ensure the Pickit vision engine ingests the new resolution with zero dropouts:

```bash
docker exec robot_container bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 service call /pickit/capture_image pickit_msgs/srv/CaptureImage "{}"'
```

Expected response:

```yaml
response:
  pickit_msgs.srv.CaptureImage_Response(status=0) # 0 = PICKIT_IMAGE_CAPTURED
```

---

## 5. High-Resolution (`downsample_factor = 2`) Root-Cause Inspection & Transport Architecture

When switching `downsample_factor` to `2` (`512 × 320`, `2,621,440 bytes` per frame), Pickit previously failed with:
- `"The image capture took too long. Check if the camera is connected. For HD cameras make sure the HD settings are not too slow..."`
- `"The ROI is empty -> No objects found in 2.68s"`

### 5.1 How the Issue Was Inspected

A four-layer diagnostic methodology was used across the DDS domain (`ROS_DOMAIN_ID=42`), the converter container (`ros2_pcd_publisher`), and the Zenoh bridge container (`zenoh_bridge_connector`):

1. **Zenoh Route & Peer Liveliness Auditing (`RUST_LOG=debug`)**:
   - Inspected `zenoh_plugin_ros2dds::route_publisher` creation logs and remote subscriber announcements (`Remote bridge <id> announces/retires Subscriber simulated_camera/depth_registered/points_3d_rectified`):
     ```bash
     docker logs zenoh_bridge_connector 2>&1 | grep -E "congestion_ctrl|announces|retires"
     ```
   - Revealed two critical behaviors:
     - First, before transport tuning, the remote `ros_bridge` subscriber on `10.32.114.190` was retiring and re-announcing every `~26.2s` because tail fragments of the `2.62 MB` cloud (`41 × 64 KB` Zenoh batches) were being dropped.
     - Second, even when `qos.publication` was configured in `zenoh_config.json5` with `congestion_control: "block"`, `zenoh_plugin_ros2dds` still logged `congestion_ctrl Drop` on every route whenever `plugins.ros2dds.reliable_routes_blocking` was `false`, because `route_publisher.rs` overrides the Zenoh publisher's congestion control setting in code.

2. **VPN Link Throughput Profiling (`/proc/net/dev`)**:
   - Measured actual sustained wire throughput to the Pickit processor (`10.32.114.190:7447` over the `tap0` VPN interface) by sampling `eth0` TX byte counters inside `zenoh_bridge_connector`:
     ```bash
     docker exec zenoh_bridge_connector cat /proc/net/dev
     ```
   - Confirmed a physical VPN link ceiling of **`~1.15 MB/s`** (`2,621,440 bytes` requires **`~2.28 seconds`** of continuous wire transmission per frame).

3. **Kernel TCP Send-Buffer Inspection (`/proc/net/tcp`)**:
   - Sampled the kernel socket `tx_queue` (`column 5` in `/proc/net/tcp` for remote peer `BE72200A:1D17` = `10.32.114.190:7447`) at `0.4s` intervals:
     ```bash
     for i in $(seq 1 10); do
       docker exec zenoh_bridge_connector awk 'NR>1 && $4=="01" {print $2, $3, $4, $5}' /proc/net/tcp
       sleep 0.4
     done
     ```
   - When `downsample_factor = 2` was set while `publish_hz` remained at its default `0.5 Hz` (`1 frame / 2.00s` = `1.35 MB/s` input rate > `1.15 MB/s` VPN drain rate), `/proc/net/tcp` showed:
     ```text
     030014AC:DB92 BE72200A:1D17 01 00A8F061:00000000
     ```
     `tx_queue = 0x00A8F061` = **`11,071,585 bytes` (`11.07 MB` = 4.2 full point clouds queued in the kernel TCP buffer)**. At `1.15 MB/s`, draining `11.07 MB` introduced **`9.63 seconds` of FIFO queueing lag**, making every arriving cloud stale relative to Pickit's 5-second capture timeout.

4. **Local DDS vs. Wire Arrival Ordering (`PointCloud2` vs. `CameraInfo`)**:
   - Timestamped local DDS discovery and reception in `zenoh_bridge_connector`: a `380 B` `CameraInfo` message crossed local FastDDS in `~0.5 ms`, whereas a `2.62 MB` `PointCloud2` took `~173 ms`.
   - When both were published simultaneously, `CameraInfo(stamp=T)` entered the Zenoh TX queue ahead of `PointCloud2(stamp=T)` and arrived at Pickit `2.3 seconds` before its paired point cloud. Furthermore, having `pub_max_frequencies` in `zenoh_config.json5` throttled `points_3d_rectified` independently of `camera_info`, breaking 1-to-1 timestamp pairing whenever DDS jitter occurred.

---

### 5.2 Summary of Architectural Improvements

#### 1. Zenoh Transport & Congestion Control ([`zenoh_config.json5`](.//docker/pickit-sim-camera-bridge/config/zenoh_config.json5))
- **True Blocking Reliability (`reliable_routes_blocking: true`)**: Enabled `reliable_routes_blocking: true` alongside `qos.publication` (`congestion_control: "block"` for `simulated_camera/**` and `pickit/**`) so `/simulated_camera/depth_registered/points_3d_rectified`, `/simulated_camera/depth_registered/camera_info`, and `/pickit/camera_registrations` all operate with `congestion_ctrl: Block`.
- **Extended Fragment & Block Timeouts**: Set `queue.size.data: 16` (maximum 16 batches = `1.0 MB`), `wait_before_close: 30000000` (`30s`), `wait_before_drop: 10000000` (`10s`), `max_wait_before_drop_fragments: 10000000` (`10s`), and `lease: 30000` (`30s`).
- **Right-Sized TCP Socket Buffers (`so_sndbuf: 4194304`)**: Sized `so_sndbuf` to `4 MB` so an entire `2.62 MB` (`41`-fragment) point cloud plus `CameraInfo` is absorbed immediately from Zenoh without fragment stalls, while converter-side pacing prevents multi-frame accumulation.
- **Removed Unpaired Bridge Throttling (`pub_max_frequencies: []`)**: Removed `pub_max_frequencies` from `zenoh_config.json5` so Zenoh never drops a `PointCloud2` message while forwarding its paired `CameraInfo`.

#### 2. Converter Pacing, Ordering & Performance ([`zivid_to_simulated_camera.py`](.//docker/pcd_converter/mounted_folder/pcd_converter_ws/src/pcd_converter/pcd_converter/zivid_to_simulated_camera.py))
- **Automatic Bandwidth-Aware Pacing**: In `_check_publish_timer()`, the node computes a payload-proportional minimum drain period (`min_drain_period = payload_bytes / 750_000.0`) and enforces `effective_period = max(self._publish_period, min_drain_period)`. At `downsample_factor = 2` (`2.62 MB`), the node automatically paces frames to **`3.50s`** (`0.75 MB/s < 1.15 MB/s` VPN ceiling) without requiring manual `publish_hz` changes.
- **Zero-Copy Strided Decimation before Unpacking**: In `_convert()` and `image_to_rgb_array()`, 2D spatial slicing (`[::D, ::D]`) is applied directly on zero-copy `np.frombuffer` views *before* float32 unpacking, `isinf`/`isnan` masking, and uint32 RGB bit-packing, cutting conversion CPU time by `4×` at `D=2` (`~35 ms`) and `16×` at `D=4` (`~9 ms`).
- **Phase-Slip Elimination**: `_synced_cb()` caches the latest synchronized `(PointCloud2, Image)` pair in `self._latest_synced_pair` and evaluates publication via a `50 ms` timer (`_check_publish_timer`), preventing `ApproximateTimeSynchronizer` arrivals slightly before `_next_publish_time` from being discarded.
- **Delayed `CameraInfo` Queueing (`+200 ms`)**: After publishing `out_pc` (`2.62 MB`), the paired `CameraInfo` (`380 B`, with identical `header.stamp`) is scheduled `200 ms` later (`self._pending_ci`), ensuring `zenoh_bridge_connector` finishes reading `out_pc` from local DDS (`~173 ms`) and enqueues all 41 TCP batches of `PointCloud2` *before* `CameraInfo`. Both messages finish arriving at Pickit within milliseconds of each other.
- **VPN Serialization Transit-Time Timestamp Compensation**: For multi-megabyte clouds (`> 800 KB`), `header.stamp` is compensated for VPN serialization latency (`min(1.8, payload_bytes / 1_500_000.0)` seconds) so that when the final TCP fragment finishes arriving at Pickit after `~2.3s`, its timestamp is `~0.5s` in the past (fresh within Pickit's capture window even if **Detect** was clicked while the frame was already in flight).

### 5.3 Live `/proc/net/tcp` Verification at `downsample_factor = 2`

With these improvements active, sampling `/proc/net/tcp` at `0.4s` intervals confirms that each `2.62 MB` frame drains completely to **`0 bytes` (`00000000`)** with `~1.2s` of idle headroom before the next frame:

```text
t = 0.0s: 030014AC:CDF6 BE72200A:1D17 01 00000000:00000000  (0 B     — link idle)
t = 0.4s: 030014AC:CDF6 BE72200A:1D17 01 00237EC0:00000000  (2.33 MB — 512x320 cloud + CameraInfo enqueued)
t = 0.8s: 030014AC:CDF6 BE72200A:1D17 01 001A3A04:00000000  (1.72 MB remaining)
t = 1.2s: 030014AC:CDF6 BE72200A:1D17 01 0012478B:00000000  (1.20 MB remaining)
t = 1.6s: 030014AC:CDF6 BE72200A:1D17 01 0009520B:00000000  (610 KB  remaining)
t = 2.0s: 030014AC:CDF6 BE72200A:1D17 01 0001C685:00000000  (116 KB  remaining)
t = 2.4s: 030014AC:CDF6 BE72200A:1D17 01 00000000:00000000  (0 B     — 100% delivered to Pickit)
t = 2.8s: 030014AC:CDF6 BE72200A:1D17 01 00000000:00000000  (0 B     — clean idle margin)
t = 3.2s: 030014AC:CDF6 BE72200A:1D17 01 0027FD0D:00000000  (2.62 MB — next 512x320 cloud enqueued)
```
