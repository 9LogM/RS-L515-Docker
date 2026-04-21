# RS-L515-Docker

Containerized L515 → ZeroMQ publisher for Lexaire. Runs on the Raspberry Pi companion computer and streams RGB, depth, and IMU to the ground station over three ZMQ PUB sockets.

## Streams

| Topic | Port (default) | Payload | Encoding |
| --- | --- | --- | --- |
| RGB   | 5555 | BGR8 frame | JPEG (quality 85) |
| Depth | 5556 | uint16 Z16, aligned to color | zstd-compressed raw little-endian |
| IMU   | 5557 | accel + gyro | 3× `float32` LE (x, y, z) |

Each ZMQ message is multipart:

1. **Header** — UTF-8 JSON. Includes `ts_ns` (librealsense hardware timestamp, nanoseconds), `seq` (per-stream monotonic counter), image dimensions, encoding tag, camera intrinsics, and depth scale (meters per unit).
2. **Payload** — the binary frame, per-encoding above.

Sequence numbers let subscribers detect drops; hardware timestamps let subscribers reconstruct synced RGB+depth+IMU framesets on the ground station for perception and SLAM.

## Build and run

The publisher is built + deployed from the ground station by Lexaire's relay infrastructure (Docker remote context over SSH). You should not need to SSH to the Pi directly.

From the project root:

```bash
DOCKER_HOST=ssh://orbis@drone.local \
    docker compose -f RS-L515-Docker/docker-compose.yaml up -d --build
```

First build takes ~30–40 minutes on a Pi 4 because librealsense is compiled from source (required — there are no prebuilt ARM wheels for L515-compatible versions). Subsequent starts reuse the image layer and come up in seconds.

## Environment variables

All optional; sensible defaults baked in.

| Var | Default | Notes |
| --- | --- | --- |
| `RGB_PORT` | 5555 | ZMQ PUB port |
| `DEPTH_PORT` | 5556 | ZMQ PUB port |
| `IMU_PORT` | 5557 | ZMQ PUB port |
| `WIDTH` | 640 | Video width |
| `HEIGHT` | 480 | Video height |
| `FPS` | 30 | Color/depth frame rate |
| `JPEG_QUALITY` | 85 | RGB compression quality |
| `ACCEL_HZ` | 250 | Accelerometer rate |
| `GYRO_HZ` | 200 | Gyroscope rate |

## Why not ROS 2?

An earlier iteration of this container ran `ros-galactic-realsense2-camera`. That was removed because:

- RTAB-Map (the SLAM backend planned for Lexaire phase 4) has a standalone C++ API; `rtabmap_ros` is a thin wrapper and not required.
- ROS 2 + DDS is heavy on the Pi for a single sensor publisher.
- Bare ZMQ is ~100 lines of code, no daemon, and gives us full control over the wire format.

## Depth alignment

Depth is aligned to the color stream server-side (`rs.align(rs.stream.color)`) so subscribers can use pixel coordinates from the RGB frame to index directly into the depth frame. Intrinsics published with each depth frame are the color intrinsics.

## L515 notes

The Intel RealSense L515 is officially discontinued. This container pins `librealsense` to `v2.54.2`, which is the last release with reliable L515 support. The L515 is also IR-based, so it only works indoors / away from direct sunlight. For outdoor operation, swap to a D435i or similar (and repin `librealsense` to a current version).
