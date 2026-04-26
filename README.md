# RS-L515-Docker

Containerized L515 → ZeroMQ publisher. Streams every L515 sensor (RGB, depth, IMU, infrared, confidence) over five ZMQ PUB sockets.

## Streams

| Topic | Port (default) | Payload | Encoding |
| --- | --- | --- | --- |
| RGB        | 5555 | BGR8 frame | JPEG |
| Depth      | 5556 | uint16 Z16, aligned to color | zstd-compressed raw little-endian |
| IMU        | 5557 | accel + gyro | 3× `float32` LE (x, y, z) |
| Infrared   | 5558 | uint8 Y8 grayscale from the lidar illuminator | zstd-compressed raw |
| Confidence | 5559 | uint8 lidar return strength | zstd-compressed raw |

Each ZMQ message is multipart:

1. **Header** — UTF-8 JSON. Includes `ts_ns` (librealsense hardware timestamp, nanoseconds), `seq` (per-stream monotonic counter), image dimensions, encoding tag, camera intrinsics, and depth scale (meters per unit).
2. **Payload** — the binary frame, per-encoding above.

RGB / depth / infrared share the same `seq` and `ts_ns` per frameset (the L500 syncer bundles them); confidence and IMU each have their own per-stream seq counters since librealsense dispatches them as independent frames.

## Environment variables

Sensible defaults baked in.

| Var | Default | Notes |
| --- | --- | --- |
| `RGB_PORT` | 5555 | ZMQ PUB port |
| `DEPTH_PORT` | 5556 | ZMQ PUB port |
| `IMU_PORT` | 5557 | ZMQ PUB port |
| `INFRARED_PORT` | 5558 | ZMQ PUB port |
| `CONFIDENCE_PORT` | 5559 | ZMQ PUB port |
| `COLOR_WIDTH` | 640 | RGB width |
| `COLOR_HEIGHT` | 480 | RGB height |
| `DEPTH_WIDTH` | 640 | Depth width — keep equal to `COLOR_WIDTH` so `align_to_color` is a no-op resize |
| `DEPTH_HEIGHT` | 480 | Depth height — keep equal to `COLOR_HEIGHT` |
| `FPS` | 30 | Color/depth frame rate (L515 only supports 30) |
| `JPEG_QUALITY` | 85 | RGB compression quality |
| `ACCEL_HZ` | 200 | Accelerometer rate |
| `GYRO_HZ` | 200 | Gyroscope rate |

## Depth alignment

Depth is aligned to the color stream server-side (`rs.align(rs.stream.color)`) so subscribers can use pixel coordinates from the RGB frame to index directly into the depth frame. Intrinsics published with each depth frame are the color intrinsics.
