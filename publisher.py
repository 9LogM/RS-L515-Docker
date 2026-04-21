"""
L515 → ZMQ publisher.

Streams RGB, depth, and IMU (accel + gyro) over three ZMQ PUB sockets with
librealsense hardware timestamps so the ground station can reconstruct synced
framesets for perception and SLAM.

Wire format (ZMQ multipart, two frames per message):
    frame 0: JSON header (utf-8) with ts_ns, seq, encoding, intrinsics, etc.
    frame 1: binary payload (JPEG / zstd'd z16 / 3x float32)
"""

import io
import json
import os
import signal
import struct
import sys
import threading
import time

import numpy as np
import pyrealsense2 as rs
import zmq
import zstandard as zstd
from PIL import Image


RGB_PORT = int(os.environ.get("RGB_PORT", "5555"))
DEPTH_PORT = int(os.environ.get("DEPTH_PORT", "5556"))
IMU_PORT = int(os.environ.get("IMU_PORT", "5557"))

WIDTH = int(os.environ.get("WIDTH", "640"))
HEIGHT = int(os.environ.get("HEIGHT", "480"))
FPS = int(os.environ.get("FPS", "30"))
JPEG_QUALITY = int(os.environ.get("JPEG_QUALITY", "85"))
ACCEL_HZ = int(os.environ.get("ACCEL_HZ", "250"))
GYRO_HZ = int(os.environ.get("GYRO_HZ", "200"))

# librealsense exposes hardware timestamps in milliseconds (float).
def hw_ts_ns(frame):
    return int(frame.get_timestamp() * 1_000_000.0)


def intrinsics_dict(intr):
    return {
        "width": intr.width,
        "height": intr.height,
        "fx": intr.fx,
        "fy": intr.fy,
        "ppx": intr.ppx,
        "ppy": intr.ppy,
        "model": str(intr.model),
        "coeffs": list(intr.coeffs),
    }


def main():
    ctx = zmq.Context.instance()

    def make_pub(port):
        s = ctx.socket(zmq.PUB)
        s.setsockopt(zmq.SNDHWM, 4)
        s.setsockopt(zmq.LINGER, 0)
        s.bind(f"tcp://*:{port}")
        return s

    rgb_sock = make_pub(RGB_PORT)
    depth_sock = make_pub(DEPTH_PORT)
    imu_sock = make_pub(IMU_PORT)

    # ZMQ sockets are not thread-safe; librealsense callback fires on an
    # internal thread, so every send goes through this lock.
    send_lock = threading.Lock()

    zc = zstd.ZstdCompressor(level=1)
    align_to_color = rs.align(rs.stream.color)

    pipeline = rs.pipeline(ctx=rs.context())
    config = rs.config()
    config.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, FPS)
    config.enable_stream(rs.stream.depth, WIDTH, HEIGHT, rs.format.z16, FPS)
    config.enable_stream(rs.stream.accel, rs.format.motion_xyz32f, ACCEL_HZ)
    config.enable_stream(rs.stream.gyro, rs.format.motion_xyz32f, GYRO_HZ)

    video_seq = 0
    accel_seq = 0
    gyro_seq = 0

    # Cached once we see the first frameset. L515 intrinsics are stable.
    depth_scale_m = None
    color_intr = None
    depth_intr = None

    def send(sock, header, payload):
        with send_lock:
            sock.send_multipart(
                [json.dumps(header, separators=(",", ":")).encode("utf-8"), payload],
                copy=False,
            )

    def handle_frameset(fs):
        nonlocal video_seq, depth_scale_m, color_intr, depth_intr
        fs = align_to_color.process(fs)
        color = fs.get_color_frame()
        depth = fs.get_depth_frame()
        if not color or not depth:
            return

        if color_intr is None:
            color_intr = color.profile.as_video_stream_profile().get_intrinsics()
            depth_intr = depth.profile.as_video_stream_profile().get_intrinsics()

        ts_ns = hw_ts_ns(color)
        seq = video_seq
        video_seq += 1

        # RGB -> JPEG
        color_arr = np.asanyarray(color.get_data())  # BGR8
        rgb_pil = Image.fromarray(color_arr[..., ::-1])  # BGR -> RGB
        jpeg_buf = io.BytesIO()
        rgb_pil.save(jpeg_buf, format="JPEG", quality=JPEG_QUALITY)
        jpeg_bytes = jpeg_buf.getvalue()
        send(
            rgb_sock,
            {
                "ts_ns": ts_ns,
                "seq": seq,
                "w": WIDTH,
                "h": HEIGHT,
                "encoding": "jpeg",
                "intrinsics": intrinsics_dict(color_intr),
            },
            jpeg_bytes,
        )

        # Depth -> raw uint16 -> zstd
        depth_arr = np.asanyarray(depth.get_data())  # uint16
        if depth_arr.dtype != np.uint16:
            depth_arr = depth_arr.astype(np.uint16)
        depth_payload = zc.compress(depth_arr.tobytes())
        send(
            depth_sock,
            {
                "ts_ns": ts_ns,
                "seq": seq,
                "w": WIDTH,
                "h": HEIGHT,
                "encoding": "zstd_z16_le",
                "depth_scale_m": depth_scale_m,
                "intrinsics": intrinsics_dict(depth_intr),
            },
            depth_payload,
        )

    def handle_motion(mf):
        nonlocal accel_seq, gyro_seq
        stream = mf.profile.stream_type()
        v = mf.as_motion_frame().get_motion_data()
        payload = struct.pack("<fff", v.x, v.y, v.z)
        ts_ns = hw_ts_ns(mf)
        if stream == rs.stream.accel:
            seq = accel_seq
            accel_seq += 1
            kind = "accel"
        else:
            seq = gyro_seq
            gyro_seq += 1
            kind = "gyro"
        send(
            imu_sock,
            {"ts_ns": ts_ns, "seq": seq, "type": kind, "units": "m/s^2" if kind == "accel" else "rad/s"},
            payload,
        )

    def callback(frame):
        try:
            if frame.is_frameset():
                handle_frameset(frame.as_frameset())
            elif frame.is_motion_frame():
                handle_motion(frame)
        except Exception as e:
            print(f"[publisher] frame error: {e}", file=sys.stderr, flush=True)

    profile = pipeline.start(config, callback)

    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale_m = float(depth_sensor.get_depth_scale())

    print(
        f"[publisher] L515 streaming  RGB:{RGB_PORT}  DEPTH:{DEPTH_PORT}  IMU:{IMU_PORT}  "
        f"{WIDTH}x{HEIGHT}@{FPS}  depth_scale={depth_scale_m:.6f} m",
        flush=True,
    )

    stop = threading.Event()
    def _stop(*_):
        stop.set()
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    try:
        stop.wait()
    finally:
        try:
            pipeline.stop()
        except Exception:
            pass
        rgb_sock.close()
        depth_sock.close()
        imu_sock.close()
        ctx.term()
        print("[publisher] shutdown complete", flush=True)


if __name__ == "__main__":
    main()
