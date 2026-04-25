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


def hw_ts_ns(frame):
    # librealsense exposes hardware timestamps in milliseconds (float).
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

    # ZMQ sockets are not thread-safe; the librealsense callback fires on an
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

    # Cached on first frameset; the L515 reports stable intrinsics. Depth is
    # aligned to the color stream so both headers share the same intrinsics.
    intrinsics = None
    depth_scale_m = None

    def send(sock, header, payload):
        with send_lock:
            sock.send_multipart(
                [json.dumps(header, separators=(",", ":")).encode("utf-8"), payload],
                copy=False,
            )

    def handle_frameset(fs):
        nonlocal video_seq, intrinsics
        fs = align_to_color.process(fs)
        color = fs.get_color_frame()
        depth = fs.get_depth_frame()
        if not color or not depth:
            return

        if intrinsics is None:
            intrinsics = intrinsics_dict(
                color.profile.as_video_stream_profile().get_intrinsics()
            )

        ts_ns = hw_ts_ns(color)
        seq = video_seq
        video_seq += 1

        # BGR8 → JPEG.
        bgr = np.asanyarray(color.get_data())
        rgb_pil = Image.fromarray(bgr[..., ::-1])
        jpeg_buf = io.BytesIO()
        rgb_pil.save(jpeg_buf, format="JPEG", quality=JPEG_QUALITY)
        send(
            rgb_sock,
            {
                "ts_ns": ts_ns, "seq": seq,
                "w": WIDTH, "h": HEIGHT,
                "encoding": "jpeg",
                "intrinsics": intrinsics,
            },
            jpeg_buf.getvalue(),
        )

        # Z16 → zstd.
        depth_payload = zc.compress(np.asanyarray(depth.get_data()).tobytes())
        send(
            depth_sock,
            {
                "ts_ns": ts_ns, "seq": seq,
                "w": WIDTH, "h": HEIGHT,
                "encoding": "zstd_z16_le",
                "depth_scale_m": depth_scale_m,
                "intrinsics": intrinsics,
            },
            depth_payload,
        )

    def handle_motion(mf):
        nonlocal accel_seq, gyro_seq
        v = mf.as_motion_frame().get_motion_data()
        payload = struct.pack("<fff", v.x, v.y, v.z)
        ts_ns = hw_ts_ns(mf)
        if mf.profile.stream_type() == rs.stream.accel:
            seq, kind, units = accel_seq, "accel", "m/s^2"
            accel_seq += 1
        else:
            seq, kind, units = gyro_seq, "gyro", "rad/s"
            gyro_seq += 1
        send(
            imu_sock,
            {"ts_ns": ts_ns, "seq": seq, "type": kind, "units": units},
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
    depth_scale_m = float(profile.get_device().first_depth_sensor().get_depth_scale())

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
