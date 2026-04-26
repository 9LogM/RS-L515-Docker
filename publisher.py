"""
L515 → ZMQ publisher.

Streams RGB, depth, IMU (accel + gyro), infrared, and confidence over five
ZMQ PUB sockets with librealsense hardware timestamps, so the ground station
can reconstruct synced framesets for perception and SLAM.

Wire format (ZMQ multipart, two frames per message):
    frame 0: JSON header (utf-8) with ts_ns, seq, encoding, intrinsics, etc.
    frame 1: binary payload (JPEG / zstd'd z16 / zstd'd raw8 / zstd'd y8 / 3x float32)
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


RGB_PORT        = int(os.environ.get("RGB_PORT",        "5555"))
DEPTH_PORT      = int(os.environ.get("DEPTH_PORT",      "5556"))
IMU_PORT        = int(os.environ.get("IMU_PORT",        "5557"))
INFRARED_PORT   = int(os.environ.get("INFRARED_PORT",   "5558"))
CONFIDENCE_PORT = int(os.environ.get("CONFIDENCE_PORT", "5559"))

# Depth defaults to color's resolution so align_to_color is a no-op resize.
# L515 supports color {1920x1080, 1280x720, 960x540, 640x480, 640x360, 320x180}
# and depth {1024x768, 640x480, 320x240}; if you change one, change the other
# to match.
COLOR_WIDTH  = int(os.environ.get("COLOR_WIDTH",  "640"))
COLOR_HEIGHT = int(os.environ.get("COLOR_HEIGHT", "480"))
DEPTH_WIDTH  = int(os.environ.get("DEPTH_WIDTH",  "640"))
DEPTH_HEIGHT = int(os.environ.get("DEPTH_HEIGHT", "480"))
FPS = int(os.environ.get("FPS", "30"))
JPEG_QUALITY = int(os.environ.get("JPEG_QUALITY", "85"))
ACCEL_HZ = int(os.environ.get("ACCEL_HZ", "200"))
GYRO_HZ  = int(os.environ.get("GYRO_HZ",  "200"))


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

    rgb_sock        = make_pub(RGB_PORT)
    depth_sock      = make_pub(DEPTH_PORT)
    imu_sock        = make_pub(IMU_PORT)
    infrared_sock   = make_pub(INFRARED_PORT)
    confidence_sock = make_pub(CONFIDENCE_PORT)

    # ZMQ sockets aren't thread-safe; serialize sends.
    send_lock = threading.Lock()

    zc = zstd.ZstdCompressor(level=1)
    align_to_color = rs.align(rs.stream.color)

    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.color,      COLOR_WIDTH, COLOR_HEIGHT, rs.format.bgr8, FPS)
    config.enable_stream(rs.stream.depth,      DEPTH_WIDTH, DEPTH_HEIGHT, rs.format.z16,  FPS)
    config.enable_stream(rs.stream.infrared,   DEPTH_WIDTH, DEPTH_HEIGHT, rs.format.y8,   FPS)
    config.enable_stream(rs.stream.confidence, DEPTH_WIDTH, DEPTH_HEIGHT, rs.format.raw8, FPS)
    config.enable_stream(rs.stream.accel, rs.format.motion_xyz32f, ACCEL_HZ)
    config.enable_stream(rs.stream.gyro,  rs.format.motion_xyz32f, GYRO_HZ)

    video_seq = 0
    confidence_seq = 0
    accel_seq = 0
    gyro_seq = 0

    # Cached once: depth shares color intrinsics post-align; confidence has
    # its own (depth-camera-native).
    intrinsics = None
    confidence_intrinsics = None
    depth_scale_m = None

    def send(sock, header, payload):
        with send_lock:
            sock.send_multipart(
                [json.dumps(header, separators=(",", ":")).encode("utf-8"), payload],
                copy=False,
            )

    def handle_frameset(fs):
        nonlocal video_seq, intrinsics
        # Pull IR before alignment — align_to_color is a depth-to-color
        # aligner and doesn't include IR in its output.
        infrared = None
        for f in fs:
            if f.is_video_frame() and f.profile.stream_type() == rs.stream.infrared:
                infrared = f.as_video_frame()
                break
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

        bgr = np.asanyarray(color.get_data())
        rgb_pil = Image.fromarray(bgr[..., ::-1])
        jpeg_buf = io.BytesIO()
        rgb_pil.save(jpeg_buf, format="JPEG", quality=JPEG_QUALITY)
        send(
            rgb_sock,
            {
                "ts_ns": ts_ns, "seq": seq,
                "w": color.get_width(), "h": color.get_height(),
                "encoding": "jpeg",
                "intrinsics": intrinsics,
            },
            jpeg_buf.getvalue(),
        )

        depth_payload = zc.compress(np.asanyarray(depth.get_data()).tobytes())
        send(
            depth_sock,
            {
                "ts_ns": ts_ns, "seq": seq,
                "w": depth.get_width(), "h": depth.get_height(),
                "encoding": "zstd_z16_le",
                "depth_scale_m": depth_scale_m,
                "intrinsics": intrinsics,
            },
            depth_payload,
        )

        if infrared:
            ir_payload = zc.compress(np.asanyarray(infrared.get_data()).tobytes())
            send(
                infrared_sock,
                {
                    "ts_ns": ts_ns, "seq": seq,
                    "w": infrared.get_width(), "h": infrared.get_height(),
                    "encoding": "zstd_y8",
                    "intrinsics": intrinsics,
                },
                ir_payload,
            )

    def handle_standalone_video(f):
        # L500 emits confidence as a single frame outside the depth+color+IR
        # frameset, so the worker routes it here.
        nonlocal confidence_seq, confidence_intrinsics
        if f.profile.stream_type() != rs.stream.confidence:
            return
        vf = f.as_video_frame()
        if confidence_intrinsics is None:
            confidence_intrinsics = intrinsics_dict(
                vf.profile.as_video_stream_profile().get_intrinsics()
            )
        seq = confidence_seq; confidence_seq += 1
        payload = zc.compress(np.asanyarray(vf.get_data()).tobytes())
        send(
            confidence_sock,
            {
                "ts_ns": hw_ts_ns(vf), "seq": seq,
                "w": vf.get_width(), "h": vf.get_height(),
                "encoding": "zstd_raw8",
                "intrinsics": confidence_intrinsics,
            },
            payload,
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

    # Register signals before pipeline.start so a Ctrl+C during init still
    # routes through the cleanup path instead of raising KeyboardInterrupt.
    stop = threading.Event()
    def _stop(*_):
        stop.set()
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    queue = rs.frame_queue(64, keep_frames=True)
    profile = pipeline.start(config, queue)
    depth_scale_m = float(profile.get_device().first_depth_sensor().get_depth_scale())

    print(
        f"[publisher] L515 streaming  RGB:{RGB_PORT}  DEPTH:{DEPTH_PORT}  "
        f"IMU:{IMU_PORT}  INFRARED:{INFRARED_PORT}  CONFIDENCE:{CONFIDENCE_PORT}  "
        f"color={COLOR_WIDTH}x{COLOR_HEIGHT}  depth={DEPTH_WIDTH}x{DEPTH_HEIGHT}  fps={FPS}  "
        f"depth_scale={depth_scale_m:.6f} m",
        flush=True,
    )

    def drain_queue():
        while not stop.is_set():
            try:
                f = queue.wait_for_frame(500)
            except RuntimeError:
                continue
            try:
                if f.is_frameset():
                    handle_frameset(f.as_frameset())
                elif f.is_motion_frame():
                    handle_motion(f)
                elif f.is_video_frame():
                    handle_standalone_video(f)
            except Exception as e:
                print(f"[publisher] frame error: {e}", file=sys.stderr, flush=True)

    threading.Thread(target=drain_queue, daemon=True).start()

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
        infrared_sock.close()
        confidence_sock.close()
        ctx.term()
        print("[publisher] shutdown complete", flush=True)


if __name__ == "__main__":
    main()
