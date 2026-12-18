#!/usr/bin/env python3
"""Record the Isaac Sim overview ROS image stream using simulation timestamps."""

import argparse
import os
import subprocess

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", help="output MP4 path")
    parser.add_argument("--stop-file", required=True, help="finish recording when this file appears")
    parser.add_argument("--fps", type=float, default=10.0, help="output frames per simulation second")
    args = parser.parse_args()
    if args.fps <= 0 or os.path.exists(args.output) or os.path.exists(args.stop_file):
        parser.error("fps must be positive and output and stop file must not already exist")

    rclpy.init()
    node = Node("g2_overview_recorder")
    process = None
    first_time = None
    previous_time = None
    previous_frame = None
    next_index = 0
    dimensions = None

    def on_image(msg):
        nonlocal process, first_time, previous_time, previous_frame, next_index, dimensions
        if msg.encoding != "rgb8" or msg.step != msg.width * 3:
            raise RuntimeError(f"unexpected image format: {msg.encoding}, step={msg.step}")
        if dimensions is not None and dimensions != (msg.width, msg.height):
            raise RuntimeError("overview image dimensions changed during recording")
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if previous_time is not None and timestamp < previous_time:
            raise RuntimeError("simulation time went backwards during recording")
        if process is None:
            dimensions = (msg.width, msg.height)
            first_time = timestamp
            process = subprocess.Popen(
                ["ffmpeg", "-hide_banner", "-loglevel", "error", "-n", "-f", "rawvideo",
                 "-pixel_format", "rgb24", "-video_size", f"{msg.width}x{msg.height}",
                 "-framerate", str(args.fps), "-i", "-", "-an", "-c:v", "libx264",
                 "-preset", "veryfast", "-pix_fmt", "yuv420p", "-movflags", "+faststart", args.output],
                stdin=subprocess.PIPE,
            )
        frame = bytes(msg.data)
        target_index = round((timestamp - first_time) * args.fps)
        while next_index < target_index:
            process.stdin.write(previous_frame)
            next_index += 1
        if next_index == target_index:
            process.stdin.write(frame)
            next_index += 1
        previous_frame = frame
        previous_time = timestamp
        if next_index == 1:
            print(f"[g2_record] first frame: {msg.width}x{msg.height}, sim time {timestamp:.3f}", flush=True)

    node.create_subscription(Image, "/g2_sim/overview/rgb", on_image, qos_profile_sensor_data)
    print("[g2_record] waiting for overview images", flush=True)
    try:
        while rclpy.ok() and not os.path.exists(args.stop_file):
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if process is not None:
            process.stdin.close()
            status = process.wait()
            print(f"[g2_record] frames={next_index}, sim duration={previous_time - first_time:.3f}s, ffmpeg={status}",
                  flush=True)
            if status:
                raise RuntimeError(f"ffmpeg failed with exit code {status}")
    if process is None:
        raise RuntimeError("no overview images were received")


if __name__ == "__main__":
    main()
