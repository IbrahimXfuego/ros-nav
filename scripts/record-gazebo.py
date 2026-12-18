#!/usr/bin/env python3
"""Record the Gazebo window around the first coordinated goal assignments."""

import argparse
import ctypes as c
from pathlib import Path
import re
import subprocess
import time

import cv2
import numpy as np


class XImage(c.Structure):
    _fields_ = [
        ("width", c.c_int), ("height", c.c_int), ("xoffset", c.c_int), ("format", c.c_int),
        ("data", c.c_void_p), ("byte_order", c.c_int), ("bitmap_unit", c.c_int),
        ("bitmap_bit_order", c.c_int), ("bitmap_pad", c.c_int), ("depth", c.c_int),
        ("bytes_per_line", c.c_int), ("bits_per_pixel", c.c_int),
    ]


def gazebo_window():
    tree = subprocess.check_output(["xwininfo", "-root", "-tree"], text=True)
    windows = []
    for line in tree.splitlines():
        if not re.search(r"gazebo sim", line, re.I) or "mutter-x11-frames" in line:
            continue
        match = re.search(r"^\s+(0x[0-9a-f]+) .*?\s(\d+)x(\d+)\+", line)
        if match:
            window, width, height = int(match[1], 16), int(match[2]), int(match[3])
            windows.append((width * height, window, width, height))
    if windows:
        _, window, width, height = max(windows)
        return window, width, height
    return None


def record(log, path, seconds):
    start_deadline = time.monotonic() + 100
    while time.monotonic() < start_deadline:
        if log.exists() and "assigned goal" in log.read_text(errors="replace"):
            break
        time.sleep(0.15)
    else:
        raise RuntimeError("No Nav2 goal appeared in the Gazebo run")
    window_info = gazebo_window()
    if window_info is None:
        raise RuntimeError("Could not find the Gazebo window")
    window, width, height = window_info
    x11 = c.CDLL("libX11.so.6")
    x11.XOpenDisplay.argtypes = [c.c_char_p]
    x11.XOpenDisplay.restype = c.c_void_p
    x11.XGetImage.argtypes = [c.c_void_p, c.c_ulong, c.c_int, c.c_int, c.c_uint, c.c_uint, c.c_ulong, c.c_int]
    x11.XGetImage.restype = c.POINTER(XImage)
    x11.XDestroyImage.argtypes = [c.POINTER(XImage)]
    x11.XCloseDisplay.argtypes = [c.c_void_p]
    display = x11.XOpenDisplay(None)
    if not display:
        raise RuntimeError("No X11 display")
    # The stock Gazebo layout has a property panel on the right. Keep only the scene.
    right = int(width * 0.674) // 2 * 2
    top = int(height * 0.218)
    bottom = int(height * 0.982)
    crop_height = (bottom - top) // 2 * 2
    fps = 12
    video = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"avc1"), fps, (right, crop_height))
    if not video.isOpened():
        x11.XCloseDisplay(display)
        raise RuntimeError("H.264 encoder is unavailable")
    started = time.monotonic()
    frames = 0
    try:
        while time.monotonic() - started < seconds:
            if "Team coordinator exited" in log.read_text(errors="replace"):
                break
            pointer = x11.XGetImage(display, window, 0, top, right, crop_height, c.c_ulong(-1).value, 2)
            if not pointer:
                break
            frame = pointer.contents
            try:
                raw = np.frombuffer(c.string_at(frame.data, frame.height * frame.bytes_per_line), dtype=np.uint8)
                rgb = raw.reshape(frame.height, frame.bytes_per_line)[:, :right * 4].reshape(frame.height, right, 4)
                bgr = cv2.cvtColor(rgb, cv2.COLOR_BGRA2BGR)
            finally:
                x11.XDestroyImage(pointer)
            cv2.rectangle(bgr, (8, 8), (352, 44), (28, 32, 38), -1)
            for label, left, color in (("Robot 1", 20, (251, 144, 38)), ("Robot 2", 138, (38, 137, 255))):
                cv2.circle(bgr, (left + 7, 26), 6, color, -1)
                cv2.putText(bgr, label, (left + 19, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (243, 245, 251), 1)
            cv2.putText(bgr, "Gazebo", (257, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.49, (190, 198, 211), 1)
            video.write(bgr)
            frames += 1
            time.sleep(max(0.0, started + frames / fps - time.monotonic()))
    finally:
        video.release()
        x11.XCloseDisplay(display)
    if frames < 60:
        raise RuntimeError(f"Captured only {frames} frames")
    print(f"Saved {frames} frames at {fps} fps to {path}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=float, default=48.0)
    args = parser.parse_args()
    record(args.log, args.output, args.seconds)
