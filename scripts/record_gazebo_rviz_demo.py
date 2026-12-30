#!/usr/bin/env python3
"""Record a synchronized side-by-side Gazebo + RViz presentation video for OM-IPC.

Features:
- Automatically locates and tiles Gazebo (left) and RViz (right) windows on X11.
- Sends a sequence of 3D waypoints to /goal, waiting for clean arrival + hover at each point.
- Captures both viewports via Gdk at high speed alongside Gazebo /clock timestamps and telemetry.
- Resamples captured frames uniformly onto simulation time (1.0x real-time, 30 FPS H.264 MP4)
  so the output video is silky smooth even if live Gazebo RTF < 1.0 on integrated graphics.
- Renders a crisp bilingual Chinese/English presentation header & live 3D telemetry bar.
"""

import argparse
import ctypes
import math
import os
import re
import shutil
import subprocess
import tempfile
import threading
import time

import cv2
import gi
import numpy as np
from PIL import Image, ImageDraw, ImageFont

gi.require_version("Gdk", "3.0")
gi.require_version("GdkX11", "3.0")
from gi.repository import Gdk, GdkX11

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock


FONT_BOLD_CANDIDATES = [
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/truetype/ubuntu/Ubuntu-B.ttf",
    "/usr/share/fonts/truetype/ttf-dejavu/DejaVuSans-Bold.ttf",
]
FONT_REG_CANDIDATES = [
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/ubuntu/Ubuntu-R.ttf",
    "/usr/share/fonts/truetype/ttf-dejavu/DejaVuSans.ttf",
]


def load_font(candidates, size):
    for p in candidates:
        if os.path.isfile(p):
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


def find_x11_window(pattern, ignore_case=False):
    """Return (wid_int, title) for the largest matching top-level X11 window."""
    out = subprocess.check_output(["xwininfo", "-tree", "-root"], text=True, errors="replace")
    rx = re.compile(
        r'^\s*(0x[0-9a-fA-F]+)\s+"([^"]*)":.*?\s+(\d+)x(\d+)\+(-?\d+)\+(-?\d+)',
        re.MULTILINE,
    )
    flags = re.IGNORECASE if ignore_case else 0
    matches = []
    for m in rx.finditer(out):
        wid_hex, title, w, h, x, y = m.groups()
        if re.search(pattern, title, flags):
            area = int(w) * int(h)
            if int(w) >= 400 and int(h) >= 400:
                matches.append((area, int(wid_hex, 16), title))
    if not matches:
        return None, None
    matches.sort(reverse=True)
    _, wid, title = matches[0]
    return wid, title


def get_window_geometry(wid):
    """Return (abs_x, abs_y, width, height) of an X11 window."""
    out = subprocess.check_output(["xwininfo", "-id", hex(wid)], text=True, errors="replace")
    ax = int(re.search(r"Absolute upper-left X:\s*(-?\d+)", out).group(1))
    ay = int(re.search(r"Absolute upper-left Y:\s*(-?\d+)", out).group(1))
    w = int(re.search(r"Width:\s*(\d+)", out).group(1))
    h = int(re.search(r"Height:\s*(\d+)", out).group(1))
    return ax, ay, w, h


def move_resize_raise_x11(wid, x, y, w, h):
    """Unmaximize, move, resize, and raise an X11 window via libX11 EWMH + XMoveResizeWindow."""
    libx11 = ctypes.cdll.LoadLibrary("libX11.so.6")
    libx11.XOpenDisplay.restype = ctypes.c_void_p
    libx11.XOpenDisplay.argtypes = [ctypes.c_char_p]
    libx11.XDefaultRootWindow.restype = ctypes.c_ulong
    libx11.XDefaultRootWindow.argtypes = [ctypes.c_void_p]
    libx11.XInternAtom.restype = ctypes.c_ulong
    libx11.XInternAtom.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
    libx11.XMoveResizeWindow.argtypes = [
        ctypes.c_void_p,
        ctypes.c_ulong,
        ctypes.c_int,
        ctypes.c_int,
        ctypes.c_uint,
        ctypes.c_uint,
    ]
    libx11.XRaiseWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
    libx11.XMapRaised.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
    libx11.XFlush.argtypes = [ctypes.c_void_p]
    libx11.XSync.argtypes = [ctypes.c_void_p, ctypes.c_int]
    libx11.XCloseDisplay.argtypes = [ctypes.c_void_p]

    class XClientMessageEvent(ctypes.Structure):
        _fields_ = [
            ("type", ctypes.c_int),
            ("serial", ctypes.c_ulong),
            ("send_event", ctypes.c_int),
            ("display", ctypes.c_void_p),
            ("window", ctypes.c_ulong),
            ("message_type", ctypes.c_ulong),
            ("format", ctypes.c_int),
            ("data", ctypes.c_long * 5),
        ]

    class XEvent(ctypes.Union):
        _fields_ = [("xclient", XClientMessageEvent), ("pad", ctypes.c_long * 24)]

    libx11.XSendEvent.argtypes = [
        ctypes.c_void_p,
        ctypes.c_ulong,
        ctypes.c_int,
        ctypes.c_long,
        ctypes.POINTER(XEvent),
    ]

    dpy = libx11.XOpenDisplay(None)
    if not dpy:
        return
    try:
        root = libx11.XDefaultRootWindow(dpy)
        net_wm_state = libx11.XInternAtom(dpy, b"_NET_WM_STATE", 0)
        max_v = libx11.XInternAtom(dpy, b"_NET_WM_STATE_MAXIMIZED_VERT", 0)
        max_h = libx11.XInternAtom(dpy, b"_NET_WM_STATE_MAXIMIZED_HORZ", 0)
        net_moveresize = libx11.XInternAtom(dpy, b"_NET_MOVERESIZE_WINDOW", 0)
        net_active = libx11.XInternAtom(dpy, b"_NET_ACTIVE_WINDOW", 0)
        mask = (1 << 19) | (1 << 20)  # SubstructureRedirectMask | SubstructureNotifyMask

        # Remove maximized state
        ev = XEvent()
        ev.xclient.type = 33  # ClientMessage
        ev.xclient.window = wid
        ev.xclient.message_type = net_wm_state
        ev.xclient.format = 32
        ev.xclient.data[0] = 0  # _NET_WM_STATE_REMOVE
        ev.xclient.data[1] = max_v
        ev.xclient.data[2] = max_h
        ev.xclient.data[3] = 2
        libx11.XSendEvent(dpy, root, 0, mask, ctypes.byref(ev))

        # Request active/raise
        ev2 = XEvent()
        ev2.xclient.type = 33
        ev2.xclient.window = wid
        ev2.xclient.message_type = net_active
        ev2.xclient.format = 32
        ev2.xclient.data[0] = 2
        libx11.XSendEvent(dpy, root, 0, mask, ctypes.byref(ev2))

        libx11.XMapRaised(dpy, wid)
        libx11.XMoveResizeWindow(dpy, wid, int(x), int(y), int(w), int(h))

        # EWMH _NET_MOVERESIZE_WINDOW (gravity=Static=10, flags=x|y|w|h + source=2)
        ev3 = XEvent()
        ev3.xclient.type = 33
        ev3.xclient.window = wid
        ev3.xclient.message_type = net_moveresize
        ev3.xclient.format = 32
        ev3.xclient.data[0] = 10 | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (2 << 12)
        ev3.xclient.data[1] = int(x)
        ev3.xclient.data[2] = int(y)
        ev3.xclient.data[3] = int(w)
        ev3.xclient.data[4] = int(h)
        libx11.XSendEvent(dpy, root, 0, mask, ctypes.byref(ev3))

        libx11.XRaiseWindow(dpy, wid)
        libx11.XSync(dpy, 0)
    finally:
        libx11.XCloseDisplay(dpy)


def grab_window_rgb(gdk_win, crop_l, crop_t, crop_r, crop_b):
    """Grab RGB numpy array directly from an X11 window's XComposite pixmap (immune to occlusion)."""
    geom = gdk_win.get_geometry()
    win_w, win_h = int(geom.width), int(geom.height)
    x0 = max(0, min(crop_l, win_w - 1))
    y0 = max(0, min(crop_t, win_h - 1))
    w0 = max(1, min(win_w - x0 - crop_r, win_w - x0))
    h0 = max(1, min(win_h - y0 - crop_b, win_h - y0))
    pb = Gdk.pixbuf_get_from_window(gdk_win, x0, y0, w0, h0)
    if pb is None:
        return None
    n_ch = pb.get_n_channels()
    rs = pb.get_rowstride()
    raw = pb.get_pixels()
    needed = h0 * rs
    if len(raw) < needed:
        raw = raw + b"\x00" * (needed - len(raw))
    buf = np.frombuffer(raw, dtype=np.uint8, count=needed).reshape(h0, rs)
    img = buf[:, : w0 * n_ch].reshape(h0, w0, n_ch)
    if n_ch == 4:
        img = img[:, :, :3]
    return img.copy()


def fit_crop_resize(img, target_w, target_h):
    """Center-crop slightly or resize cleanly to exact (target_w, target_h) preserving aspect."""
    ih, iw = img.shape[:2]
    target_ar = target_w / float(target_h)
    src_ar = iw / float(ih)
    if abs(src_ar - target_ar) > 0.02:
        if src_ar > target_ar:
            new_w = int(round(ih * target_ar))
            dx = (iw - new_w) // 2
            img = img[:, dx : dx + new_w]
        else:
            new_h = int(round(iw / target_ar))
            dy = (ih - new_h) // 2
            img = img[dy : dy + new_h, :]
    return cv2.resize(img, (target_w, target_h), interpolation=cv2.INTER_AREA)


def parse_goals(goals_str):
    goals = []
    for seg in goals_str.split(";"):
        seg = seg.strip()
        if not seg:
            continue
        x, y, z = [float(v) for v in seg.split(",")]
        goals.append((x, y, z))
    return goals


class DemoRecorder:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.sim_time = 0.0
        self.has_clock = False
        self.pos = np.zeros(3, dtype=np.float64)
        self.vel = np.zeros(3, dtype=np.float64)
        self.has_odom = False
        self.state = State()
        self.phase_label = "起飞悬停准备"
        self.goal_idx = 0
        self.active_goal = (0.0, 0.0, 1.2)
        self.recording = False
        self.stop_capture = False

        self.goals = parse_goals(args.goals)
        self.goal_pub = rospy.Publisher("/goal", PoseStamped, queue_size=2, latch=False)
        rospy.Subscriber("/clock", Clock, self.clock_cb, queue_size=10)
        rospy.Subscriber("/gazebo_bridge/odom", Odometry, self.odom_cb, queue_size=10)
        rospy.Subscriber("/mavros/state", State, self.state_cb, queue_size=10)

        self.tmp_dir = tempfile.mkdtemp(prefix="om_ipc_video_")
        self.frames_meta = []  # list of (sim_t, path, pos_tuple, speed, phase_label, goal_str)

        self.gz_wid = None
        self.rv_wid = None
        self.gz_rect = None
        self.rv_rect = None

    def clock_cb(self, msg):
        with self.lock:
            self.sim_time = msg.clock.to_sec()
            self.has_clock = True

    def odom_cb(self, msg):
        with self.lock:
            p = msg.pose.pose.position
            v = msg.twist.twist.linear
            self.pos[:] = (p.x, p.y, p.z)
            self.vel[:] = (v.x, v.y, v.z)
            self.has_odom = True

    def state_cb(self, msg):
        with self.lock:
            self.state = msg

    def wait_and_tile_windows(self):
        rospy.loginfo("[recorder] Waiting for Gazebo and RViz windows...")
        deadline = time.time() + 45.0
        while time.time() < deadline and not rospy.is_shutdown():
            if self.gz_wid is None:
                self.gz_wid, gz_title = find_x11_window(r"^Gazebo$")
                if self.gz_wid:
                    rospy.loginfo("[recorder] Found Gazebo window: %s (%s)", hex(self.gz_wid), gz_title)
            if self.rv_wid is None:
                self.rv_wid, rv_title = find_x11_window(r"RViz")
                if self.rv_wid:
                    rospy.loginfo("[recorder] Found RViz window: %s (%s)", hex(self.rv_wid), rv_title)
            if self.gz_wid and self.rv_wid:
                break
            time.sleep(0.5)

        if not self.gz_wid or not self.rv_wid:
            raise RuntimeError(f"Could not find both windows (gz={self.gz_wid}, rviz={self.rv_wid})")

        # Tile side-by-side cleanly inside Ubuntu usable area (left dock ~72px, top bar ~36px)
        for _ in range(3):
            move_resize_raise_x11(self.gz_wid, 72, 36, 922, 980)
            move_resize_raise_x11(self.rv_wid, 996, 36, 922, 980)
            time.sleep(0.4)

        self.gz_rect = get_window_geometry(self.gz_wid)
        self.rv_rect = get_window_geometry(self.rv_wid)
        rospy.loginfo("[recorder] Gazebo rect=%s, RViz rect=%s", self.gz_rect, self.rv_rect)

    def send_goal(self, gx, gy, gz):
        msg = PoseStamped()
        msg.header.frame_id = "world"
        msg.header.stamp = rospy.Time.now()
        msg.pose.position.x = gx
        msg.pose.position.y = gy
        msg.pose.position.z = gz
        msg.pose.orientation.w = 1.0
        for _ in range(3):
            self.goal_pub.publish(msg)
            time.sleep(0.05)

    def capture_loop(self):
        gdk_dpy = Gdk.Display.get_default()
        gz_win = GdkX11.X11Window.foreign_new_for_display(gdk_dpy, self.gz_wid)
        rv_win = GdkX11.X11Window.foreign_new_for_display(gdk_dpy, self.rv_wid)
        if gz_win is None or rv_win is None:
            rospy.logerr("[recorder] Failed to bind GdkX11 windows (gz=%s, rv=%s)", gz_win, rv_win)
            return

        frame_idx = 0
        gz_crop = tuple(int(v) for v in self.args.gz_crop.split(","))  # left,top,right,bottom
        rv_crop = tuple(int(v) for v in self.args.rv_crop.split(","))

        while not self.stop_capture and not rospy.is_shutdown():
            if not self.recording:
                time.sleep(0.02)
                continue
            t_wall = time.time()
            gl, gt, gr, gb = gz_crop
            rl, rt, rr, rb = rv_crop

            try:
                img_gz = grab_window_rgb(gz_win, gl, gt, gr, gb)
                img_rv = grab_window_rgb(rv_win, rl, rt, rr, rb)
            except Exception as exc:
                rospy.logwarn_throttle(2.0, "[recorder] grab_window_rgb error: %s", exc)
                time.sleep(0.02)
                continue
            if img_gz is None or img_rv is None:
                time.sleep(0.02)
                continue

            with self.lock:
                st = self.sim_time
                p = tuple(self.pos.tolist())
                spd = float(np.linalg.norm(self.vel))
                phase = self.phase_label
                g_str = f"({self.active_goal[0]:.1f}, {self.active_goal[1]:.1f}, {self.active_goal[2]:.1f})"

            # Resize both panes to 956x920 and compose side-by-side (saved as fast JPEG Q=92)
            pane_w, pane_h = 956, 920
            gz_r = fit_crop_resize(img_gz, pane_w, pane_h)
            rv_r = fit_crop_resize(img_rv, pane_w, pane_h)

            raw_bgr = np.zeros((pane_h, 1920, 3), dtype=np.uint8)
            raw_bgr[:, :pane_w] = cv2.cvtColor(gz_r, cv2.COLOR_RGB2BGR)
            raw_bgr[:, pane_w : pane_w + 8] = (30, 36, 46)
            raw_bgr[:, pane_w + 8 : pane_w + 8 + pane_w] = cv2.cvtColor(rv_r, cv2.COLOR_RGB2BGR)

            fpath = os.path.join(self.tmp_dir, f"f_{frame_idx:06d}.jpg")
            cv2.imwrite(fpath, raw_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
            self.frames_meta.append((st, fpath, p, spd, phase, g_str))
            frame_idx += 1

            elapsed = time.time() - t_wall
            sleep_dt = max(0.0, (1.0 / self.args.capture_hz) - elapsed)
            if sleep_dt > 0:
                time.sleep(sleep_dt)

    def render_video(self):
        if len(self.frames_meta) < 5:
            raise RuntimeError("Too few captured frames to render video.")

        out_path = self.args.output
        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)

        # Sort by simulation time & deduplicate strictly non-decreasing timestamps
        meta = sorted(self.frames_meta, key=lambda x: x[0])
        t0 = meta[0][0]
        t1 = meta[-1][0]
        sim_dur = max(1.0, t1 - t0)
        fps = float(self.args.fps)
        n_out = int(round(sim_dur * fps / self.args.speed))

        rospy.loginfo(
            "[recorder] Encoding %d output frames (sim_dur=%.2fs, speed=%.2fx, fps=%.0f) from %d captured frames -> %s",
            n_out,
            sim_dur,
            self.args.speed,
            fps,
            len(meta),
            out_path,
        )

        header_h = 68
        pane_h = 920
        canvas_w = 1920
        canvas_h = header_h + pane_h  # 988 (even for H.264!)

        font_title = load_font(FONT_BOLD_CANDIDATES, 22)
        font_sub = load_font(FONT_REG_CANDIDATES, 17)
        font_badge = load_font(FONT_BOLD_CANDIDATES, 18)

        fourcc = cv2.VideoWriter_fourcc(*"avc1")
        writer = cv2.VideoWriter(out_path, fourcc, fps, (canvas_w, canvas_h))
        if not writer.isOpened():
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            writer = cv2.VideoWriter(out_path, fourcc, fps, (canvas_w, canvas_h))

        sim_ts = np.array([m[0] for m in meta], dtype=np.float64)
        preview_indices = {int(n_out * f) for f in (0.05, 0.30, 0.58, 0.85, 0.96)}
        preview_dir = os.path.join(os.path.dirname(os.path.abspath(out_path)), "previews")
        os.makedirs(preview_dir, exist_ok=True)

        cached_idx = -1
        cached_pane = None

        for k in range(n_out):
            target_t = t0 + (k / fps) * self.args.speed
            idx = int(np.searchsorted(sim_ts, target_t))
            if idx >= len(meta):
                idx = len(meta) - 1
            elif idx > 0 and abs(sim_ts[idx - 1] - target_t) < abs(sim_ts[idx] - target_t):
                idx = idx - 1

            st, fpath, pos, spd, phase, g_str = meta[idx]
            if idx != cached_idx:
                cached_pane = cv2.imread(fpath)
                cached_idx = idx

            # Build crisp top presentation header via PIL
            hdr = Image.new("RGB", (canvas_w, header_h), (24, 31, 42))
            draw = ImageDraw.Draw(hdr)
            # Subtle divider lines
            draw.line([(960, 10), (960, header_h - 10)], fill=(65, 78, 98), width=2)
            draw.line([(0, header_h - 1), (canvas_w, header_h - 1)], fill=(56, 130, 210), width=2)

            # Left pane label
            draw.text((22, 10), "Gazebo Classic  |  PX4 SITL 真实动力学（跟随视角）", fill=(242, 246, 252), font=font_title)
            draw.text(
                (22, 41),
                f"阶段: {phase}   目标点: {g_str}",
                fill=(130, 205, 255),
                font=font_sub,
            )

            # Right pane label + live 3D telemetry
            draw.text((982, 10), "RViz  |  OM-IPC 流形 MPC 3D 规划与安全走廊 (SFC)", fill=(242, 246, 252), font=font_title)
            rel_t = st - t0
            telem = (
                f"t = {rel_t:5.1f} s    "
                f"Pos = ({pos[0]:5.2f}, {pos[1]:5.2f}, {pos[2]:4.2f}) m    "
                f"|v| = {spd:4.2f} m/s"
            )
            draw.text((982, 41), telem, fill=(145, 235, 165), font=font_badge)

            hdr_bgr = cv2.cvtColor(np.array(hdr), cv2.COLOR_RGB2BGR)
            frame = np.vstack([hdr_bgr, cached_pane])
            writer.write(frame)

            if k in preview_indices:
                p_img = os.path.join(preview_dir, f"frame_{k:04d}.jpg")
                cv2.imwrite(p_img, frame, [int(cv2.IMWRITE_JPEG_QUALITY), 90])

        writer.release()
        shutil.rmtree(self.tmp_dir, ignore_errors=True)
        rospy.loginfo("[recorder] Saved video: %s (%.1f s @ %.0f FPS)", out_path, n_out / fps, fps)

    def wait_sim_seconds(self, sec):
        with self.lock:
            start = self.sim_time
        while not rospy.is_shutdown():
            with self.lock:
                if self.sim_time - start >= sec:
                    return
            time.sleep(0.05)

    def run(self):
        self.wait_and_tile_windows()

        rospy.loginfo("[recorder] Waiting for OFFBOARD + armed + hover takeoff...")
        deadline = time.time() + 45.0
        while time.time() < deadline and not rospy.is_shutdown():
            with self.lock:
                ready = (
                    self.has_clock
                    and self.has_odom
                    and self.state.armed
                    and self.state.mode == "OFFBOARD"
                    and self.pos[2] > 0.90
                )
            if ready:
                break
            time.sleep(0.1)

        if not ready:
            raise RuntimeError("Drone did not reach OFFBOARD takeoff hover in time.")

        # Re-raise both windows cleanly right before starting capture
        move_resize_raise_x11(self.gz_wid, 72, 36, 922, 980)
        move_resize_raise_x11(self.rv_wid, 996, 36, 922, 980)
        time.sleep(0.5)

        cap_thread = threading.Thread(target=self.capture_loop, daemon=True)
        cap_thread.start()

        with self.lock:
            self.phase_label = "起点悬停 (0.0, 0.0, 1.2)"
            self.active_goal = (0.0, 0.0, 1.2)
            self.recording = True

        self.wait_sim_seconds(2.0)

        stage_names = [
            "目标1: 绕柱 + 爬升跨越低墙",
            "目标2: 俯冲钻越高空横梁 + 绕柱",
            "目标3: 二次爬升跨墙 + 高空悬停",
        ]

        for idx, (gx, gy, gz) in enumerate(self.goals):
            label = stage_names[idx] if idx < len(stage_names) else f"目标 {idx + 1}"
            with self.lock:
                self.goal_idx = idx + 1
                self.active_goal = (gx, gy, gz)
                self.phase_label = label
            rospy.loginfo("[recorder] Sending %s -> (%.2f, %.2f, %.2f)", label, gx, gy, gz)
            self.send_goal(gx, gy, gz)

            with self.lock:
                leg_start_t = self.sim_time
            arrived_t = None
            while not rospy.is_shutdown():
                with self.lock:
                    cur_t = self.sim_time
                    dist = float(np.linalg.norm(self.pos - np.array([gx, gy, gz])))
                    spd = float(np.linalg.norm(self.vel))
                if arrived_t is None and dist < 0.42 and spd < 0.30 and (cur_t - leg_start_t) > 1.5:
                    arrived_t = cur_t
                    rospy.loginfo("[recorder] Goal %d reached at sim_t=%.2f (dist=%.2f)", idx + 1, cur_t, dist)
                if arrived_t is not None and (cur_t - arrived_t) >= (3.0 if idx == len(self.goals) - 1 else 1.8):
                    break
                if (cur_t - leg_start_t) >= self.args.leg_timeout:
                    rospy.logwarn("[recorder] Goal %d timeout at dist=%.2f", idx + 1, dist)
                    break
                time.sleep(0.05)

        with self.lock:
            self.recording = False
        self.stop_capture = True
        cap_thread.join(timeout=3.0)

        self.render_video()


def main():
    parser = argparse.ArgumentParser(description="Record side-by-side Gazebo + RViz OM-IPC 3D demo video.")
    parser.add_argument(
        "--goals",
        default="6.2,-0.8,2.2;11.2,0.9,1.0;15.0,-0.7,2.3",
        help="Semicolon-separated 3D goals 'x,y,z;x,y,z;...'",
    )
    parser.add_argument(
        "--output",
        default="/home/nan/OM-IPC_ws/videos/om_ipc_3d_gazebo_rviz_demo.mp4",
        help="Output MP4 path",
    )
    parser.add_argument("--fps", type=float, default=30.0, help="Output video FPS")
    parser.add_argument("--speed", type=float, default=1.0, help="Playback speed relative to sim time (1.0 = real time)")
    parser.add_argument("--capture-hz", type=float, default=20.0, help="Screen capture rate (Hz)")
    parser.add_argument("--leg-timeout", type=float, default=18.0, help="Max sim seconds per waypoint")
    parser.add_argument("--gz-crop", default="274,64,18,36", help="Gazebo crop left,top,right,bottom px")
    parser.add_argument("--rv-crop", default="4,68,4,28", help="RViz crop left,top,right,bottom px")
    args = parser.parse_args(rospy.myargv()[1:])

    rospy.init_node("om_ipc_demo_recorder", anonymous=True)
    rec = DemoRecorder(args)
    rec.run()


if __name__ == "__main__":
    main()
