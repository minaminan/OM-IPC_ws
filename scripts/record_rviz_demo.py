#!/usr/bin/env python3
"""Record a crisp single-window RViz presentation video for OM-IPC simulations.

Features:
- Captures the RViz X11 window directly via GdkX11 XComposite (immune to window occlusion).
- Sends a sequence of 3D waypoints to /goal and waits for clean arrival + hover at each point.
- Resamples captured frames onto uniform 30 FPS real time and encodes a 1920x1080 H.264 MP4
  with a clean presentation header and live 3D telemetry bar.
"""

import argparse
import ctypes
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
from nav_msgs.msg import Odometry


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


def find_x11_window(pattern):
    out = subprocess.check_output(["xwininfo", "-tree", "-root"], text=True, errors="replace")
    rx = re.compile(
        r'^\s*(0x[0-9a-fA-F]+)\s+"([^"]*)":.*?\s+(\d+)x(\d+)\+(-?\d+)\+(-?\d+)',
        re.MULTILINE,
    )
    matches = []
    for m in rx.finditer(out):
        wid_hex, title, w, h, _x, _y = m.groups()
        if re.search(pattern, title):
            if int(w) >= 400 and int(h) >= 400:
                matches.append((int(w) * int(h), int(wid_hex, 16), title))
    if not matches:
        return None, None
    matches.sort(reverse=True)
    return matches[0][1], matches[0][2]


def move_resize_raise_x11(wid, x, y, w, h):
    libx11 = ctypes.cdll.LoadLibrary("libX11.so.6")
    libx11.XOpenDisplay.restype = ctypes.c_void_p
    libx11.XOpenDisplay.argtypes = [ctypes.c_char_p]
    libx11.XDefaultRootWindow.restype = ctypes.c_ulong
    libx11.XDefaultRootWindow.argtypes = [ctypes.c_void_p]
    libx11.XInternAtom.restype = ctypes.c_ulong
    libx11.XInternAtom.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
    libx11.XMoveResizeWindow.argtypes = [
        ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_int, ctypes.c_uint, ctypes.c_uint
    ]
    libx11.XRaiseWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
    libx11.XMapRaised.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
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
        ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_long, ctypes.POINTER(XEvent)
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
        mask = (1 << 19) | (1 << 20)

        ev = XEvent()
        ev.xclient.type = 33
        ev.xclient.window = wid
        ev.xclient.message_type = net_wm_state
        ev.xclient.format = 32
        ev.xclient.data[0] = 0
        ev.xclient.data[1] = max_v
        ev.xclient.data[2] = max_h
        ev.xclient.data[3] = 2
        libx11.XSendEvent(dpy, root, 0, mask, ctypes.byref(ev))

        libx11.XMapRaised(dpy, wid)
        libx11.XMoveResizeWindow(dpy, wid, int(x), int(y), int(w), int(h))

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


class RvizRecorder:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.pos = np.zeros(3, dtype=np.float64)
        self.vel = np.zeros(3, dtype=np.float64)
        self.has_odom = False
        self.phase_label = "起点悬停"
        self.active_goal = (0.0, 0.0, 1.0)
        self.recording = False
        self.stop_capture = False

        self.goals = parse_goals(args.goals)
        self.labels = [s.strip() for s in args.labels.split(";")] if args.labels else []
        self.goal_pub = rospy.Publisher("/goal", PoseStamped, queue_size=2, latch=False)
        rospy.Subscriber(args.odom_topic, Odometry, self.odom_cb, queue_size=10)

        self.tmp_dir = tempfile.mkdtemp(prefix="om_ipc_rviz_")
        self.frames_meta = []
        self.rv_wid = None

    def odom_cb(self, msg):
        with self.lock:
            p = msg.pose.pose.position
            v = msg.twist.twist.linear
            self.pos[:] = (p.x, p.y, p.z)
            self.vel[:] = (v.x, v.y, v.z)
            self.has_odom = True

    def wait_and_size_rviz(self):
        rospy.loginfo("[rviz_rec] Waiting for RViz window...")
        deadline = time.time() + 30.0
        while time.time() < deadline and not rospy.is_shutdown():
            self.rv_wid, title = find_x11_window(r"RViz")
            if self.rv_wid:
                rospy.loginfo("[rviz_rec] Found RViz window: %s (%s)", hex(self.rv_wid), title)
                break
            time.sleep(0.3)
        if not self.rv_wid:
            raise RuntimeError("Could not find RViz window")
        for _ in range(3):
            move_resize_raise_x11(self.rv_wid, 74, 36, 1840, 1000)
            time.sleep(0.3)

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
        rv_win = GdkX11.X11Window.foreign_new_for_display(gdk_dpy, self.rv_wid)
        if rv_win is None:
            rospy.logerr("[rviz_rec] Failed to bind GdkX11 RViz window")
            return
        rl, rt, rr, rb = (int(v) for v in self.args.rv_crop.split(","))
        frame_idx = 0
        pane_w, pane_h = 1920, 1012  # + 68 header = 1920x1080 exact Full HD!

        while not self.stop_capture and not rospy.is_shutdown():
            if not self.recording:
                time.sleep(0.015)
                continue
            t_now = time.time()
            try:
                img_rv = grab_window_rgb(rv_win, rl, rt, rr, rb)
            except Exception as exc:
                rospy.logwarn_throttle(2.0, "[rviz_rec] capture error: %s", exc)
                time.sleep(0.02)
                continue
            if img_rv is None:
                time.sleep(0.02)
                continue

            with self.lock:
                p = tuple(self.pos.tolist())
                spd = float(np.linalg.norm(self.vel))
                phase = self.phase_label
                g_str = f"({self.active_goal[0]:.1f}, {self.active_goal[1]:.1f}, {self.active_goal[2]:.1f})"

            rv_r = fit_crop_resize(img_rv, pane_w, pane_h)
            bgr = cv2.cvtColor(rv_r, cv2.COLOR_RGB2BGR)
            fpath = os.path.join(self.tmp_dir, f"f_{frame_idx:06d}.jpg")
            cv2.imwrite(fpath, bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 93])
            self.frames_meta.append((t_now, fpath, p, spd, phase, g_str))
            frame_idx += 1

            sleep_dt = max(0.0, (1.0 / self.args.capture_hz) - (time.time() - t_now))
            if sleep_dt > 0:
                time.sleep(sleep_dt)

    def render_video(self):
        if len(self.frames_meta) < 5:
            raise RuntimeError("Too few captured frames.")
        out_path = self.args.output
        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)

        meta = self.frames_meta
        t0, t1 = meta[0][0], meta[-1][0]
        dur = max(1.0, t1 - t0)
        fps = float(self.args.fps)
        n_out = int(round(dur * fps / self.args.speed))

        rospy.loginfo(
            "[rviz_rec] Encoding %d frames (dur=%.2fs @ %.0f FPS) from %d raw captures -> %s",
            n_out, dur, fps, len(meta), out_path,
        )

        header_h = 68
        canvas_w, canvas_h = 1920, 1080

        font_title = load_font(FONT_BOLD_CANDIDATES, 23)
        font_sub = load_font(FONT_REG_CANDIDATES, 18)
        font_badge = load_font(FONT_BOLD_CANDIDATES, 19)

        fourcc = cv2.VideoWriter_fourcc(*"avc1")
        writer = cv2.VideoWriter(out_path, fourcc, fps, (canvas_w, canvas_h))
        if not writer.isOpened():
            fourcc = cv2.VideoWriter_fourcc(*"mp4v")
            writer = cv2.VideoWriter(out_path, fourcc, fps, (canvas_w, canvas_h))

        ts_arr = np.array([m[0] for m in meta], dtype=np.float64)
        preview_indices = {int(n_out * f) for f in (0.04, 0.25, 0.50, 0.75, 0.96)}
        preview_dir = os.path.join(os.path.dirname(os.path.abspath(out_path)), "forest_previews")
        os.makedirs(preview_dir, exist_ok=True)

        cached_idx, cached_pane = -1, None
        for k in range(n_out):
            target_t = t0 + (k / fps) * self.args.speed
            idx = int(np.searchsorted(ts_arr, target_t))
            if idx >= len(meta):
                idx = len(meta) - 1
            elif idx > 0 and abs(ts_arr[idx - 1] - target_t) < abs(ts_arr[idx] - target_t):
                idx -= 1

            st, fpath, pos, spd, phase, g_str = meta[idx]
            if idx != cached_idx:
                cached_pane = cv2.imread(fpath)
                cached_idx = idx

            hdr = Image.new("RGB", (canvas_w, header_h), (24, 31, 42))
            draw = ImageDraw.Draw(hdr)
            draw.line([(0, header_h - 1), (canvas_w, header_h - 1)], fill=(56, 130, 210), width=2)

            draw.text((24, 10), self.args.title, fill=(242, 246, 252), font=font_title)
            draw.text((24, 41), f"阶段: {phase}    目标点: {g_str}", fill=(130, 205, 255), font=font_sub)

            rel_t = st - t0
            telem = (
                f"t = {rel_t:5.1f} s    "
                f"Pos = ({pos[0]:6.2f}, {pos[1]:6.2f}, {pos[2]:4.2f}) m    "
                f"|v| = {spd:4.2f} m/s"
            )
            draw.text((1120, 24), telem, fill=(145, 235, 165), font=font_badge)

            hdr_bgr = cv2.cvtColor(np.array(hdr), cv2.COLOR_RGB2BGR)
            pane = cached_pane.copy()
            # Draw subtle translucent legend pill at bottom-left for report clarity
            items = [
                ((16, 180, 55), "实际轨迹"),
                ((255, 120, 0), "MPC 预测"),
                ((165, 65, 65), "安全走廊 (SFC)"),
                ((26, 108, 188), "局部激光雷达"),
                ((145, 160, 178), "全局林地(220障碍)"),
                ((235, 50, 50), "局部目标"),
            ]
            leg_x, leg_y, leg_w, leg_h = 20, pane.shape[0] - 48, 700, 34
            # Measure exact width once (compatible with Pillow 7.0+ and 10+)
            def _tw(dr, s):
                if hasattr(dr, "textbbox"):
                    bb = dr.textbbox((0, 0), s, font=font_sub)
                    return bb[2] - bb[0]
                return dr.textsize(s, font=font_sub)[0]

            tmp_im = Image.new("RGB", (1000, leg_h), (0, 0, 0))
            tmp_draw = ImageDraw.Draw(tmp_im)
            cx = 16
            for _col, txt in items:
                cx += 18 + _tw(tmp_draw, txt) + 22
            leg_w = min(pane.shape[1] - 40, cx - 6)
            roi = pane[leg_y : leg_y + leg_h, leg_x : leg_x + leg_w]
            overlay = np.full_like(roi, (36, 28, 22), dtype=np.uint8)
            pane[leg_y : leg_y + leg_h, leg_x : leg_x + leg_w] = cv2.addWeighted(
                roi, 0.20, overlay, 0.80, 0
            )
            leg_pil = Image.fromarray(
                cv2.cvtColor(pane[leg_y : leg_y + leg_h, leg_x : leg_x + leg_w], cv2.COLOR_BGR2RGB)
            )
            ldraw = ImageDraw.Draw(leg_pil)
            cx = 16
            for col, txt in items:
                ldraw.ellipse([cx, 11, cx + 12, 23], fill=col)
                cx += 18
                ldraw.text((cx, 5), txt, fill=(240, 244, 250), font=font_sub)
                cx += _tw(ldraw, txt) + 22
            pane[leg_y : leg_y + leg_h, leg_x : leg_x + leg_w] = cv2.cvtColor(
                np.array(leg_pil), cv2.COLOR_RGB2BGR
            )
            frame = np.vstack([hdr_bgr, pane])
            writer.write(frame)

            if k in preview_indices:
                cv2.imwrite(
                    os.path.join(preview_dir, f"forest_{k:04d}.jpg"),
                    frame,
                    [int(cv2.IMWRITE_JPEG_QUALITY), 92],
                )

        writer.release()
        shutil.rmtree(self.tmp_dir, ignore_errors=True)
        rospy.loginfo("[rviz_rec] Saved video: %s (%.1f s @ %.0f FPS)", out_path, n_out / fps, fps)

    def run(self):
        self.wait_and_size_rviz()
        rospy.loginfo("[rviz_rec] Waiting for odometry...")
        deadline = time.time() + 20.0
        while time.time() < deadline and not rospy.is_shutdown():
            with self.lock:
                if self.has_odom:
                    break
            time.sleep(0.1)
        if not self.has_odom:
            raise RuntimeError("No odometry received.")

        time.sleep(1.5)  # let map pointcloud + RViz fully paint

        cap_thread = threading.Thread(target=self.capture_loop, daemon=True)
        cap_thread.start()

        with self.lock:
            self.phase_label = "起点悬停 (0.0, 0.0, 1.0)"
            self.active_goal = (0.0, 0.0, 1.0)
            self.recording = True

        time.sleep(1.5)

        for idx, (gx, gy, gz) in enumerate(self.goals):
            label = self.labels[idx] if idx < len(self.labels) else f"目标点 {idx + 1}"
            with self.lock:
                self.active_goal = (gx, gy, gz)
                self.phase_label = label
            rospy.loginfo("[rviz_rec] Sending %s -> (%.2f, %.2f, %.2f)", label, gx, gy, gz)
            self.send_goal(gx, gy, gz)

            leg_start = time.time()
            arrived_t = None
            while not rospy.is_shutdown():
                with self.lock:
                    dist = float(np.linalg.norm(self.pos - np.array([gx, gy, gz])))
                    spd = float(np.linalg.norm(self.vel))
                now = time.time()
                elapsed = now - leg_start
                if arrived_t is None and (
                    (dist < 0.50 and spd < 0.30 and elapsed > 1.5)
                    or (dist < 1.80 and spd < 0.08 and elapsed > 4.0)
                ):
                    arrived_t = now
                    rospy.loginfo("[rviz_rec] Goal %d reached in %.2fs (dist=%.2f)", idx + 1, elapsed, dist)
                if arrived_t is not None and (now - arrived_t) >= (2.2 if idx == len(self.goals) - 1 else 1.2):
                    break
                if elapsed >= self.args.leg_timeout:
                    rospy.logwarn("[rviz_rec] Goal %d timeout (dist=%.2f)", idx + 1, dist)
                    break
                time.sleep(0.05)

        with self.lock:
            self.recording = False
        self.stop_capture = True
        cap_thread.join(timeout=3.0)
        self.render_video()


def main():
    parser = argparse.ArgumentParser(description="Record full-HD single-window RViz demo video.")
    parser.add_argument("--goals", default="0.0,15.0,1.8;9.0,2.0,1.0;0.0,-15.0,2.0")
    parser.add_argument(
        "--labels",
        default="目标1: 穿越密集树林与曲枝;目标2: 斜向降高穿林;目标3: 长距爬升返林悬停",
    )
    parser.add_argument(
        "--title",
        default="OM-IPC 流形 MPC + 安全走廊 (SFC)  |  复杂随机林地 3D 避障（140 圆柱 + 80 曲枝）",
    )
    parser.add_argument("--odom-topic", default="/lidar_slam/odom")
    parser.add_argument(
        "--output",
        default="/home/nan/OM-IPC_ws/videos/om_ipc_dense_forest_rviz_demo.mp4",
    )
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--capture-hz", type=float, default=25.0)
    parser.add_argument("--leg-timeout", type=float, default=16.0)
    parser.add_argument("--rv-crop", default="4,68,4,28")
    args = parser.parse_args(rospy.myargv()[1:])

    rospy.init_node("om_ipc_rviz_recorder", anonymous=True)
    RvizRecorder(args).run()


if __name__ == "__main__":
    main()
