"""Cam1 标定台。打开只恢复会话，用户选择串口并点动后才控制设备。"""
from __future__ import annotations

import csv
import hashlib
import io
import json
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import math
import os
import re
import shutil
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

# ---------------------------------------------------------------- 解释器自检
# 这台机器上 VS Code 默认挑的是 C:\Python314（干净装、没有 numpy），
# 而 numpy / Pillow 装在 C:\Program Files\Python312。点右上角 ▶ 时 VS Code
# 用的是"当前选中的解释器"，所以这里自己兜一层：如果当前解释器缺库，
# 就换一个能 import numpy+Pillow 的解释器把自己重新启动一遍。
# 这样无论 ▶ 用的是哪一个 python，结果都是同一个。
_BOOT_ENV = "COORD_GUI_BOOTSTRAPPED"


def _python_candidates() -> list[str]:
    out = []
    for candidate in (sys.executable,
                      r"C:\Program Files\Python312\python.exe",
                      r"C:\Python312\python.exe",
                      shutil.which("python"),
                      shutil.which("python3")):
        if not candidate:
            continue
        if not (candidate == sys.executable or Path(candidate).exists()
                or candidate in ("python", "python3")):
            continue
        resolved = str(Path(candidate).resolve()) if Path(candidate).exists() else candidate
        if resolved.lower() not in {item.lower() for item in out}:
            out.append(resolved)
    return out


def _has_deps(python: str) -> bool:
    """用退出码判断，不开管道（沙箱里也能跑）。"""
    try:
        return subprocess.call([python, "-c", "import numpy, PIL"],
                               stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL) == 0
    except OSError:
        return False


def _ensure_deps() -> None:
    try:
        import numpy  # noqa: F401
        import PIL    # noqa: F401
        return
    except ImportError:
        pass
    if os.environ.get(_BOOT_ENV):
        print("缺少依赖：numpy / Pillow。\n装一下就能跑：python -m pip install numpy pillow",
              file=sys.stderr)
        raise SystemExit(2)
    for candidate in _python_candidates()[1:]:
        if _has_deps(candidate):
            env = dict(os.environ)
            env[_BOOT_ENV] = "1"
            print(f"[启动] 当前解释器缺少 numpy/Pillow，改用 {candidate}")
            raise SystemExit(subprocess.call([candidate, str(Path(__file__).resolve())] +
                                             sys.argv[1:], env=env))
    print("找不到装有 numpy + Pillow 的 Python。\n"
          "装一下：python -m pip install numpy pillow", file=sys.stderr)
    raise SystemExit(2)


_ensure_deps()

import tkinter as tk  # noqa: E402
from tkinter import filedialog, messagebox, simpledialog, ttk  # noqa: E402

import numpy as np  # noqa: E402
from PIL import Image, ImageTk  # noqa: E402

import corexy_panel as ui

TOOL_DIR = Path(__file__).resolve().parent
FW_DIR = TOOL_DIR.parent                      # main/
CONFIG_H = FW_DIR / "src" / "config.h"
CAPTURES = TOOL_DIR / "captures"
ARCHIVE_DIR = TOOL_DIR / "archive"
SESSION_PATH = TOOL_DIR / "session.json"

CAMERA = "10.101.47.1:8765"
TRAVEL_FALLBACK = (162.0, 200.0)              # 只在 config.h 解析失败时用
CORNER_NAMES = ("左上", "右上", "右下", "左下")

# 界面字号：默认 12，可以在「帮助 → 字号」里改，存在 session.json 里。
FONT_FAMILY = "Microsoft YaHei UI"
DEFAULT_FONT_SIZE = 12
FONT_MIN, FONT_MAX = 9, 30


def apply_fonts(root, size: int):
    """把 Tk 的默认字体和 ttk 控件字体一起换掉——菜单、按钮、标签都会跟着变。"""
    import tkinter.font as tkfont
    for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont",
                 "TkCaptionFont", "TkSmallCaptionFont"):
        try:
            tkfont.nametofont(name).configure(size=size, family=FONT_FAMILY)
        except Exception:                                     # noqa: BLE001
            pass
    style = ttk.Style(root)
    for widget in ("TButton", "TLabel", "TCheckbutton", "TLabelframe.Label", "TEntry"):
        style.configure(widget, font=(FONT_FAMILY, size))
    root.option_add("*Font", (FONT_FAMILY, size))


# ---------------------------------------------------------------- 固件参数
def fw_ok(fw):
    return fw.get("origin") is not None and fw.get("plane") is not None


def fw_estimate(fw, u, v):
    """按主控同一公式（geometry.cpp）：du=u-originU, dv=v-originV, d=1+H20·du+H21·dv。"""
    if not fw_ok(fw):
        return None
    u0, v0 = fw["origin"]
    h = fw["plane"]
    du, dv = u - u0, v - v0
    d = 1.0 + h[2][0] * du + h[2][1] * dv
    if d <= 1e-6:
        return None
    return ((h[0][0] * du + h[0][1] * dv) / d, (h[1][0] * du + h[1][1] * dv) / d)


def read_firmware_map():
    """读当前主控映射（config.h 的 cam1OriginU/V + cam1Plane 单应），不另存系数。"""
    result = {"path": CONFIG_H, "origin": None, "plane": None, "error": None}
    try:
        text = CONFIG_H.read_text(encoding="utf-8", errors="replace")
    except OSError as exc:
        result["error"] = f"读不到 {CONFIG_H}: {exc}"
        return result
    origin = re.search(r"cam1OriginU\s*=\s*([-+0-9.eE]+)f?\s*,\s*"
                       r"cam1OriginV\s*=\s*([-+0-9.eE]+)f?", text)
    if not origin:
        result["error"] = "config.h 里找不到 cam1OriginU / cam1OriginV"
        return result
    block = re.search(r"cam1Plane\s*\[\s*3\s*\]\s*\[\s*2\s*\]\s*=\s*\{(.*?)\}\s*;",
                      text, re.S)
    if not block:
        result["error"] = "config.h 里找不到 cam1Plane[3][2]"
        return result
    values = [float(x) for x in re.findall(
        r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?", block.group(1))]
    if len(values) != 6:
        result["error"] = f"cam1Plane 应含 6 个数，实际 {len(values)} 个"
        return result
    result["origin"] = (float(origin.group(1)), float(origin.group(2)))
    result["plane"] = [values[0:2], values[2:4], values[4:6]]
    return result


def read_travel():
    """读 config.h 的行程上限（unit 0.1 mm）。"""
    try:
        text = CONFIG_H.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return TRAVEL_FALLBACK, False
    found = []
    for name in ("defaultXMaxTenths", "defaultYMaxTenths"):
        match = re.search(re.escape(name) + r"\s*=\s*(-?\d+)", text)
        if not match:
            return TRAVEL_FALLBACK, False
        found.append(int(match.group(1)) / 10.0)
    return (found[0], found[1]), True


def apply_affine(coeffs, u, v):
    a, b, c = coeffs
    return a * u + b * v + c


# ---------------------------------------------------------------- 相机
def tcp_probe(host: str, port: int, timeout=1.5):
    import socket
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True, "ok"
    except OSError as exc:
        return False, str(exc)


def local_ipv4():
    import socket
    found = []
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            address = info[4][0]
            if address not in found:
                found.append(address)
    except OSError:
        pass
    return found


def camera_network_report():
    """给"连不上相机"一个能直接照做的判断，而不是干等超时。"""
    host = CAMERA.split(":")[0]
    web_ok, web_why = tcp_probe(host, 8765)
    ssh_ok, ssh_why = tcp_probe(host, 22)
    lines = [f"目标：{host}（相机 USB 网络）", f"本机 IPv4：{', '.join(local_ipv4()) or '取不到'}", ""]
    if web_ok:
        lines += ["8765 诊断口：通", "→ 相机在线、诊断口在跑。直接再点一次「从相机获取照片」。"]
    elif ssh_ok:
        lines += ["8765 诊断口：不通", "22 SSH：通（相机本身在线）",
                  "→ 相机在，但诊断口没起来：确认相机应用在跑（debug 服务随应用启动），",
                  "  或应用里 debug 的 enabled 被关掉了。"]
    else:
        lines += ["8765 诊断口：不通", "22 SSH：不通",
                  f"  ({web_why})",
                  "→ 本机没有 10.101.47.x 的网卡，或者相机没上电。",
                  "  1) 插上 MaixCAM2 的 USB 线（那是它的网络口，不是串口）；",
                  "  2) 等 10 秒，Windows 里会多一个“以太网 x / UsbNcm Host Device”；",
                  "  3) 再点这个检查；还是不通就看设备有没有上电、应用有没有在运行。"]
    return "\n".join(lines)


def http_get(path: str, timeout=4.0):
    with urllib.request.urlopen(f"http://{CAMERA}{path}", timeout=timeout) as response:
        return response.read(), dict(response.headers)


def http_post(path: str, timeout=4.0):
    request = urllib.request.Request(f"http://{CAMERA}{path}", data=b"", method="POST")
    with urllib.request.urlopen(request, timeout=timeout) as response:
        return json.loads(response.read().decode("utf-8"))


# ---------------------------------------------------------------- 拟合
def fit_affine(samples):
    """至少 3 个不共线的 (u,v)->(X,Y) 样本，最小二乘。返回 None 表示不够。"""
    if len(samples) < 3:
        return None
    u = np.array([s["u"] for s in samples], dtype=float)
    v = np.array([s["v"] for s in samples], dtype=float)
    x = np.array([s["x"] for s in samples], dtype=float)
    y = np.array([s["y"] for s in samples], dtype=float)
    design = np.column_stack([u, v, np.ones_like(u)])
    if np.linalg.matrix_rank(design) < 3:
        return None                       # 共线，仿射无唯一解
    cx, *_ = np.linalg.lstsq(design, x, rcond=None)
    cy, *_ = np.linalg.lstsq(design, y, rcond=None)
    rows = []
    for i in range(len(samples)):
        px = float(design[i] @ cx)
        py = float(design[i] @ cy)
        rows.append({"dx": px - x[i], "dy": py - y[i]})
    return {"coeffs_x": tuple(float(c) for c in cx),
            "coeffs_y": tuple(float(c) for c in cy),
            "rows": rows}


# ---------------------------------------------------------------- 主窗口
class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("MaixCam2   /   CoreXY  坐标标定台")
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.camera_task = None
        self.batch = datetime.now().strftime("%Y%m%d-%H%M%S")
        self.frame_file = ""
        self._frame_data = None

        self.image: Image.Image | None = None
        self.image_path: Path | None = None
        self.meta: dict = {}
        self.corners: list[list[float]] = []          # 最多 4 个 [u, v]
        self.corner_mm: list[list[float] | None] = [None] * 4
        self.samples: list[dict] = []
        self.mode = "idle"                             # idle / corner / object / query
        self.marker: tuple[float, float] | None = None  # 最后一次点击（图像坐标）
        self.picked: dict | None = None                 # 选中的检测框
        self.drag_index = -1
        self.scale = 1.0
        self.offset = (0.0, 0.0)
        self._photo = None

        saved = self._read_session()[0] or {}
        window = saved.get("window") or {}
        self.always_on_top = bool(window.get("always_on_top", False))
        self.auto_raise = False  # 避免用户切换软件后被抢走键盘焦点
        self._apply_window_geometry(window.get("geometry"))

        self.fw = read_firmware_map()
        self.travel, self.travel_from_fw = read_travel()
        self.font_size = self._saved_font_size()

        ui.theme(self, self.font_size)
        apply_fonts(self, self.font_size)
        self._build_menu()
        self._build_layout()
        self._load_session()

        self.attributes("-topmost", self.always_on_top)
        self.after(1000, self.watch_minimized)

    # ------------------------------------------------------------ 窗口位置/置顶
    def _apply_window_geometry(self, geometry):
        """恢复上次的位置，但要保证整窗落在当前屏幕内（显示器换过也不至于跑到屏幕外）。"""
        screen_w = self.winfo_screenwidth()
        screen_h = self.winfo_screenheight()
        width, height, x, y = 1280, 820, None, None
        if geometry:
            match = re.match(r"(\d+)x(\d+)([+-]\d+)([+-]\d+)", str(geometry))
            if match:
                width, height = int(match.group(1)), int(match.group(2))
                x, y = int(match.group(3)), int(match.group(4))
        width = min(width, screen_w - 40)
        height = min(height, screen_h - 80)
        if x is None:
            x = max(0, (screen_w - width) // 2)
            y = max(0, (screen_h - height) // 2)
        x = min(max(0, x), max(0, screen_w - width - 10))
        y = min(max(0, y), max(0, screen_h - height - 40))
        self.minsize(min(screen_w - 40, 990), min(screen_h - 90, 590))
        self.geometry(f"{width}x{height}+{x}+{y}")

    def raise_window(self):
        try:
            self.deiconify()
            self.state("normal")
            self.lift()
            self.canvas.focus_set()
            self.attributes("-topmost", True)
            self.after(150, lambda: self.attributes("-topmost", self.always_on_top))
        except Exception:                                    # noqa: BLE001
            pass

    def watch_minimized(self):
        if self.auto_raise and not self.controls.link and self.state() == "iconic":
            self.status("检测到窗口被最小化，已自动恢复（「窗口」菜单里可以关掉这个行为）")
            self.raise_window()
        self.after(1000, self.watch_minimized)

    def set_always_on_top(self):
        self.always_on_top = not self.always_on_top
        self.attributes("-topmost", self.always_on_top)
        self._save_session()
        self.status("窗体置顶：" + ("开" if self.always_on_top else "关"))

    def set_auto_raise(self):
        self.auto_raise = not self.auto_raise
        self._save_session()
        self.status("最小化后自动恢复：" + ("开" if self.auto_raise else "关"))

    def center_window(self):
        width, height = self.winfo_width(), self.winfo_height()
        x = max(0, (self.winfo_screenwidth() - width) // 2)
        y = max(0, (self.winfo_screenheight() - height) // 2)
        self.geometry(f"{width}x{height}+{x}+{y}")
        self.raise_window()
        self._save_session()

    # ------------------------------------------------------------ 界面
    def _build_menu(self):
        bar = tk.Menu(self)

        camera = tk.Menu(bar, tearoff=0)
        camera.add_command(label="从相机获取照片",
                           command=lambda: self.capture_from_camera(False))
        camera.add_command(label="从相机获取照片并另存…",
                           command=lambda: self.capture_from_camera(True))
        camera.add_separator()
        camera.add_command(label="检查相机网络", command=self.check_camera_network)
        camera.add_command(label="相机状态 /status", command=self.show_camera_status)
        bar.add_cascade(label="相机", menu=camera)

        photo = tk.Menu(bar, tearoff=0)
        photo.add_command(label="打开本地照片…", command=self.open_local_photo)
        photo.add_command(label="重新载入会话", command=self._load_session)
        photo.add_separator()
        photo.add_command(label="打开 tool 文件夹（看落盘的文件）", command=self.open_data_folder)
        photo.add_separator()
        photo.add_command(label="退出", command=self.destroy)
        bar.add_cascade(label="照片", menu=photo)

        calib = tk.Menu(bar, tearoff=0)
        calib.add_command(label="标定平台四角", command=self.begin_corners)
        calib.add_command(label="撤销上一个角点", command=self.undo_corner)
        calib.add_command(label="清除四角", command=self.clear_corners)
        calib.add_command(label="为四角输入机械坐标…", command=self.edit_corner_mm)
        calib.add_separator()
        calib.add_command(label="标定物体坐标", command=self.begin_object)
        calib.add_command(label="删除最后一条样本", command=self.delete_last_sample)
        calib.add_separator()
        calib.add_command(label="导出样本 CSV…", command=self.export_csv)
        calib.add_command(label="归档当前样本（清空后开新一组）…",
                          command=self.archive_samples)
        calib.add_command(label="保存会话", command=self._save_session)
        bar.add_cascade(label="标定", menu=calib)

        query = tk.Menu(bar, tearoff=0)
        query.add_command(label="点击查询坐标（开关）", command=self.toggle_query)
        bar.add_cascade(label="查询", menu=query)

        equation = tk.Menu(bar, tearoff=0)
        equation.add_command(label="查看映射方程", command=self.show_equations)
        equation.add_command(label="重新读取 config.h 标定", command=self.reload_firmware)
        bar.add_cascade(label="方程", menu=equation)

        window_menu = tk.Menu(bar, tearoff=0)
        window_menu.add_command(label="置顶（开关）", command=self.set_always_on_top)
        window_menu.add_command(label="最小化后自动恢复（开关）", command=self.set_auto_raise)
        window_menu.add_separator()
        window_menu.add_command(label="叫到最前面", command=self.raise_window)
        window_menu.add_command(label="移到屏幕中央", command=self.center_window)
        bar.add_cascade(label="窗口", menu=window_menu)

        help_menu = tk.Menu(bar, tearoff=0)
        help_menu.add_command(label="字号：增大", command=lambda: self.bump_font(1))
        help_menu.add_command(label="字号：减小", command=lambda: self.bump_font(-1))
        help_menu.add_command(label="字号：设置…", command=self.ask_font_size)
        help_menu.add_command(label="字号：恢复默认", command=self.reset_font)
        help_menu.add_separator()
        help_menu.add_command(label="怎么用", command=self.show_help)
        bar.add_cascade(label="帮助", menu=help_menu)

        self.config(menu=bar)

    def _build_layout(self):
        self.status_text = tk.StringVar(value="就绪")
        self.status_label = ttk.Label(self, textvariable=self.status_text, anchor="w",
                                      padding=(12, 6), width=1)
        self.status_label.pack(side="bottom", fill="x")

        # 左：日志（大）｜ 中右：图像（可拖宽）｜ 最右：控制栏（固定宽度）
        # 用 tk.PanedWindow 而不是 ttk：只有它支持每格的 minsize / stretch。
        self.work = work = tk.PanedWindow(self, orient="horizontal", sashwidth=9, bd=0,
                                          sashrelief="flat", opaqueresize=True, bg=ui.BG)
        work.pack(fill="both", expand=True, padx=7, pady=7)

        # ---------------- 左栏：样本 / 选点信息 / 串口日志 ----------------
        self.left = left = ttk.Frame(work, padding=(8, 7))
        left.columnconfigure(0, weight=1)
        left.rowconfigure(0, weight=1)
        self.tabs = ttk.Notebook(left)
        self.tabs.grid(row=0, column=0, sticky="nsew")

        def tab(title, kind):
            frame = ttk.Frame(self.tabs)
            self.tabs.add(frame, text=title)
            common = dict(width=1, height=4, font="TkDefaultFont", bg=ui.INPUT,
                          fg=ui.TEXT, borderwidth=0, highlightthickness=0)
            widget = kind(frame, **common)
            scroll = ttk.Scrollbar(frame, orient="vertical", command=widget.yview)
            scroll.pack(side="right", fill="y")
            widget.configure(yscrollcommand=scroll.set)
            widget.pack(fill="both", expand=True)
            return widget

        self.sample_list = tab("标定样本", tk.Listbox)
        self.sample_list.configure(exportselection=False)
        self.info = tab("图像与选点", tk.Text)
        self.log_view = tab("串口日志", tk.Text)
        for text in (self.info, self.log_view):
            text.configure(wrap="word", state="disabled", padx=6, pady=3)
        self.tabs.select(2)          # 默认露出日志
        work.add(left, minsize=190, stretch="always")

        # ---------------- 中右栏：模式按钮 + 图像 + 点信息 + 动作 ----------------
        self.right = right = ttk.Frame(work, padding=(8, 7))
        right.columnconfigure(0, weight=1)
        right.rowconfigure(1, weight=1)
        bar = ttk.Frame(right)
        bar.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        self.modes = {}
        for name, label, action in (
            ("capture", "相机取图", lambda: self.capture_from_camera(False)),
            ("open", "本地照片", self.open_local_photo),
            ("object", "物体标定", self.begin_object),
            ("corner", "平台四角", self.begin_corners),
            ("query", "坐标查询", self.toggle_query),
            ("formula", "映射方程", self.show_equations),
        ):
            self.modes[name] = ui.button(bar, label, action)
        self.canvas = tk.Canvas(right, width=1, height=1, background="#101012",
                                highlightthickness=0, cursor="crosshair", takefocus=True)
        self.canvas.grid(row=1, column=0, sticky="nsew")
        self.canvas.bind("<Button-1>", self.on_click)
        self.canvas.bind("<B1-Motion>", self.on_drag)
        self.canvas.bind("<ButtonRelease-1>", self.on_release)
        self.canvas.bind("<Configure>", lambda _event: self.redraw())
        self.point_label = ttk.Label(right, text="取图或打开照片，选择标定模式",
                                     style="Muted.TLabel", width=1)
        self.point_label.grid(row=2, column=0, sticky="ew", pady=5)

        actions = ttk.Frame(right)
        actions.grid(row=3, column=0, sticky="ew", pady=(0, 4))
        self.record_btn = ui.button(actions, "记录实测 XY", self.measure, "Primary.TButton")
        ui.button(actions, "手动输入", self.sample_from_pick)
        ui.button(actions, "删除选中", self.delete_selected_sample)
        ui.button(actions, "导出 CSV", self.export_csv)
        work.add(right, minsize=240, stretch="always")

        # ---------------- 最右：控制栏 ----------------
        self.controls_host = host = ttk.Frame(work, padding=(8, 7))
        self.controls = ui.Controls(host, CONFIG_H, self.log)
        self.controls.pack(fill="both", expand=True)
        work.add(host, minsize=320, stretch="never")

        self._resize_panel()
        work.bind("<ButtonRelease-1>", self._save_split, add="+")
        work.bind("<B1-Motion>", lambda _e: setattr(self, "_dragging_sash", True), add="+")
        work.bind("<ButtonRelease-1>",
                  lambda _e: setattr(self, "_dragging_sash", False), add="+")
        work.bind("<Configure>", self._on_split_configure, add="+")
        self.after(150, self._restore_split)

    # ------------------------------------------------------------ 分隔条
    def _resize_panel(self):
        """控制栏按字号给一个最小宽度，拖到多窄都不会把按钮挤没。"""
        import tkinter.font as tkfont
        em = tkfont.nametofont("TkDefaultFont").measure("标")
        try:
            self.work.paneconfigure(self.controls_host,
                                    minsize=max(335, em * 18 + 32))
        except (tk.TclError, AttributeError):
            pass

    def _split_geometry(self):
        """返回 (可用宽度, 控制栏宽度, 分隔条宽度)。"""
        total = self.work.winfo_width()
        try:
            control_w = max(335, self.controls_host.winfo_width())
        except tk.TclError:
            control_w = 335
        if control_w < 200:
            control_w = 335
        return total, control_w, 9

    def _apply_split(self, ratio=None):
        """按比例放置分隔条，并保证左右都不小于最小值。"""
        total, control_w, sash = self._split_geometry()
        if total < 320:
            return
        free = total - control_w - sash
        if free < 460:
            return
        if ratio is None:
            ratio = getattr(self, "_split_ratio", 0.5)
        ratio = max(0.15, min(0.85, float(ratio)))
        left = int(round(free * ratio))
        left = max(210, min(free - 260, left))
        self._split_px = left
        self._split_ratio = left / free
        try:
            self.work.sash_place(0, left, 1)
        except tk.TclError:
            pass

    def _restore_split(self):
        """恢复上次的左右比例；没有记录就 50/50。"""
        total, _, _ = self._split_geometry()
        if total < 320:                      # 还没真正布局完，等一下再来
            self.after(150, self._restore_split)
            return
        saved = (self._read_session()[0] or {}).get("window") or {}
        ratio = saved.get("split_ratio")
        if not isinstance(ratio, (int, float)):
            ratio = None
        self._apply_split(ratio)

    def _on_split_configure(self, _event=None):
        """窗口变宽变窄时重新夹一次，避免控制栏被挤出屏幕。"""
        if getattr(self, "_dragging_sash", False):
            return
        if getattr(self, "_split_timer", None):
            self.after_cancel(self._split_timer)
        self._split_timer = self.after(140, lambda: self._apply_split())

    def _save_split(self, _event=None):
        try:
            px = self.work.sash_coord(0)[0]
        except tk.TclError:
            return
        if abs(px - getattr(self, "_split_px", 0)) < 4:
            return
        total, control_w, sash = self._split_geometry()
        free = max(1, total - control_w - sash)
        self._split_px = px
        self._split_ratio = px / free
        self._save_session()

    def split_fifty(self):
        total = self.work.winfo_width()
        control_w = max(340, self.controls_host.winfo_reqwidth())
        self.work.sash_place(0, max(210, (total - control_w - 9) // 2), 1)

    def log(self, text):
        log = self.log_view
        log.configure(state="normal")
        log.insert("end", time.strftime("%H:%M:%S  ") + text + "\n")
        if int(log.index("end-1c").split(".")[0]) > 300:
            log.delete("1.0", "51.0")
        log.see("end")
        log.configure(state="disabled")
        self.status(text.splitlines()[0])

    def destroy(self):
        if hasattr(self, "controls"):
            self.controls.after_cancel(self.controls.timer)
            self.controls.disconnect()
        self.pool.shutdown(wait=False, cancel_futures=True)
        super().destroy()

    def _saved_font_size(self):
        try:
            data = json.loads(SESSION_PATH.read_text(encoding="utf-8"))
            size = int(data.get("font_size", DEFAULT_FONT_SIZE))
        except Exception:                                    # noqa: BLE001
            return DEFAULT_FONT_SIZE
        return max(FONT_MIN, min(FONT_MAX, size))

    def apply_font_size(self, size):
        size = max(FONT_MIN, min(FONT_MAX, int(size)))
        self.font_size = size
        ui.theme(self, size)
        apply_fonts(self, size)
        self._resize_panel()
        self.redraw()
        self._save_session()
        self.status(f"字号 = {size}（已保存，下次打开还是这个）")

    def bump_font(self, delta):
        self.apply_font_size(self.font_size + delta)

    def reset_font(self):
        self.apply_font_size(DEFAULT_FONT_SIZE)

    def ask_font_size(self):
        value = simpledialog.askinteger(
            "字号", f"{FONT_MIN}..{FONT_MAX}，当前 {self.font_size}",
            initialvalue=self.font_size, minvalue=FONT_MIN, maxvalue=FONT_MAX, parent=self)
        if value:
            self.apply_font_size(value)

    # ------------------------------------------------------------ 状态栏 / 信息面板
    def status(self, text):
        self.status_text.set(text)

    def set_info(self, text):
        self.info.configure(state="normal")
        self.info.delete("1.0", "end")
        self.info.insert("1.0", text)
        self.info.configure(state="disabled")

    # ------------------------------------------------------------ 图像
    def set_image(self, image: Image.Image, path: Path | None, meta: dict | None):
        self._frame_data = path.read_bytes() if path else None
        self.frame_file = ""
        if self._frame_data:
            digest = hashlib.sha256(self._frame_data + json.dumps(meta or {}, sort_keys=True).encode())
            self.frame_file = "frames/" + digest.hexdigest()[:20] + path.suffix.lower()
        self.image = image.convert("RGB")
        self.image_path = path
        self.meta = meta or {}
        # **不碰 corners**：相机固定不动，四角是图像像素坐标，对新的一帧同样有效。
        # 以前这里清空，于是"先标四角、再取一帧"就把标定抹掉了（2026-12-07 踩到：
        # 四角没了、下一次保存样本时把空列表写进了 session.json）。
        # 相机真的挪过位置，用「标定 → 清除四角」手工清。
        self.picked = None
        self.marker = None
        self.refresh_samples()
        self.describe_image()

    def describe_image(self):
        if self.image is None:
            self.set_info("还没有照片。用「相机 → 从相机获取照片」或「照片 → 打开本地照片…」。")
            return
        lines = [f"图像：{self.image_path}", f"原始像素：{self.image.width} × {self.image.height}"]
        if self.meta:
            lines.append(f"capture_id：{self.meta.get('capture_id')}")
            lines.append(f"相机时间：{self.meta.get('time', self.meta.get('captured_at'))}")
            counts = self.meta.get("counts") or {}
            if counts:
                lines.append("检测计数：" + " ".join(f"{k}={v}" for k, v in counts.items()))
            objects = self.meta.get("objects") or []
            lines.append(f"检测框：{len(objects)} 个（含被过滤的）")
        else:
            lines.append("没有同帧识别数据（本地图片且无同名 json）。")
        lines.append("")
        lines.append("物体标定时可点检测框选中心，或按住 Shift 点图手动指定。")
        self.set_info("\n".join(lines))

    def redraw(self):
        self.update_point()
        self.canvas.delete("all")
        if self.image is None:
            self.canvas.create_text(24, 24, anchor="nw", fill="#8aa4c0",
                                    text="菜单：相机 → 从相机获取照片 / 照片 → 打开本地照片…")
            return
        width = self.canvas.winfo_width() or 800
        height = self.canvas.winfo_height() or 480
        iw, ih = self.image.size
        self.scale = min(width / iw, height / ih)
        draw_w, draw_h = max(1, int(iw * self.scale)), max(1, int(ih * self.scale))
        self.offset = ((width - draw_w) / 2.0, (height - draw_h) / 2.0)
        self._photo = ImageTk.PhotoImage(self.image.resize((draw_w, draw_h)))
        self.canvas.create_image(self.offset[0], self.offset[1],
                                 anchor="nw", image=self._photo)

        for index, obj in enumerate(self.meta.get("objects") or []):
            box = obj.get("box") or [0, 0, 0, 0]
            x0 = self.offset[0] + box[0] * self.scale
            y0 = self.offset[1] + box[1] * self.scale
            x1 = self.offset[0] + (box[0] + box[2]) * self.scale
            y1 = self.offset[1] + (box[1] + box[3]) * self.scale
            selected = self.picked is not None and self.picked.get("index") == index
            self.canvas.create_rectangle(x0, y0, x1, y1,
                                         outline="#ffd166" if selected else "#4fc3f7",
                                         width=2 if selected else 1)

        for number, sample in enumerate(self.samples, 1):
            if self.frame_file and sample.get("frame") == self.frame_file:
                x = self.offset[0] + sample["u"] * self.scale
                y = self.offset[1] + sample["v"] * self.scale
                self.canvas.create_oval(x-4, y-4, x+4, y+4, fill="#71eec3", outline="#161619")
                self.canvas.create_text(x+6, y-6, text=f"#{number}", anchor="sw", fill="#71eec3")
        if len(self.corners) >= 2:
            points = [(self.offset[0] + p[0] * self.scale,
                       self.offset[1] + p[1] * self.scale) for p in self.corners]
            if len(points) >= 3:
                self.canvas.create_polygon([c for xy in points for c in xy],
                                           outline="#f06292", fill="", width=2)
            else:
                self.canvas.create_line([c for xy in points for c in xy],
                                        fill="#f06292", width=2)
        for index, point in enumerate(self.corners):
            x = self.offset[0] + point[0] * self.scale
            y = self.offset[1] + point[1] * self.scale
            self.canvas.create_oval(x - 6, y - 6, x + 6, y + 6,
                                    outline="#f06292", width=2)
            self.canvas.create_text(x + 10, y - 10, anchor="w", fill="#ffd166",
                                    text=CORNER_NAMES[index])

        if self.marker is not None:
            x = self.offset[0] + self.marker[0] * self.scale
            y = self.offset[1] + self.marker[1] * self.scale
            self.canvas.create_line(x - 12, y, x + 12, y, fill="#7cf58a")
            self.canvas.create_line(x, y - 12, x, y + 12, fill="#7cf58a")

    def canvas_to_image(self, cx, cy):
        if self.image is None:
            return None
        u = (cx - self.offset[0]) / self.scale
        v = (cy - self.offset[1]) / self.scale
        if 0 <= u < self.image.width and 0 <= v < self.image.height:
            return u, v
        return None

    # ------------------------------------------------------------ 鼠标
    def on_click(self, event):
        if self.image is None:
            return
        self.canvas.focus_set()
        point = self.canvas_to_image(event.x, event.y)
        if point is None:
            return
        if self.mode == "corner":
            self._click_corner(point)
        elif self.mode == "object":
            self._click_object(point, bool(event.state & 1))
        else:
            self.marker = point
            self.redraw()
            if self.mode == "query":
                self._show_query(point)
                self.tabs.select(1)
        return "break"

    def on_drag(self, event):
        if self.mode != "corner" or not self.corners:
            return
        if self.drag_index < 0:
            nearest, best = -1, 12.0
            for index, point in enumerate(self.corners):
                cx = self.offset[0] + point[0] * self.scale
                cy = self.offset[1] + point[1] * self.scale
                distance = math.hypot(cx - event.x, cy - event.y)
                if distance < best:
                    nearest, best = index, distance
            self.drag_index = nearest
        if self.drag_index >= 0:
            point = self.canvas_to_image(event.x, event.y)
            if point is not None:
                self.corners[self.drag_index] = [point[0], point[1]]
                self.redraw()
                self._save_session()

    def on_release(self, _event):
        self.drag_index = -1

    def _click_corner(self, point):
        if len(self.corners) < 4:
            self.corners.append([point[0], point[1]])
        else:
            messagebox.showinfo("四角已满", "四个角都点过了。要改就拖动它们，或先撤销/清除。")
            return
        self.redraw()
        self._save_session()
        done = len(self.corners)
        self.set_info("\n".join(
            [f"角点 {done}/4 已记录："] +
            [f"  {CORNER_NAMES[i]}  u={p[0]:.1f}  v={p[1]:.1f}" for i, p in enumerate(self.corners)] +
            ([""] + ["四个点只定义画面里的平台范围（ROI）。"] if done < 4 else
             ["", "四个点只定义画面里的平台范围（ROI），**不能**推出机械坐标。",
              "要参与坐标映射，用「标定 → 为四角输入机械坐标…」给每个角填实测 X/Y。"])))
        if done == 4:
            self.status("四角已就绪（仅 ROI；机械坐标另填）")

    def _click_object(self, point, manual=False):
        best, best_area = None, None
        for index, obj in enumerate(self.meta.get("objects") or []):
            box = obj.get("box") or [0, 0, 0, 0]
            if box[0] <= point[0] <= box[0] + box[2] and box[1] <= point[1] <= box[1] + box[3]:
                area = float(box[2]) * float(box[3])
                if best_area is None or area < best_area:
                    best, best_area = dict(obj, index=index), area
        if manual:
            best = None
        if best:
            x, y, w, h = best["box"]
            best.setdefault("u", x + w / 2)
            best.setdefault("v", y + h / 2)
        self.picked = best or {"index": None, "u": point[0], "v": point[1], "manual": True}
        self.marker = (self.picked["u"], self.picked["v"])
        self.redraw()
        self.describe_pick()
        self.tabs.select(1)

    def describe_pick(self):
        if not self.picked:
            return
        lines = []
        if self.picked.get("manual"):
            lines.append("手动取点")
        else:
            obj = self.picked
            lines += [
                f"检测 #{obj.get('index')}",
                f"  box        : {obj.get('box')}",
                f"  中心 u,v   : {obj.get('u')} , {obj.get('v')}",
                f"  model_class: {obj.get('model_class')}",
                f"  shape      : {obj.get('shape')}   color: {obj.get('color')} "
                f"({obj.get('color_name', '')})",
                f"  confidence : {obj.get('confidence')}   color_ratio: {obj.get('color_ratio')}",
                f"  roi_ratio  : {obj.get('roi_ratio')}   pick_score: {obj.get('pick_score')}",
                f"  stable     : {obj.get('stable')}   stage: {obj.get('stage')}",
                f"  reason     : {obj.get('reason') or '—'}",
            ]
        u = self.picked.get("u", 0.0)
        v = self.picked.get("v", 0.0)
        lines += ["", f"当前点：u={u:.1f}  v={v:.1f}"]
        # 选中即把「前往」目标填成这件物体的方程估计值，改一行就能走过去。
        point = fw_estimate(self.fw, u, v)
        if point:
            cx, cy, _in_travel = self._clamp(point[0], point[1])
            try:
                self.controls.set_target(cx, cy)
            except AttributeError:
                pass
            lines.append("主控映射（config.h 单应）：X=%.2f  Y=%.2f" % point)
        lines += ["", "对齐夹爪后点「记录实测 XY」，也可手动输入机械坐标。"]
        if not self.picked.get("manual"):
            lines.insert(0, f"形状 {obj.get('shape')}     颜色 {obj.get('color_name') or obj.get('color')}     "
                            f"置信度 {obj.get('confidence')}")
        self.set_info("\n".join(lines))

    def update_point(self):
        for name, btn in self.modes.items():
            btn.configure(style="Primary.TButton" if name == self.mode else "TButton")
        text = {"idle": "选择物体标定、平台四角或坐标查询",
                "object": "点框选中心，Shift + 单击可手动指定像素点",
                "corner": "依次点左上、右上、右下、左下，可拖动修正",
                "query": "点击图像预览映射坐标"}.get(self.mode, "")
        if self.marker and self.mode in ("object", "query"):
            u, v = self.marker
            obj = self.picked or {}
            name = f"检测 #{obj['index']}" if obj.get("index") is not None else "像素"
            text = f"{name}  ({u:.1f}, {v:.1f}) px"
            point = fw_estimate(self.fw, u, v)
            if point:
                text += f"     ·     映射估计  X {point[0]:.1f}   Y {point[1]:.1f} mm"
        if self.image:
            frame_id = self.meta.get("capture_id")
            text += f"    ·    帧 {frame_id}" if frame_id is not None else "    ·    本地照片"
        self.point_label.configure(text=text)
        self.controls.render()

    def measure(self):
        selected = self.picked
        conn = self.controls.link
        if not selected or not conn:
            return

        def complete(state):
            if not state or not state.idle or selected is not self.picked or self.camera_task:
                self.status("未记录，请确认选点未变、主控在线且机构静止")
                return
            self.add_sample(state.x, state.y, state, conn.port.port)

        if conn.measure(complete):
            self.status("正在重新读取主控坐标…")
            self.controls.render()
        else:
            self.status("未记录，请等待主控就绪")

    def sample_from_pick(self):
        if not self.picked or self.camera_task:
            self.status("请先在物体标定模式下选点，并等待取图结束")
            return
        # 预填当前像素的方程估计值：只需改掉不符的数字，不用从零敲。
        initial = None
        u = float(self.picked.get("u", 0.0))
        v = float(self.picked.get("v", 0.0))
        point = fw_estimate(self.fw, u, v)
        if point:
            cx, cy, _ = self._clamp(point[0], point[1])
            initial = (cx, cy)
        values = ask_xy(self, "输入实测机械坐标", initial)
        if values is not None:
            self.add_sample(*values)

    def add_sample(self, x, y, state=None, port=""):
        picked = self.picked
        if not picked or self.mode != "object":
            return
        if self.frame_file:
            try:
                frame = TOOL_DIR / self.frame_file
                frame.parent.mkdir(exist_ok=True)
                if not frame.exists():
                    frame.write_bytes(self._frame_data)
                frame.with_suffix(".json").write_text(
                    json.dumps(self.meta, ensure_ascii=False, indent=2), encoding="utf-8")
            except OSError as exc:
                self.status(f"原图归档失败，未记录样本  {exc}")
                return
        sample = dict(u=float(picked["u"]), v=float(picked["v"]), x=x, y=y,
                      source=self.image_path.name if self.image_path else "",
                      capture_id=self.meta.get("capture_id"), frame=self.frame_file,
                      batch=self.batch, saved_at=datetime.now().astimezone().isoformat(timespec="seconds"),
                      width=self.image.width, height=self.image.height, port=port,
                      measurement="serial" if state else "manual",
                      pixel_source="manual" if picked.get("manual") else "detection",
                      z_us=state.z if state else None, grip_net=state.grip if state else None)
        for key in ("index", "shape", "color", "color_name", "model_class", "confidence", "box"):
            sample[key] = picked.get(key)
        self.samples.append(sample)
        saved = self._save_session()
        if not saved:
            self.samples.pop()
            return
        self.picked = self.marker = None
        self.refresh_samples()
        self.sample_list.see("end")
        self.tabs.select(0)
        if saved == "csv":
            self.status(f"已记录 #{len(self.samples)}   X {x:.1f}   Y {y:.1f} mm    ·    可继续点选下一件")

    def set_mode(self, mode):
        self.mode = mode
        self.picked = self.marker = None
        self.redraw()
        self.canvas.focus_set()

    def begin_object(self):
        self.set_mode("object")
        self.status("物体标定  ·  选中心，手动对齐夹爪，记录实测 XY")
        self.set_info("点击检测框选中心，Shift + 单击可精确指定位置。\n"
                      "对齐后点「记录实测 XY」或「手动输入」。")

    def begin_corners(self):
        if self.image is None:
            messagebox.showinfo("先有图", "先取一帧或打开一张照片。")
            return
        self.set_mode("corner")
        self.status("角点模式：依次点 左上 → 右上 → 右下 → 左下（可拖动修正）")
        self.set_info("依次点击四个角：左上、右上、右下、左下。\n"
                      "点完可拖动调整；「标定 → 撤销上一个角点 / 清除四角」。\n"
                      "四个角只确定平台 ROI；要让它们参与坐标映射，"
                      "再用「为四角输入机械坐标…」填实测 X/Y。")

    def undo_corner(self):
        if self.corners:
            self.corners.pop()
            self.redraw()
            self._save_session()
            self.status(f"撤销一个角点（剩 {len(self.corners)}）")

    def clear_corners(self):
        self.corners = []
        self.corner_mm = [None] * 4
        self.redraw()
        self._save_session()
        self.status("四角已清除")

    def edit_corner_mm(self):
        if len(self.corners) < 4:
            messagebox.showinfo("先点四个角", "先「标定平台四角」，点满四个点。")
            return
        for index in range(4):
            current = self.corner_mm[index]
            values = ask_xy(self, f"{CORNER_NAMES[index]} 的实测机械坐标",
                            tuple(current) if current else (0.0, 0.0))
            if values is None:
                return
            self.corner_mm[index] = [values[0], values[1]]
        self._save_session()
        self.status("四角机械坐标已保存")
        self.set_info("\n".join(
            [f"{CORNER_NAMES[i]}  u={p[0]:.1f} v={p[1]:.1f}  →  X={self.corner_mm[i][0]:.1f} Y={self.corner_mm[i][1]:.1f}"
             for i, p in enumerate(self.corners)] +
            ["", "这些角点会作为样本参与候选方程拟合（残差表里标 CORNER）。"]))

    # ------------------------------------------------------------ 查询
    def toggle_query(self):
        if self.mode == "query":
            self.set_mode("idle")
            self.status("查询模式关闭")
        else:
            self.set_mode("query")
            self.status("查询模式：点图任意位置，只预览坐标，不运动")

    def _show_query(self, point):
        u, v = point
        lines = [f"像素：u={u:.1f}  v={v:.1f}"]
        point = fw_estimate(self.fw, u, v)
        if point:
            raw_x, raw_y = point
            lines += ["", "当前主控映射（config.h 单应）：",
                      f"  原始 X={raw_x:.2f} mm   Y={raw_y:.2f} mm"]
            clamped_x, clamped_y, inside = self._clamp(raw_x, raw_y)
            lines += [f"  钳制后 X={clamped_x:.2f} mm   Y={clamped_y:.2f} mm",
                      f"  是否越界：{'否' if inside else '是（会被钳到边缘）'}"]
        else:
            lines.append("主控映射读取失败，看「方程 → 查看映射方程」里的原因。")
        fit = fit_affine(self._all_fit_samples())
        if fit:
            lines += ["", "候选仿射方程（样本最小二乘，仅参考）：",
                      f"  X={apply_affine(fit['coeffs_x'], u, v):.2f} mm   "
                      f"Y={apply_affine(fit['coeffs_y'], u, v):.2f} mm"]
        else:
            lines += ["", "候选方程：样本不足（需要 ≥3 个不共线的点）。"]
        lines += ["", "只预览，不发送任何运动指令。"]
        self.set_info("\n".join(lines))

    def _clamp(self, x, y):
        x_max, y_max = self.travel
        inside = True
        if x < 0:
            x, inside = 0.0, False
        elif x > x_max:
            x, inside = x_max, False
        if y < 0:
            y, inside = 0.0, False
        elif y > y_max:
            y, inside = y_max, False
        return x, y, inside

    # ------------------------------------------------------------ 样本
    @staticmethod
    def _zero_coord(sample):
        """操作者指定：机械坐标里有 0 的样本不可靠（0 正好是行程边界的钳制值），
        一律不参与拟合。"""
        return sample.get("x") == 0 or sample.get("y") == 0

    def _all_fit_samples(self):
        """手动样本 + 已填机械坐标的角点；0 坐标的样本剔除。"""
        items = []
        for index, sample in enumerate(self.samples):
            if self._zero_coord(sample):
                continue
            items.append(dict(sample, tag=f"#{index + 1}"))
        for index, point in enumerate(self.corners):
            mm = self.corner_mm[index]
            if mm and mm[0] != 0 and mm[1] != 0:
                items.append({"u": point[0], "v": point[1], "x": mm[0], "y": mm[1],
                              "tag": f"CORNER {CORNER_NAMES[index]}"})
        return items

    def _excluded_count(self):
        return sum(1 for s in self.samples if self._zero_coord(s))

    def refresh_samples(self):
        self.tabs.tab(0, text=f"标定样本   {len(self.samples)}")
        self.sample_list.delete(0, "end")
        for index, sample in enumerate(self.samples):
            mark = "   ← 0 坐标，不参与拟合" if self._zero_coord(sample) else ""
            self.sample_list.insert(
                "end", f"#{index + 1}  ({sample['u']:.1f},{sample['v']:.1f}) → "
                       f"X={sample['x']:.1f} Y={sample['y']:.1f}    "
                       f"{sample.get('port') or '手动'}  {sample.get('color_name') or ''}{mark}")
        self.redraw()

    def delete_selected_sample(self):
        selection = self.sample_list.curselection()
        if not selection:
            return
        self._delete_sample(selection[0])

    def _delete_sample(self, index):
        removed = self.samples.pop(index)
        saved = self._save_session()
        if not saved:
            self.samples.insert(index, removed)
            return
        self.refresh_samples()
        if saved == "csv":
            self.status("样本已删除，保留归档原图")

    def archive_samples(self):
        """把当前样本整批存到 archive/ 下（JSON + CSV + 会话快照），然后清空样本。

        四角、窗口位置、字号都保留——它们属于这台机器，不属于某一批样本。
        """
        if not self.samples:
            self.status("没有样本可归档")
            return
        stamp = time.strftime("%Y%m%d-%H%M%S")
        ARCHIVE_DIR.mkdir(exist_ok=True)
        dest = ARCHIVE_DIR / f"samples_{stamp}.json"
        payload = {"archived_at": stamp, "count": len(self.samples),
                   "corners": self.corners, "corner_mm": self.corner_mm,
                   "samples": self.samples}
        try:
            dest.write_text(json.dumps(payload, ensure_ascii=False, indent=2),
                            encoding="utf-8")
            fields = ["u", "v", "x", "y", "batch", "source", "capture_id", "saved_at",
                      "measurement", "pixel_source", "shape", "color_name", "confidence"]
            with dest.with_suffix(".csv").open("w", encoding="utf-8-sig", newline="") as fh:
                writer = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore")
                writer.writeheader()
                for sample in self.samples:
                    writer.writerow({k: sample.get(k) for k in fields})
            if SESSION_PATH.exists():
                shutil.copy2(SESSION_PATH, ARCHIVE_DIR / f"session_{stamp}.json")
        except OSError as exc:
            self.status(f"归档失败：{exc}")
            return
        count = len(self.samples)
        self.samples = []
        self._save_session()
        self.refresh_samples()
        self.status(f"已归档 {count} 条样本 → archive/{dest.name}，已清空，开始新一组")

    def delete_last_sample(self):
        if self.samples:
            self._delete_sample(len(self.samples) - 1)

    def show_sample_fit_summary(self):
        fit = fit_affine(self._all_fit_samples())
        if not fit:
            self.status(f"样本 {len(self.samples)} 条；还不够拟合（≥3 个不共线点）")
            return
        worst = max(math.hypot(r["dx"], r["dy"]) for r in fit["rows"])
        self.status(f"样本 {len(self.samples)} 条；候选方程最大残差 {worst:.2f} mm")

    # ------------------------------------------------------------ 方程
    def reload_firmware(self):
        self.fw = read_firmware_map()
        self.travel, self.travel_from_fw = read_travel()
        self.show_equations()

    def show_equations(self):
        window = tk.Toplevel(self)
        window.title("映射方程")
        window.geometry("760x560")
        text = tk.Text(window, wrap="word", bg=ui.INPUT, fg=ui.TEXT, padx=10, pady=10)
        text.pack(fill="both", expand=True)

        lines = []
        fw = self.fw
        lines.append("=== 当前主控映射（直接读自 config.h，不是工具里另存一份）===")
        lines.append(f"文件：{CONFIG_H}")
        if fw_ok(fw):
            u0, v0 = fw["origin"]
            h = fw["plane"]
            lines.append(f"  原点：cam1OriginU={u0:.6f}  cam1OriginV={v0:.6f} (px)")
            lines.append("  单应矩阵 cam1Plane[3][2]（du=u-originU，dv=v-originV）：")
            lines.append("    H00=%+.8f  H01=%+.8f" % (h[0][0], h[0][1]))
            lines.append("    H10=%+.8f  H11=%+.8f" % (h[1][0], h[1][1]))
            lines.append("    H20=%+.8f  H21=%+.8f" % (h[2][0], h[2][1]))
            lines.append("    d = 1 + H20·du + H21·dv")
            lines.append("    X = (H00·du + H01·dv) / d")
            lines.append("    Y = (H10·du + H11·dv) / d")
            lines.append("  u 向右、v 向下；X 向左为正、Y 向上为正。")
        else:
            lines.append(f"  读取失败：{fw['error']}")
        lines.append("")
        lines.append("=== 行程钳制（config.h）===")
        x_max, y_max = self.travel
        lines.append(f"  X ∈ [0, {x_max:.1f}]  Y ∈ [0, {y_max:.1f}]"
                     + ("" if self.travel_from_fw else "   ← 解析失败，用的是内置默认值"))
        lines.append("")

        samples = self._all_fit_samples()
        excluded = self._excluded_count()
        lines.append(f"=== 候选仿射方程（样本最小二乘，{len(samples)} 条参与"
                     f"{('，排除 %d 条 0 坐标)' % excluded) if excluded else '）'} ===")
        fit = fit_affine(samples)
        if not fit:
            lines.append("  样本不足或共线：至少 3 个不共线的「像素—机械坐标」点。")
        else:
            # 3 个点几乎在一条直线上时，最小二乘会"精确"穿过它们（残差 0），
            # 但系数被放大到没有物理意义。条件数是唯一能立刻看出来的信号。
            design = np.column_stack([
                [s["u"] / 640.0 for s in samples],
                [s["v"] / 480.0 for s in samples],
                np.ones(len(samples))])
            cond = float(np.linalg.cond(design))
            if cond > 100:
                lines.append(f"  ⚠ 这些点近乎共线（归一化条件数 {cond:.0f}），"
                             "系数会被放大到不可信 —— 残差 0 不代表拟合好。")
            lines.append("  X = %+.5f·u %+.5f·v %+.5f" % fit["coeffs_x"])
            lines.append("  Y = %+.5f·u %+.5f·v %+.5f" % fit["coeffs_y"])
            lines.append("")
            lines.append("  样本            u        v       实测X    实测Y    ΔX      ΔY")
            worst = 0.0
            for sample, row in zip(samples, fit["rows"]):
                worst = max(worst, math.hypot(row["dx"], row["dy"]))
                lines.append("  %-13s %7.1f %8.1f %8.1f %7.1f %+6.2f %+6.2f" % (
                    sample["tag"], sample["u"], sample["v"],
                    sample["x"], sample["y"], row["dx"], row["dy"]))
            lines.append("")
            lines.append(f"  最大残差：{worst:.2f} mm")
        lines.append("")
        lines.append("=== 说明 ===")
        lines.append("  · 候选方程（仿射）只是参考：本工具不会改 config.h 的 cam1Plane/cam1Origin，也不会烧主控。")
        lines.append("  · 主控用 config.h 的棋盘格单应；要用候选，人工核对残差后自己改源码再走正常烧录流程。")
        lines.append("  · 角点只有在填了机械坐标之后才会进入拟合（残差表里标 CORNER）。")
        text.insert("1.0", "\n".join(lines))
        text.configure(state="disabled")

    # ------------------------------------------------------------ 相机
    def camera_job(self, work, done):
        if self.camera_task:
            self.status("已有相机任务，请稍候")
            return
        self.status("正在访问相机…")
        self.camera_task = self.pool.submit(work)

        def check():
            if not self.camera_task.done():
                self.after(65, check)
                return
            task, self.camera_task = self.camera_task, None
            try:
                done(task.result())
            except Exception as exc:
                self.status(f"相机任务失败，原图保留  {exc}")
        self.after(65, check)

    def check_camera_network(self):
        self.tabs.select(2)
        self.camera_job(camera_network_report, self.log)

    def show_camera_status(self):
        self.camera_job(lambda: json.loads(http_get("/status")[0]),
                        lambda data: self.log(f"相机 {data.get('phase')}  "
                                              f"capture_id={(data.get('debug') or {}).get('capture_id')}"))

    @staticmethod
    def request_frame():
        before = int(json.loads(http_get("/capture.json", timeout=3.0)[0]).get("capture_id") or 0)
        http_post("/capture")
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            time.sleep(0.2)
            meta = json.loads(http_get("/capture.json")[0])
            current = meta.get("capture_id")
            if not meta.get("ready") or current is None or int(current) == before:
                continue
            data, headers = http_get("/frame.jpg")
            frame_id = next((v for k, v in headers.items() if k.lower() == "x-capture-id"), None)
            if str(frame_id) == str(current):
                with Image.open(io.BytesIO(data)) as im:
                    im.verify()
                return data, meta
        raise TimeoutError("未收到同一 capture_id 的新图像和检测数据")

    def capture_from_camera(self, ask_path: bool):
        self.camera_job(self.request_frame, lambda result: self._fetch_frame(*result, ask_path))

    def _fetch_frame(self, data, meta, ask_path):
        CAPTURES.mkdir(parents=True, exist_ok=True)
        base = CAPTURES / "latest"
        jpg_path, json_path = base.with_suffix(".jpg"), base.with_suffix(".json")
        jpg_path.write_bytes(data)
        json_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2),
                             encoding="utf-8")
        if ask_path:
            chosen = filedialog.asksaveasfilename(
                title="另存这一帧", defaultextension=".jpg", initialdir=str(CAPTURES),
                filetypes=[("JPEG", "*.jpg")])
            if chosen:
                target = Path(chosen)
                target.write_bytes(data)
                target.with_suffix(".json").write_text(
                    json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
                jpg_path = target

        try:
            image = Image.open(jpg_path)
            image.load()
        except Exception as exc:
            messagebox.showerror("图片打不开", str(exc))
            return
        self.set_image(image, jpg_path, meta)
        self.status(f"已取到 capture_id={meta.get('capture_id')}：{jpg_path}")

    # ------------------------------------------------------------ 本地照片
    def open_local_photo(self):
        if self.camera_task:
            self.status("请等待相机任务结束")
            return
        chosen = filedialog.askopenfilename(
            title="打开照片", initialdir=str(CAPTURES) if CAPTURES.exists() else str(TOOL_DIR),
            filetypes=[("图片", "*.jpg *.jpeg *.png *.bmp"), ("全部文件", "*.*")])
        if not chosen:
            return
        path = Path(chosen)
        try:
            image = Image.open(path)
            image.load()
        except Exception as exc:
            messagebox.showerror("图片打不开", str(exc))
            return
        meta = None
        sidecar = path.with_suffix(".json")
        if sidecar.exists():
            try:
                meta = json.loads(sidecar.read_text(encoding="utf-8"))
            except Exception:
                meta = None
        self.set_image(image, path, meta)
        self.status(f"已打开 {path}（{image.width}×{image.height}）")

    # ------------------------------------------------------------ 会话
    def _read_session(self):
        """读 session.json；坏文件就退回上一次的 .bak。"""
        for path in (SESSION_PATH, SESSION_PATH.with_suffix(".json.bak")):
            if not path.exists():
                continue
            try:
                return json.loads(path.read_text(encoding="utf-8")), path
            except Exception:                                  # noqa: BLE001
                continue
        return None, None

    def _load_session(self):
        self.picked = self.marker = None
        data, source = self._read_session()
        if data is None:
            if SESSION_PATH.exists():
                self.status("会话文件读不出来，也没有可用的 .bak —— 从空白开始")
            self.set_info("还没有照片。用「相机 → 从相机获取照片」或「照片 → 打开本地照片…」。")
            return
        self.samples = data.get("samples") or []
        self.corners = [[float(p[0]), float(p[1])] for p in (data.get("corners") or [])][:4]
        corner_mm = data.get("corner_mm") or []
        self.corner_mm = [list(m) if m else None for m in corner_mm][:4]
        while len(self.corner_mm) < 4:
            self.corner_mm.append(None)
        self.refresh_samples()
        image_path = data.get("image")
        if image_path and Path(image_path).exists():
            try:
                image = Image.open(image_path)
                image.load()
                meta = {}
                sidecar = Path(image_path).with_suffix(".json")
                if sidecar.exists():
                    meta = json.loads(sidecar.read_text(encoding="utf-8"))
                self.set_image(image, Path(image_path), meta)
                self.corners = [[float(p[0]), float(p[1])] for p in (data.get("corners") or [])][:4]
                while len(self.corner_mm) < 4:
                    self.corner_mm.append(None)
                self.redraw()
                self.status(f"已恢复上次的会话：{len(self.samples)} 条样本")
                return
            except Exception:
                pass
        self.status(f"已恢复 {len(self.samples)} 条样本（照片不在了，重新打开一张）")

    def _save_session(self):
        """原子写 + 上一版备份 + 顺手导一份 CSV。

        顺序：先把现有 session.json 复制成 .bak，再写 .new，最后 os.replace。
        这样任何一步断电/崩溃，磁盘上至少还留着一份完整可读的旧文件
        （2026-12-07 出过“四角被空列表覆盖”的事，从这以后每次保存都留底）。
        """
        data = {"image": str(self.image_path) if self.image_path else None,
                "capture_id": self.meta.get("capture_id"),
                "corners": self.corners,
                "corner_mm": self.corner_mm,
                "samples": self.samples,
                "font_size": self.font_size,
                "window": {"always_on_top": self.always_on_top,
                           "auto_raise": self.auto_raise,
                           "geometry": self.geometry(),
                           "split_ratio": getattr(self, "_split_ratio", None)},
                "saved_at": time.strftime("%Y-%m-%d %H:%M:%S")}
        try:
            if SESSION_PATH.exists():
                shutil.copy2(SESSION_PATH, SESSION_PATH.with_suffix(".json.bak"))
            tmp = SESSION_PATH.with_suffix(".json.new")
            tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding="utf-8")
            os.replace(tmp, SESSION_PATH)
        except OSError as exc:
            self.status(f"会话保存失败：{exc}")
            return None
        return "csv" if self.write_samples_csv() else "session"

    def write_samples_csv(self, path: Path | None = None):
        """把样本（含四角的机械坐标）导成 CSV，Excel 直接打开。"""
        target = Path(path) if path else (TOOL_DIR / "samples.csv")
        extra = ["batch", "saved_at", "measurement", "port", "z_us", "grip_net",
                 "frame", "width", "height", "pixel_source", "object_index", "shape",
                 "color", "color_name", "model_class", "confidence", "box"]
        tmp = target.with_suffix(".csv.new")
        try:
            with tmp.open("w", newline="", encoding="utf-8-sig") as f:
                writer = csv.writer(f)
                writer.writerow(["index", "u", "v", "x_mm", "y_mm", "capture_id", "kind"] + extra)
                for i, sample in enumerate(self.samples, 1):
                    writer.writerow([i, *[f"{sample[k]:.2f}" for k in ("u", "v", "x", "y")],
                                     sample.get("capture_id"), "sample",
                                     *[sample.get("index" if k == "object_index" else k) for k in extra]])
                for i, point in enumerate(self.corners):
                    mm = self.corner_mm[i] or ("", "")
                    writer.writerow([i+1, *point, *mm, self.meta.get("capture_id"),
                                     "corner-" + CORNER_NAMES[i]] + [""] * len(extra))
            os.replace(tmp, target)
            return True
        except OSError as exc:
            self.status(f"CSV 导出失败，请关闭占用文件的程序再导出  {exc}")
            return False

    def export_csv(self):
        chosen = filedialog.asksaveasfilename(
            title="导出样本 CSV", defaultextension=".csv", initialdir=str(TOOL_DIR),
            initialfile="samples.csv", filetypes=[("CSV", "*.csv")])
        if not chosen:
            return
        if self.write_samples_csv(Path(chosen)):
            self.status(f"样本已导出：{chosen}")

    def open_data_folder(self):
        try:
            os.startfile(str(TOOL_DIR))          # noqa: S606 - Windows 上就是资源管理器
        except Exception as exc:                  # noqa: BLE001
            messagebox.showinfo("tool 文件夹", f"{TOOL_DIR}\n\n({exc})")

    # ------------------------------------------------------------ 帮助
    def show_help(self):
        messagebox.showinfo(
            "怎么用",
            "1) 相机 → 从相机获取照片：拿到图 + 同帧识别数据（按 capture_id 配对）。\n"
            "2) 标定 → 标定平台四角：依次点 左上/右上/右下/左下，只定义 ROI。\n"
            "3) 标定 → 为四角输入机械坐标：填了才会进拟合。\n"
            "4) 标定 → 标定物体坐标：选点 → 点动对齐 → 记录实测 XY 或手动输入。\n"
            "5) 查询 → 点击查询坐标：只预览，不运动。\n"
            "6) 方程 → 查看映射方程：当前主控映射 / 候选仿射方程 / 每条残差。\n\n"
            "候选方程不会写进主控，也不会烧录。")


class XYDialog(tk.Toplevel):
    def __init__(self, master, title, initial):
        super().__init__(master)
        self.title(title)
        self.resizable(False, False)
        self.result = None
        self.transient(master)
        ttk.Label(self, text="实测机械 X (mm)").grid(row=0, column=0, padx=10, pady=6, sticky="e")
        ttk.Label(self, text="实测机械 Y (mm)").grid(row=1, column=0, padx=10, pady=6, sticky="e")
        self.x_var = tk.StringVar(value=f"{initial[0]:.1f}" if initial else "")
        self.y_var = tk.StringVar(value=f"{initial[1]:.1f}" if initial else "")
        ttk.Entry(self, textvariable=self.x_var, width=14).grid(row=0, column=1, padx=10, pady=6)
        ttk.Entry(self, textvariable=self.y_var, width=14).grid(row=1, column=1, padx=10, pady=6)
        row = ttk.Frame(self)
        row.grid(row=2, column=0, columnspan=2, pady=(4, 10))
        ttk.Button(row, text="确定", width=8, command=self._ok).pack(side="left", padx=6)
        ttk.Button(row, text="取消", width=8, command=self.destroy).pack(side="left", padx=6)
        self.bind("<Return>", lambda _e: self._ok())
        self.bind("<Escape>", lambda _e: self.destroy())
        self.grab_set()

    def _ok(self):
        try:
            result = (float(self.x_var.get()), float(self.y_var.get()))
            if not all(map(math.isfinite, result)):
                raise ValueError()
            self.result = result
        except ValueError:
            messagebox.showerror("格式不对", "X/Y 要填数字（mm），例如 92.7", parent=self)
            return
        self.destroy()


def ask_xy(master, title, initial):
    dialog = XYDialog(master, title, initial)
    master.wait_window(dialog)
    return dialog.result


def main():
    if "--selftest" in sys.argv:
        print(f"selftest ok: python {sys.version.split()[0]}  "
              f"numpy {np.__version__}  pillow {Image.__version__}")
        return
    if sys.platform == "win32":
        import ctypes
        ctypes.windll.user32.SetProcessDPIAware()
    app = App()
    app.mainloop()


if __name__ == "__main__":
    main()
