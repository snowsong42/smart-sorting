"""Manual alignment controls. All Tk and serial callbacks run in the Tk event loop."""
import re
import sys
import tkinter as tk
from tkinter import ttk

import corexy_link as link

BG, PANEL, INPUT = "#1b1b1f", "#232327", "#151517"
TEXT, DIM, CYAN = "#e8e8ea", "#a7a7b4", "#4cc9f0"
BUTTON, HOVER = "#35353d", "#45454f"
FONT = "Microsoft YaHei UI"
ARROWS = {"Left": "x+", "Right": "x-", "Up": "y+", "Down": "y-"}


AUX_KEYS = {
    "bracketleft": ("grip", 1), "plus": ("grip", 1), "equal": ("grip", 1),
    "bracketright": ("grip", -1), "minus": ("grip", -1), "underscore": ("grip", -1),
    "KP_Add": ("grip", 1), "KP_Subtract": ("grip", -1),
    "comma": ("z", -1), "period": ("z", 1),
}
WINDOWS_KEYS = {
    0x25: "Left", 0x26: "Up", 0x27: "Right", 0x28: "Down",
    0xDB: "bracketleft", 0xDD: "bracketright", 0xBB: "equal", 0xBD: "minus",
    0xBC: "comma", 0xBE: "period", 0x6B: "KP_Add", 0x6D: "KP_Subtract",
}


def theme(root, size):
    style = ttk.Style(root)
    if style.theme_use() != "clam":
        style.theme_use("clam")
    root.configure(bg=BG)
    root.option_add("*Toplevel.background", PANEL)
    root.option_add("*Listbox.background", INPUT)
    root.option_add("*Listbox.foreground", TEXT)
    root.option_add("*Listbox.selectBackground", "#20536a")
    root.option_add("*Listbox.selectForeground", "white")
    style.configure(".", background=PANEL, foreground=TEXT, bordercolor=PANEL,
                    darkcolor=PANEL, lightcolor=PANEL, focuscolor=PANEL,
                    font=(FONT, size), troughcolor=INPUT)
    style.configure("Muted.TLabel", foreground=DIM)
    style.configure("Read.TLabel", foreground=CYAN, font=(FONT, size + 2, "bold"))
    style.configure("Big.TLabel", foreground=CYAN, font=(FONT, size + 7, "bold"))
    style.configure("Big2.TLabel", foreground=TEXT, font=(FONT, size + 2, "bold"))
    style.configure("TButton", width=1, padding=(4, 6), borderwidth=0)
    for name, normal, active, fg in (("TButton", BUTTON, HOVER, TEXT),
                                     ("Primary.TButton", CYAN, "#83dcfa", INPUT),
                                     ("Stop.TButton", "#bf3746", "#da495a", "white")):
        style.configure(name, background=normal, foreground=fg)
        style.map(name, background=[("disabled", "#2d2d34"), ("pressed", "#2985a4"),
                                    ("active", active)], foreground=[("disabled", "#888894")])
    style.configure("TNotebook.Tab", padding=(10, 4), background=BG, foreground=DIM)
    style.map("TNotebook.Tab", background=[("selected", BUTTON)], foreground=[("selected", CYAN)])
    style.configure("TCombobox", fieldbackground=INPUT, arrowcolor=TEXT, background=BUTTON)
    style.map("TCombobox", fieldbackground=[("readonly", INPUT)], foreground=[("readonly", TEXT)])
    style.configure("TEntry", fieldbackground=INPUT, insertcolor=TEXT)
    style.map("TCheckbutton", background=[("active", PANEL)])
    style.configure("Vertical.TScrollbar", background=BUTTON, arrowcolor=DIM)


def row(master):
    frame = ttk.Frame(master)
    frame.pack(fill="x", pady=2)
    return frame


def button(parent, title, fn, style="TButton"):
    widget = ttk.Button(parent, text=title, command=fn, style=style, takefocus=False)
    widget.pack(side="left", fill="x", expand=True, padx=2)
    return widget


class Meters(tk.Canvas):
    """Four readouts sharing a right edge, with units outside the digit area."""
    ROWS = (("X", "mm", CYAN), ("Y", "mm", "#8baaff"),
            ("Z", "µs", "#ffcc66"), ("夹爪", "脉冲", "#71eec3"))
    SEGMENTS = ("abcdef", "bc", "abdeg", "abcdg", "bcfg",
                "acdfg", "acdefg", "abc", "abcdefg", "abcdfg")

    def __init__(self, parent):
        super().__init__(parent, bg="#101316", highlightthickness=0, width=1, height=260)
        self.values = ("-",) * 4
        self.bind("<Configure>", self.paint)
        parent.bind("<Configure>", self.resize, add="+")

    def resize(self, event):
        height = max(148, min(int(event.height * 0.33), int(event.width * 0.96)))
        if height != self.winfo_reqheight():
            self.configure(height=height)

    def show(self, state):
        values = ((f"{state.x:.1f}", f"{state.y:.1f}", str(state.z), f"{state.grip:+d}")
                  if state else ("-",) * 4)
        if self.values != values:
            self.values = values
            self.paint()

    def paint(self, _event=None):
        self.delete("all")
        width, row_h = self.winfo_width(), self.winfo_height() / 4
        if width < 100:
            return
        size = int(min(row_h * .39, width * .072))
        for i, ((name, unit, color), value) in enumerate(zip(self.ROWS, self.values)):
            y = (i + .5) * row_h
            if i:
                self.create_line(0, i * row_h, width, i * row_h, fill="#2b333b")
            self.create_text(width * .12, y, text=name, fill=color,
                             font=(FONT, -size, "bold"))
            self.create_text(width * .96, y, text=unit, anchor="e", fill="#b8c3ce",
                             font=(FONT, -max(12, int(size * .69))))
            # Scale down exceptional readings instead of truncating high digits.
            h = min(row_h * .76, width * .56 / max(3.5, len(value) * .73))
            x = width * .79
            for ch in reversed(value):
                if ch == ".":
                    self.create_oval(x-.12*h, y+.38*h, x, y+.50*h, fill=color, outline="")
                    x -= .20*h
                    continue
                x -= .35*h
                if ch in "+-":
                    self.create_line(x-.21*h, y, x+.21*h, y, fill=color, width=.095*h)
                    if ch == "+":
                        self.create_line(x, y-.21*h, x, y+.21*h, fill=color, width=.095*h)
                else:
                    self.digit(x, y, h, int(ch), color)
                x -= .38*h

    def digit(self, x, y, h, number, color):
        # Local coordinates for the horizontal and vertical seven-segment bars.
        for segment, dx, dy, vertical in (
            ("a", 0, -.45, False), ("b", .24, -.225, True), ("c", .24, .225, True),
            ("d", 0, .45, False), ("e", -.24, .225, True), ("f", -.24, -.225, True),
            ("g", 0, 0, False),
        ):
            length = .205 if vertical else .22
            bar = [(-length, 0), (.05-length, -.05), (length-.05, -.05),
                   (length, 0), (length-.05, .05), (.05-length, .05)]
            points = [(x + h * (dx + (v if vertical else u)),
                       y + h * (dy + (u if vertical else v))) for u, v in bar]
            self.create_polygon(points, fill=color if segment in self.SEGMENTS[number] else "#1c242a")


class Controls(ttk.Frame):
    def __init__(self, master, config_path, log):
        super().__init__(master, padding=(10, 9))
        root = master.winfo_toplevel()
        self.root, self.log = root, log
        self.link = None
        self._display = None
        self.keys = tk.BooleanVar(value=False)
        self.held = set()
        config = config_path.read_text(encoding="utf-8") if config_path.exists() else ""

        def setting(key, default):
            match = re.search(r"\b" + key + r"\s*=\s*(\d+)\s*;", config)
            return int(match.group(1)) if match else default

        self.top = setting("servoStartUs", 1580)
        self.bottom = setting("zProbeMaxUs", 2150)
        self.closed = setting("gripClosedNetPulses", 0)      # 直接读固件常量
        self.opened = setting("gripOpenNetPulses", 3200)
        self.actions = []
        header = row(self)
        ttk.Label(header, text="CoreXY", style="Read.TLabel").pack(side="left")
        self.condition = ttk.Label(header, text="未连接", style="Muted.TLabel")
        self.condition.pack(side="right")
        bar = row(self)
        self.port = ttk.Combobox(bar, state="readonly", width=9, font="TkDefaultFont")
        self.port.pack(side="left", fill="x", expand=True, padx=2)
        self.port.bind("<<ComboboxSelected>>", lambda e: root.canvas.focus_set())
        self.refresh = button(bar, "刷新", self.scan)
        self.toggle = button(bar, "打开串口", self.toggle_port)
        self.toggle.configure(width=8)
        self.meter = Meters(self)
        self.meter.pack(fill="x", padx=2, pady=(8, 5))
        self.stop = button(row(self), "停止运动    Esc", lambda: self.send("stop"), "Stop.TButton")
        self.keyboard = tk.Checkbutton(
            self, text="启用键盘控制", variable=self.keys, command=self.toggle_keys,
            indicatoron=True, anchor="w", bg=PANEL, activebackground=BUTTON,
            fg=TEXT, activeforeground=CYAN, selectcolor="#dff6ff", disabledforeground=DIM,
            font="TkHeadingFont", padx=8, pady=4, highlightthickness=0, bd=0)
        self.keyboard.pack(fill="x", padx=2, pady=(2, 4))

        # Keep stop and live coordinates visible even on short displays.
        area = row(self)
        area.pack_configure(expand=True, fill="both")
        view = tk.Canvas(area, highlightthickness=0, background=PANEL, height=1, width=1)
        scroll = ttk.Scrollbar(area, orient="vertical", command=view.yview)
        view.configure(yscrollcommand=scroll.set)
        view.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")
        body = ttk.Frame(view)
        body_id = view.create_window(0, 0, anchor="nw", window=body)
        view.bind("<Configure>", lambda e: view.itemconfigure(body_id, width=e.width))
        body.bind("<Configure>", lambda e: view.configure(scrollregion=view.bbox("all")))

        def wheel(event):
            if str(event.widget).startswith(str(area)) and body.winfo_height() > view.winfo_height():
                view.yview_scroll(-1 if event.delta > 0 else 1, "units")
        root.bind("<MouseWheel>", wheel, add="+")
        self.step = self.selector(body, "步长 mm", ("0.1", "1", "5"))
        pad = row(body)
        for col in range(3):
            pad.columnconfigure(col, weight=1, uniform="pad")
        for direction, label, r, c in (("Up", "↑  Y+", 0, 1), ("Down", "↓  Y−", 2, 1),
                                       ("Left", "←  X+", 1, 0), ("Right", "X−  →", 1, 2)):
            key = ttk.Button(pad, text=label, command=lambda d=direction: self.jog(d), takefocus=False)
            key.grid(row=r, column=c, sticky="ew", padx=2, pady=2)
            self.actions.append(("xy", key))
        ttk.Label(pad, text="XY", anchor="center", style="Muted.TLabel").grid(row=1, column=1)
        target = row(body)
        self.coords = []
        for axis in "XY":
            ttk.Label(target, text=axis).pack(side="left", padx=(3, 2))
            field = ttk.Entry(target, width=5, font="TkDefaultFont")
            field.pack(side="left", expand=True, fill="x", padx=(0, 4))
            field.bind("<Return>", lambda e: root.canvas.focus_set())
            self.coords.append(field)
        self.actions.append(("xy", button(target, "前往 mm", self.goto)))
        self.zstep = self.selector(body, "Z 轴 µs", ("10", "20", "50"))
        zrow = row(body)
        for title, sign in (("抬高", -1), ("下降", 1), ("抬至顶", 0)):
            self.actions.append(("z", button(zrow, title, lambda s=sign: self.z_move(s))))
        self.gstep = self.selector(body, "夹爪 脉冲", ("100", "200", "400"), 0)
        grow = row(body)
        for title, sign in (("张开 ＋", 1), ("收拢 −", -1)):
            self.actions.append(("grip", button(grow, title, lambda s=sign: self.grip_move(s))))
        self.hint = ttk.Label(body, style="Muted.TLabel", wraplength=300)
        self.hint.pack(anchor="w", pady=7)
        self.install_keys()
        self.scan()
        self.render()
        self.timer = self.after(30, self.poll)

    def selector(self, body, title, choices, initial=1):
        bar = row(body)
        bar.pack_configure(pady=(12, 3))
        ttk.Label(bar, text=title, width=10).pack(side="left")
        var = tk.StringVar(value=choices[initial])
        buttons = {}
        def choose(value):
            var.set(value)
            for name, btn in buttons.items():
                btn.configure(style="Primary.TButton" if value == name else "TButton")
            self.root.canvas.focus_set()
        for option in choices:
            buttons[option] = button(bar, option, lambda v=option: choose(v))
        choose(choices[initial])
        return var

    def scan(self):
        try:
            devices = link.ports()
        except OSError as exc:
            self.root.status(str(exc))
            return
        names = [p.device for p in devices]
        boards = [p.device for p in devices if (p.vid, p.pid) == (0x0483, 0x5740)]
        self.port.configure(values=names)
        if self.port.get() not in names:
            self.port.set(boards[0] if len(boards) == 1 else "")

    def toggle_port(self):
        if self.link:
            self.disconnect()
            return
        name = self.port.get()
        if not name:
            self.root.status("请先选择主控的 COM 端口，再打开串口")
            return
        try:
            self.link = link.Link(link.connect(name), self.log)
        except (RuntimeError, OSError, ValueError) as exc:
            self.root.status(f"{name} 打开失败，请检查串口是否被占用。{exc}")
            return
        self.toggle.configure(text="关闭串口")
        self.port.configure(state="disabled")
        self.refresh.configure(state="disabled")
        self.root.canvas.focus_set()
        self.root.status(f"{name}  ·  115200  ·  等待主控反馈")
        self.render()

    def disconnect(self, error=None):
        old, self.link = self.link, None
        self.keys.set(False)
        self.held.clear()
        if old:
            try:
                old.port.close()
            except OSError:
                pass
        self.port.configure(state="readonly")
        self.refresh.configure(state="normal")
        self.toggle.configure(text="打开串口")
        for field in self.coords:
            field.delete(0, "end")
        self.root.status(f"串口断开  {error}" if error else "串口已关闭")
        self.render()

    def poll(self):
        try:
            if self.link:
                self.link.tick()
                if self.link and self._display != (self.link.current, bool(self.link.on_read)):
                    self.render()
        except (OSError, ValueError) as exc:
            self.disconnect(exc)
        finally:
            self.timer = self.after(35, self.poll)

    def render(self):
        state = self.link.current if self.link else None
        waiting = bool(self.link and self.link.on_read)
        self._display = (state, waiting)
        idle = bool(state and state.idle and not waiting)
        xy_ok = idle and state.ready_xy
        reason = "未连接" if not self.link else "等待状态"
        if state:
            reason = state.reason or ("读取中" if waiting else "就绪" if xy_ok else "XY 已锁定")
        self.condition.configure(text=reason)
        self.meter.show(state)
        self.hint.configure(text=("请先抬高 Z，再点动 XY" if idle and not xy_ok else
                                  "夹爪基准未建立" if idle and not state.grip_base else
                                  "停止为串口命令，需主控响应" if link.serial else
                                  "请安装 pyserial"))
        self.stop.configure(state="normal" if self.link else "disabled")
        self.keyboard.configure(state="normal" if self.link else "disabled",
                                text="键盘控制已开启" if self.keys.get() else "启用键盘控制",
                                fg=CYAN if self.keys.get() else TEXT,
                                bg="#193542" if self.keys.get() else PANEL)
        for kind, widget in self.actions:
            ok = xy_ok if kind == "xy" else idle and (kind != "grip" or state.grip_base)
            widget.configure(state="normal" if ok else "disabled")
        self.root.record_btn.configure(state="normal" if idle and self.root.picked else "disabled")

    def send(self, cmd):
        if not self.link:
            return
        try:
            if not self.link.command(cmd):
                self.root.status("指令未发送，请等待静止并检查主控状态")
        except (OSError, ValueError) as exc:
            self.disconnect(exc)
        self.render()

    def set_target(self, x, y):
        """把"前往"的两个输入框填上给定坐标（物体标定选中时自动调用）。"""
        for field, value in zip(self.coords, (x, y)):
            field.delete(0, "end")
            field.insert(0, f"{value:.1f}")

    def jog(self, direction):
        self.send(f"step {self.step.get()}\n{ARROWS[direction]}")

    def goto(self):
        values = [entry.get().strip() for entry in self.coords]
        if any(not re.fullmatch(r"[0-9]{1,3}(?:\.[0-9])?", v) or float(v) > limit
               for v, limit in zip(values, self.root.travel)):
            x, y = self.root.travel
            self.root.status(f"请输入目标 X 0–{x:g}、Y 0–{y:g} mm，最多一位小数")
            return
        self.root.canvas.focus_set()
        self.send("go " + " ".join(values))

    def z_move(self, sign):
        state = self.link.current if self.link else None
        if state:
            target = self.top if not sign else state.z + sign * int(self.zstep.get())
            target = max(self.top, min(target, self.bottom, state.z_max))
            if target != state.z:
                self.send(f"z {target}")
            else:
                self.root.status("Z 已到设定边界")

    def grip_move(self, sign):
        state = self.link.current if self.link else None
        if state and state.grip_base:
            delta = sign * int(self.gstep.get())
            if self.closed <= state.grip + delta <= self.opened:
                self.send(f"grip move {delta}")
            else:
                self.root.status("夹爪步长超出行程，请减小步长")

    def install_keys(self):
        # Tk notebook and text class bindings may consume arrows before the
        # toplevel sees them. Give only this window a higher-priority bindtag.
        tag = f"CoreXYKeys{id(self)}"
        self.root.bind_class(tag, "<KeyPress>", self.key_down)
        self.root.bind_class(tag, "<KeyRelease>", self.key_up)

        def attach(widget):
            if widget.winfo_toplevel() != self.root or isinstance(widget, tk.Menu):
                return
            widget.bindtags((tag, *widget.bindtags()))
            for child in widget.winfo_children():
                attach(child)

        attach(self.root)
        self.root.bind("<FocusOut>", self.focus_out, add="+")

    def toggle_keys(self):
        self.held.clear()
        self.root.canvas.focus_set()
        self.render()
        self.root.status("键盘已开启    ← → ↑ ↓ 点动 XY    , . 升降 Z    [ ] 开合夹爪"
                         if self.keys.get() else "键盘控制已关闭")

    def focus_out(self, event):
        if event.widget is self.root:
            self.held.clear()

    @staticmethod
    def key_name(event):
        # Windows VK codes also cover OEM punctuation under non-US keyboard layouts.
        if sys.platform == "win32":
            vk = getattr(event, "keycode", None)
            if vk in WINDOWS_KEYS:
                return WINDOWS_KEYS[vk]
        return event.keysym

    def key_up(self, event):
        self.held.discard(self.key_name(event))

    def key_down(self, event):
        if not self.link or event.widget.winfo_toplevel() != self.root or self.root.grab_current():
            return
        key = self.key_name(event)
        if key == "Escape":
            if key not in self.held:
                self.held.add(key)
                self.send("stop")
            return "break"
        # Windows Tk uses 0x8 for Num Lock and 0x20000 for Alt.
        alt_mask = 0x20000 if sys.platform == "win32" else 0x8
        if not self.keys.get() or event.state & (0x4 | alt_mask):
            return
        if event.widget.winfo_class() in ("Entry", "TEntry", "TCombobox", "Spinbox", "TSpinbox"):
            if key in ARROWS or key in AUX_KEYS:
                self.root.status("正在编辑坐标，按 Enter 或点击图像恢复键盘控制")
            return
        if event.widget.winfo_class() == "Text" and event.widget.cget("state") != "disabled":
            return
        if key not in ARROWS and key not in AUX_KEYS:
            return
        if key in self.held:
            return "break"
        self.held.add(key)
        state = self.link.current
        if not state or self.link.on_read:
            self.root.status("按键未执行，正在等待主控反馈")
        elif not state.idle:
            self.root.status(f"按键未执行，{state.reason}")
        elif key in ARROWS:
            if state.ready_xy:
                self.jog(key)
            else:
                self.root.status("XY 未就绪，请检查 Z 高度和主控状态")
        else:
            axis, sign = AUX_KEYS[key]
            if axis == "z":
                self.z_move(sign)
            elif state.grip_base:
                self.grip_move(sign)
            else:
                self.root.status("夹爪基准未建立")
        return "break"
