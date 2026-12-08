import math
import queue
import re
import threading
import tkinter as tk
from tkinter import messagebox, ttk

import serial
import serial.tools.list_ports


class CarSerialGUI:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.root.title("2024H 自动行驶小车 - 无线调参 & 轨迹串口助手")
        self.root.geometry("980x660")

        self.ser: serial.Serial | None = None
        self.rx_thread: threading.Thread | None = None
        self.running = False
        self.rx_queue: queue.Queue[str] = queue.Queue()
        self.track_points: list[tuple[float, float]] = []
        self.last_yaw_deg: float = 0.0

        self._build_ui()
        self._refresh_ports()
        self.root.bind("<space>", lambda _e: self._send_raw("T"))
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        self.root.after(30, self._poll_rx)

    def _build_ui(self) -> None:
        # 1. 顶部串口连接栏
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill=tk.X)

        ttk.Label(top, text="串口:").pack(side=tk.LEFT)
        self.port_var = tk.StringVar()
        self.port_cb = ttk.Combobox(top, textvariable=self.port_var, width=12, state="readonly")
        self.port_cb.pack(side=tk.LEFT, padx=4)

        ttk.Button(top, text="刷新", command=self._refresh_ports, width=6).pack(side=tk.LEFT, padx=2)

        ttk.Label(top, text="波特率:").pack(side=tk.LEFT, padx=(10, 2))
        self.baud_var = tk.StringVar(value="9600")
        ttk.Combobox(
            top, textvariable=self.baud_var, values=["9600", "115200"], width=8, state="readonly"
        ).pack(side=tk.LEFT, padx=2)

        self.btn_conn = ttk.Button(top, text="连接串口", command=self._toggle_conn, width=10)
        self.btn_conn.pack(side=tk.LEFT, padx=8)

        self.status_lbl = ttk.Label(top, text="未连接", foreground="red")
        self.status_lbl.pack(side=tk.LEFT, padx=6)

        ttk.Label(top, text="提示: 按空格键可随时急停 (T)", foreground="gray").pack(side=tk.RIGHT)

        # 主体左右分栏
        main = ttk.Frame(self.root, padding=(8, 0, 8, 8))
        main.pack(fill=tk.BOTH, expand=True)

        left = ttk.Frame(main, width=360)
        left.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))

        right = ttk.Frame(main)
        right.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # 2. 左侧: 发车/急停 + 模式 + PID + 路径参数
        ctrl_box = ttk.LabelFrame(left, text="控制与模式", padding=8)
        ctrl_box.pack(fill=tk.X, pady=(0, 8))

        btn_row = ttk.Frame(ctrl_box)
        btn_row.pack(fill=tk.X, pady=(0, 6))
        tk.Button(
            btn_row,
            text="▶ 发车 (G)",
            bg="#2e7d32",
            fg="white",
            font=("Microsoft YaHei", 11, "bold"),
            command=lambda: self._send_raw("G"),
            height=2,
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        tk.Button(
            btn_row,
            text="■ 急停 (T)",
            bg="#c62828",
            fg="white",
            font=("Microsoft YaHei", 11, "bold"),
            command=lambda: self._send_raw("T"),
            height=2,
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(4, 0))

        mode_names = [
            ("1:题目1(A->B停线)", 1),
            ("2:题目2(矩形单圈)", 2),
            ("3:题目3(8字单圈)", 3),
            ("4:题目4(4圈8字)", 4),
            ("5:跑圈测地图+调PID", 5),
        ]
        self.mode_var = tk.IntVar(value=1)
        mode_grid = ttk.Frame(ctrl_box)
        mode_grid.pack(fill=tk.X)
        for idx, (label, val) in enumerate(mode_names):
            ttk.Radiobutton(
                mode_grid,
                text=label,
                value=val,
                variable=self.mode_var,
                command=lambda v=val: self._send_cmd(f"M{v};"),
            ).grid(row=idx // 2, column=idx % 2, sticky=tk.W, padx=4, pady=2)

        # PID 参数调节
        pid_box = ttk.LabelFrame(left, text="PID 与速度调节 (即时生效)", padding=8)
        pid_box.pack(fill=tk.X, pady=(0, 8))

        self.kp_var = tk.DoubleVar(value=6.5)
        self.kd_var = tk.DoubleVar(value=2.0)
        self.spd_var = tk.DoubleVar(value=18.0)

        self._make_tuner_row(pid_box, 0, "循迹 Kp:", self.kp_var, 0.5, "P")
        self._make_tuner_row(pid_box, 1, "循迹 Kd:", self.kd_var, 0.5, "D")
        self._make_tuner_row(pid_box, 2, "基础速度:", self.spd_var, 2.0, "S")

        # 路径参数
        path_box = ttk.LabelFrame(left, text="自定义距离与旋转角度", padding=8)
        path_box.pack(fill=tk.X, pady=(0, 8))

        self.ab_var = tk.DoubleVar(value=150.0)
        self.bc_var = tk.DoubleVar(value=150.0)
        self.ang_var = tk.DoubleVar(value=0.0)

        self._make_tuner_row(path_box, 0, "AB 距离(cm):", self.ab_var, 5.0, "A")
        self._make_tuner_row(path_box, 1, "BC 距离(cm):", self.bc_var, 5.0, "B")
        self._make_tuner_row(path_box, 2, "题3加角(+°):", self.ang_var, 1.0, "R")

        # 3. 右侧上方: 实时数据卡片
        info_box = ttk.LabelFrame(right, text="实时状态与坐标", padding=8)
        info_box.pack(fill=tk.X, pady=(0, 8))

        self.lbl_x = ttk.Label(info_box, text="X: 0.0 cm", font=("Consolas", 13, "bold"), foreground="#1565c0")
        self.lbl_x.pack(side=tk.LEFT, padx=10)
        self.lbl_y = ttk.Label(info_box, text="Y: 0.0 cm", font=("Consolas", 13, "bold"), foreground="#2e7d32")
        self.lbl_y.pack(side=tk.LEFT, padx=10)
        self.lbl_yaw = ttk.Label(info_box, text="Yaw: 0.0°", font=("Consolas", 13, "bold"), foreground="#ef6c00")
        self.lbl_yaw.pack(side=tk.LEFT, padx=10)
        self.lbl_ms = ttk.Label(info_box, text="M5 S0", font=("Consolas", 11))
        self.lbl_ms.pack(side=tk.LEFT, padx=10)

        ttk.Button(info_box, text="清空轨迹", command=self._clear_track).pack(side=tk.RIGHT)
        ttk.Button(info_box, text="静止校准(C)", command=self._calib_car).pack(side=tk.RIGHT, padx=4)

        # 4. 右侧中部: (X, Y) 实时轨迹图
        canvas_box = ttk.LabelFrame(right, text="实时 (X, Y) 运动轨迹图", padding=4)
        canvas_box.pack(fill=tk.BOTH, expand=True, pady=(0, 8))

        self.canvas = tk.Canvas(canvas_box, bg="#11161d", height=320)
        self.canvas.pack(fill=tk.BOTH, expand=True)
        self.canvas.bind("<Configure>", lambda _e: self._redraw_track())

        # 5. 右侧底部: 串口收发日志
        log_box = ttk.LabelFrame(right, text="串口收发日志", padding=6)
        log_box.pack(fill=tk.X)

        self.log_text = tk.Text(log_box, height=6, font=("Consolas", 9), state=tk.DISABLED)
        self.log_text.pack(fill=tk.X, pady=(0, 4))

        send_row = ttk.Frame(log_box)
        send_row.pack(fill=tk.X)
        self.manual_var = tk.StringVar()
        entry = ttk.Entry(send_row, textvariable=self.manual_var)
        entry.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 4))
        entry.bind("<Return>", lambda _e: self._send_manual())
        ttk.Button(send_row, text="发送", command=self._send_manual, width=8).pack(side=tk.LEFT)

    def _make_tuner_row(
        self, parent: ttk.Frame, row: int, label: str, var: tk.DoubleVar, step: float, prefix: str
    ) -> None:
        ttk.Label(parent, text=label, width=12).grid(row=row, column=0, sticky=tk.W, pady=3)
        ttk.Button(
            parent,
            text="-",
            width=3,
            command=lambda: self._step_send(var, -step, prefix),
        ).grid(row=row, column=1, padx=2)
        ttk.Entry(parent, textvariable=var, width=8, justify=tk.CENTER).grid(row=row, column=2, padx=2)
        ttk.Button(
            parent,
            text="+",
            width=3,
            command=lambda: self._step_send(var, +step, prefix),
        ).grid(row=row, column=3, padx=2)
        ttk.Button(
            parent,
            text="发送",
            width=5,
            command=lambda: self._send_cmd(f"{prefix}{var.get():.2f};"),
        ).grid(row=row, column=4, padx=(4, 0))

    def _step_send(self, var: tk.DoubleVar, delta: float, prefix: str) -> None:
        val = round(var.get() + delta, 2)
        var.set(val)
        self._send_cmd(f"{prefix}{val:.2f};")

    def _refresh_ports(self) -> None:
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_cb["values"] = ports
        if "COM15" in ports:
            self.port_var.set("COM15")
        elif "COM16" in ports:
            self.port_var.set("COM16")
        elif ports:
            self.port_var.set(ports[0])

    def _toggle_conn(self) -> None:
        if self.ser and self.ser.is_open:
            self._disconnect()
        else:
            self._connect()

    def _connect(self) -> None:
        port = self.port_var.get().strip()
        if not port:
            messagebox.showwarning("提示", "请先选择串口号")
            return
        try:
            self.ser = serial.Serial(port, int(self.baud_var.get()), timeout=0.05)
            self.running = True
            self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
            self.rx_thread.start()
            self.btn_conn.config(text="断开串口")
            self.status_lbl.config(text=f"已连接 {port}", foreground="green")
            self._append_log(f"[系统] 已连接 {port}")
        except Exception as exc:
            messagebox.showerror("连接失败", f"无法打开 {port}:\n{exc}\n\n如果选的是 COM15，请改试 COM16！")

    def _disconnect(self) -> None:
        self.running = False
        if self.ser and self.ser.is_open:
            self.ser.close()
        self.btn_conn.config(text="连接串口")
        self.status_lbl.config(text="未连接", foreground="red")
        self._append_log("[系统] 已断开")

    def _rx_loop(self) -> None:
        buf = ""
        while self.running and self.ser and self.ser.is_open:
            try:
                data = self.ser.read(128)
                if data:
                    buf += data.decode("utf-8", errors="ignore")
                    while "\n" in buf:
                        line, buf = buf.split("\n", 1)
                        line = line.strip()
                        if line:
                            self.rx_queue.put(line)
            except Exception:
                break

    def _poll_rx(self) -> None:
        while not self.rx_queue.empty():
            line = self.rx_queue.get_nowait()
            self._append_log(f"[Car] {line}")
            self._parse_telemetry(line)
        self.root.after(30, self._poll_rx)

    def _parse_telemetry(self, line: str) -> None:
        at = re.search(r"AutoTune\s+Kp=(\d+\.?\d*)\s+Kd=(\d+\.?\d*)", line)
        if at:
            self.kp_var.set(round(float(at.group(1)), 2))
            self.kd_var.set(round(float(at.group(2)), 2))
            return

        ms_map = re.search(r"MapSize\s+AB=(\d+\.?\d*)\s+BC=(\d+\.?\d*)", line)
        if ms_map:
            self.ab_var.set(round(float(ms_map.group(1)), 1))
            self.bc_var.set(round(float(ms_map.group(2)), 1))
            return

        m = re.search(r"X=(-?\d+\.?\d*)\s+Y=(-?\d+\.?\d*)\s+Yaw=(-?\d+\.?\d*)", line)
        if m:
            x = float(m.group(1))
            y = float(m.group(2))
            yaw = float(m.group(3))
            self.lbl_x.config(text=f"X: {x:.1f} cm")
            self.lbl_y.config(text=f"Y: {y:.1f} cm")
            self.lbl_yaw.config(text=f"Yaw: {yaw:.1f}°")

            ms = re.search(r"(M\d+\s+S\d+)", line)
            if ms:
                self.lbl_ms.config(text=ms.group(1))

            self.last_yaw_deg = yaw
            self.track_points.append((x, y))
            if len(self.track_points) > 2500:
                self.track_points.pop(0)
            self._redraw_track()

    def _clear_track(self) -> None:
        self.track_points.clear()
        self._redraw_track()

    def _calib_car(self) -> None:
        self._clear_track()
        self._send_cmd("C;")

    def _redraw_track(self) -> None:
        c = self.canvas
        c.delete("all")
        w = max(c.winfo_width(), 200)
        h = max(c.winfo_height(), 200)

        # 自动缩放以居中显示所有轨迹点
        if self.track_points:
            xs = [p[0] for p in self.track_points] + [0.0]
            ys = [p[1] for p in self.track_points] + [0.0]
            min_x, max_x = min(xs), max(xs)
            min_y, max_y = min(ys), max(ys)
            span = max(max_x - min_x, max_y - min_y, 60.0) * 1.25
            cx_world = (min_x + max_x) / 2.0
            cy_world = (min_y + max_y) / 2.0
        else:
            span = 120.0
            cx_world, cy_world = 0.0, 0.0

        scale = min(w, h) / span

        def to_px(wx: float, wy: float) -> tuple[float, float]:
            px = w / 2.0 + (wx - cx_world) * scale
            py = h / 2.0 - (wy - cy_world) * scale
            return px, py

        # 画 50cm 间距背景网格
        grid_step = 50.0
        gx_start = math.floor((cx_world - (w / 2.0) / scale) / grid_step) * grid_step
        gx_end = cx_world + (w / 2.0) / scale
        gx = gx_start
        while gx <= gx_end:
            px, _ = to_px(gx, 0.0)
            c.create_line(px, 0, px, h, fill="#1b2430")
            gx += grid_step

        gy_start = math.floor((cy_world - (h / 2.0) / scale) / grid_step) * grid_step
        gy_end = cy_world + (h / 2.0) / scale
        gy = gy_start
        while gy <= gy_end:
            _, py = to_px(0.0, gy)
            c.create_line(0, py, w, py, fill="#1b2430")
            gy += grid_step

        # 画坐标原点十字线
        ox, oy = to_px(0.0, 0.0)
        c.create_line(0, oy, w, oy, fill="#2e3d4f", dash=(4, 4))
        c.create_line(ox, 0, ox, h, fill="#2e3d4f", dash=(4, 4))
        c.create_oval(ox - 4, oy - 4, ox + 4, oy + 4, fill="#ffd54f", outline="")

        if len(self.track_points) >= 2:
            pts: list[float] = []
            for wx, wy in self.track_points:
                px, py = to_px(wx, wy)
                pts.extend([px, py])
            c.create_line(*pts, fill="#4fc3f7", width=2, smooth=True)

        if self.track_points:
            lx, ly = to_px(*self.track_points[-1])
            rad = math.radians(self.last_yaw_deg)
            ax = lx + 14.0 * math.cos(rad)
            ay = ly - 14.0 * math.sin(rad)
            c.create_line(lx, ly, ax, ay, fill="#ffeb3b", width=2, arrow=tk.LAST)
            c.create_oval(lx - 4, ly - 4, lx + 4, ly + 4, fill="#ff5252", outline="white")

        c.create_text(10, 10, anchor=tk.NW, text="网格: 50 cm / 格", fill="#78909c", font=("Microsoft YaHei", 9))

        if self.track_points:
            xs = [p[0] for p in self.track_points]
            ys = [p[1] for p in self.track_points]
            dx = max(xs) - min(xs)
            dy = max(ys) - min(ys)
            stat_txt = f"X跨度: {dx:.1f} cm [{min(xs):.1f} ~ {max(xs):.1f}]   Y跨度: {dy:.1f} cm [{min(ys):.1f} ~ {max(ys):.1f}]"
            c.create_text(w - 10, 10, anchor=tk.NE, text=stat_txt, fill="#80deea", font=("Consolas", 9, "bold"))

    def _send_raw(self, text: str) -> None:
        if not (self.ser and self.ser.is_open):
            self._append_log("[提示] 串口未连接")
            return
        try:
            self.ser.write(text.encode("utf-8"))
            self._append_log(f"[发送] {text}")
        except Exception as exc:
            self._append_log(f"[错误] {exc}")

    def _send_cmd(self, cmd: str) -> None:
        self._send_raw(cmd)

    def _send_manual(self) -> None:
        txt = self.manual_var.get().strip()
        if txt:
            self._send_raw(txt)
            self.manual_var.set("")

    def _append_log(self, msg: str) -> None:
        self.log_text.config(state=tk.NORMAL)
        self.log_text.insert(tk.END, msg + "\n")
        self.log_text.see(tk.END)
        self.log_text.config(state=tk.DISABLED)

    def _on_close(self) -> None:
        self._disconnect()
        self.root.destroy()


if __name__ == "__main__":
    app_root = tk.Tk()
    CarSerialGUI(app_root)
    app_root.mainloop()
