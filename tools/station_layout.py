"""Native dashboard and the two service views."""

import tkinter as tk
from tkinter import ttk

from station_link import PID_FIELDS, RATE_DEFAULTS
from station_widgets import (
    AMBER,
    BG,
    BLUE,
    CYAN,
    GRID,
    INK,
    MUTED,
    NUM,
    PANEL,
    PINK,
    TINT,
    TRACES,
    UI,
    Attitude,
    Channels,
    Trace,
)

__all__ = ["AMBER", "BLUE", "CYAN", "INK", "MUTED", "PINK", "TINT", "build", "highlight"]


def label(parent, text, color=INK, size=10, bold=False, mono=False, **opts):
    font = (NUM if mono else UI, size, "bold" if bold else "normal")
    return tk.Label(parent, text=text, bg=parent["bg"], fg=color, font=font, bd=0, **opts)


def action(parent, text, callback, primary=False, compact=False):
    button = tk.Button(
        parent,
        text=text,
        command=callback,
        relief="flat",
        overrelief="flat",
        bg=CYAN if primary else TINT,
        fg=BG if primary else INK,
        padx=10 if compact else 15,
        pady=4 if compact else 7,
        activebackground="#86eee0" if primary else "#304965",
        activeforeground=BG if primary else INK,
        disabledforeground="#698197",
        font=(UI, 9 if compact else 10, "bold"),
        bd=0,
        highlightthickness=0,
        cursor="hand2",
    )
    return button


def entry(parent, text, width=8):
    field = tk.Entry(
        parent,
        bg=BG,
        fg=INK,
        insertbackground=CYAN,
        selectbackground="#1d6576",
        relief="flat",
        highlightthickness=1,
        highlightbackground=GRID,
        highlightcolor=CYAN,
        font=(NUM, 12),
        width=width,
        justify="center",
    )
    field.insert(0, text)
    return field


def card(parent, title, **grid):
    panel = tk.Frame(parent, bg=PANEL, highlightthickness=1, highlightbackground="#213249")
    panel.grid(sticky="nsew", **grid)
    bar = tk.Frame(panel, bg=PANEL)
    bar.pack(fill="x", padx=16, pady=(10, 6))
    tk.Frame(bar, width=3, height=14, bg=CYAN).pack(side="left", padx=(0, 8))
    label(bar, title, size=11, bold=True).pack(side="left")
    return panel, bar


def segments(parent, names, callback, small=False):
    group = tk.Frame(parent, bg=parent["bg"])
    buttons = {}
    for key, name in names:
        btn = action(group, name, lambda k=key: callback(k), compact=small)
        btn.pack(side="left", padx=2)
        buttons[key] = btn
    return group, buttons


def highlight(buttons, current):
    for key, b in buttons.items():
        b.config(
            fg=CYAN if current == key else MUTED, bg="#153b44" if current == key else b.master["bg"]
        )


def build(app):
    root = app.root
    root.title("Moon Flight  ·  飞控地面站")
    root.configure(bg=BG)
    root.minsize(1080, 690)
    root.geometry(
        f"{min(1460, root.winfo_screenwidth() - 40)}x{min(920, root.winfo_screenheight() - 80)}"
    )
    root.protocol("WM_DELETE_WINDOW", app.on_close)
    style = ttk.Style(root)
    style.theme_use("clam")
    style.configure(
        "TCombobox",
        foreground=INK,
        fieldbackground=TINT,
        background=TINT,
        bordercolor=GRID,
        arrowcolor=MUTED,
        lightcolor=GRID,
        darkcolor=GRID,
        padding=5,
    )
    style.map(
        "TCombobox",
        fieldbackground=[("readonly", TINT)],
        foreground=[("readonly", INK)],
        selectbackground=[("readonly", TINT)],
        selectforeground=[("readonly", CYAN)],
    )
    root.option_add("*TCombobox*Listbox.background", PANEL)
    root.option_add("*TCombobox*Listbox.foreground", INK)
    root.option_add("*TCombobox*Listbox.selectBackground", TINT)
    top = tk.Frame(root, bg=BG)
    top.pack(fill="x", padx=19, pady=(13, 12))
    logo = tk.Canvas(top, width=44, height=40, bg=BG, highlightthickness=0)
    logo.pack(side="left")
    logo.create_oval(4, 4, 36, 36, fill=CYAN, width=0)
    logo.create_oval(13, 0, 42, 29, fill=BG, width=0)
    logo.create_polygon(12, 26, 39, 6, 28, 28, 25, 19, fill=INK)
    label(top, "MOON FLIGHT", size=15, bold=True).pack(side="left", padx=(3, 28))
    tabs, app.tabs = segments(
        top, [("main", "飞行监控"), ("tune", "参数调试"), ("log", "系统诊断")], app.switch
    )
    tabs.pack(side="left")
    app.record_btn = action(top, "●   记录 CSV", app.toggle_recording)
    app.record_btn.pack(side="right")
    app.sim_btn = action(top, "启动模拟", app.toggle_simulate)
    app.sim_btn.pack(side="right", padx=9)
    app.clock = label(top, "", MUTED, 11, mono=True)
    app.clock.pack(side="right", padx=10)
    line = tk.Frame(root, bg=PANEL)
    line.pack(fill="x", padx=18, pady=(0, 12))
    app.status_label = label(line, "●  未连接", MUTED, 10, True, width=12)
    app.status_label.pack(side="left", padx=7, pady=11)
    tk.Frame(line, bg=GRID, width=1, height=20).pack(side="left", padx=(0, 13))
    label(line, "串口", MUTED).pack(side="left")
    app.port_entry = ttk.Combobox(line, width=10, font=(NUM, 11), postcommand=app.refresh_ports)
    app.port_entry.pack(side="left", padx=8)
    label(line, "波特率", MUTED).pack(side="left", padx=(7, 0))
    app.baud_box = ttk.Combobox(
        line, width=8, font=(NUM, 11), values=(57600, 115200, 230400, 460800, 921600)
    )
    app.baud_box.set("115200")
    app.baud_box.pack(side="left", padx=8)
    app.connect_btn = action(line, "连接串口", app.toggle_connection, True, True)
    app.connect_btn.pack(side="left", padx=(6, 0))
    app.link_label = label(line, "等待遥测", MUTED)
    app.link_label.pack(side="right", padx=17)
    bottom = tk.Frame(root, bg=BG)
    bottom.pack(side="bottom", fill="x", padx=20, pady=(9, 10))
    app.notice = label(bottom, "选择串口或启动离线模拟。", MUTED, 9, anchor="w")
    app.notice.pack(side="left", fill="x", expand=True)
    app.counter = label(bottom, "", MUTED, 9)
    app.counter.pack(side="right")
    app.views = {}
    for name in app.tabs:
        body = tk.Frame(root, bg=BG)
        app.views[name] = body
        body.rowconfigure(0, weight=1)
        body.columnconfigure(0, weight=1)
    main(app, app.views["main"])
    tuning(app, app.views["tune"])
    diagnostics(app, app.views["log"])


def main(app, view):
    view.rowconfigure(0, weight=56, uniform="row")
    view.rowconfigure(1, weight=44, uniform="row")
    view.columnconfigure(0, weight=56, uniform="col")
    view.columnconfigure(1, weight=44, uniform="col")
    panel, bar = card(view, "飞行姿态", row=0, column=0, padx=(0, 6), pady=(0, 6))
    app.att_state = label(bar, "相对航向", MUTED, 9)
    app.att_state.pack(side="right")
    strip = tk.Frame(panel, bg=PANEL)
    strip.pack(side="bottom", fill="x", padx=12, pady=8)
    app.angles = []
    for i, (title, color) in enumerate(zip(("横滚  ROLL", "俯仰  PITCH", "偏航  YAW"), TRACES)):
        strip.columnconfigure(i, weight=1, uniform="cells")
        label(strip, title, MUTED, 9).grid(row=0, column=i)
        item = label(strip, "—", color, 17, True, True)
        item.grid(row=1, column=i)
        app.angles.append(item)
    app.craft = Attitude(panel)
    app.craft.pack(fill="both", expand=True, padx=1)
    sensors = tk.Frame(view, bg=BG)
    sensors.grid(row=0, column=1, padx=(6, 0), pady=(0, 6), sticky="nsew")
    sensors.columnconfigure(0, weight=1)
    sensors.rowconfigure(0, weight=46, uniform="sensor")
    sensors.rowconfigure(1, weight=54, uniform="sensor")
    panel, bar = card(sensors, "惯性传感器", row=0, column=0, pady=(0, 6))
    label(bar, "ICM-42688", MUTED, 10, mono=True).pack(side="right")
    table = tk.Frame(panel, bg=PANEL)
    table.pack(fill="both", expand=True, padx=15, pady=(0, 7))
    app.imu_labels = []
    for i, text in enumerate(("", "X", "Y", "Z")):
        table.columnconfigure(i, weight=1, uniform="ax")
        label(table, text, TRACES[i - 1], 10, True, True).grid(row=0, column=i)
    for i, name in enumerate(("加速度  g", "角速度  °/s")):
        table.rowconfigure(i + 1, weight=1)
        label(table, name, MUTED, 9).grid(row=i + 1, column=0, sticky="w")
        for j in range(3):
            item = label(table, "—", INK, 13, True, True)
            item.grid(row=i + 1, column=j + 1)
            app.imu_labels.append(item)
    panel, bar = card(sensors, "定位与气压", row=1, column=0, pady=(6, 0))
    app.gps_fix_label = label(bar, "无定位", MUTED, 9, True)
    app.gps_fix_label.pack(side="right")
    table = tk.Frame(panel, bg=PANEL)
    table.pack(fill="both", expand=True, padx=16, pady=(0, 9))
    for i, (title, attr) in enumerate(
        [
            ("气压高度", "alt_label"),
            ("温度", "temp_label"),
            ("卫星数量", "gps_snum_label"),
            ("海拔", "gps_alt_label"),
            ("纬度", "gps_lat_label"),
            ("经度", "gps_lng_label"),
            ("地速", "gps_speed"),
            ("垂直速度", "gps_vertical"),
        ]
    ):
        r, c = i // 2, (i % 2) * 2
        table.rowconfigure(r, weight=1)
        table.columnconfigure(c + 1, weight=1, uniform="gps")
        label(table, title, MUTED, 9).grid(row=r, column=c, sticky="w")
        item = label(table, "—", INK, 11, mono=True)
        item.grid(row=r, column=c + 1, sticky="e", padx=(0, 22 if c == 0 else 0))
        setattr(app, attr, item)
    panel, bar = card(view, "实时波形", row=1, column=0, padx=(0, 6), pady=(6, 0))
    group, app.modes = segments(bar, [(k, k) for k in Trace.SERIES], app.select_trace, True)
    group.pack(side="right")
    app.plot = Trace(panel)
    app.plot.pack(fill="both", expand=True, pady=(0, 7))
    panel, bar = card(view, "遥控输入", row=1, column=1, padx=(6, 0), pady=(6, 0))
    app.rc_label = label(bar, "等待通道数据", MUTED, 9)
    app.rc_label.pack(side="right")
    app.rc = Channels(panel)
    app.rc.pack(fill="both", expand=True, pady=(0, 10))


def tuning(app, view):
    panel, bar = card(view, "响应曲线", row=0, column=0, padx=(0, 6))
    group, app.tune_modes = segments(bar, [(k, k) for k in Trace.SERIES], app.select_trace, True)
    group.pack(side="right")
    app.tune_plot = Trace(panel)
    app.tune_plot.pack(fill="both", expand=True, pady=8)
    transport = tk.Frame(panel, bg=PANEL)
    transport.pack(fill="x", padx=15, pady=10)
    app.span = ttk.Combobox(transport, width=4, values=(5, 10, 20, 30), state="readonly", font=(NUM, 11))
    app.span.set(10)
    app.span.pack(side="left")
    label(transport, "秒", MUTED).pack(side="left", padx=(5, 12))
    for text, cmd in [
        ("前移", lambda: app.pan(-1)),
        ("后移", lambda: app.pan(1)),
        ("回到实时", lambda: app.pan(0)),
    ]:
        action(transport, text, cmd, compact=True).pack(side="left", padx=3)
    app.pan_state = label(transport, "实时", CYAN, 9)
    app.pan_state.pack(side="right")
    axis = tk.Frame(panel, bg=PANEL)
    axis.pack(fill="x", padx=15, pady=(0, 17))
    label(axis, "纵轴范围", MUTED).pack(side="left", padx=(0, 10))
    app.bounds = []
    for _ in range(2):
        box = entry(axis, "")
        box.pack(side="left", padx=3, ipady=4)
        app.bounds.append(box)
    action(axis, "应用", app.set_range, compact=True).pack(side="left", padx=5)
    action(axis, "自动", lambda: app.set_range(True), compact=True).pack(side="left")
    panel, bar = card(view, "角速度 PID", row=0, column=1, padx=(6, 0))
    panel.configure(width=380)
    inner = tk.Frame(panel, bg=PANEL)
    inner.pack(fill="both", padx=17, pady=12)
    for i, title in enumerate(("", "横滚", "俯仰", "偏航")):
        label(inner, title, MUTED, 10).grid(row=0, column=i, pady=4)
    for i, name in enumerate(PID_FIELDS):
        row, col = 1 + i // 3, 1 + i % 3
        if col == 1:
            label(inner, ("Kp", "Ki", "Kd", "上限")[row - 1], INK, 11, True).grid(
                row=row, column=0, padx=(0, 7)
            )
        box = entry(inner, f"{RATE_DEFAULTS[i]:.4f}" if i < 9 else str(RATE_DEFAULTS[i]))
        box.grid(row=row, column=col, padx=5, pady=7, ipady=7)
        box.bind("<KeyRelease>", app.mark_edit)
        box.bind("<<Paste>>", app.mark_edit)
        setattr(app, name, box)
    label(inner, "°/s", MUTED).grid(row=4, column=2, sticky="w")
    buttons = tk.Frame(panel, bg=PANEL)
    buttons.pack(fill="x", padx=18, pady=4)
    app.read_btn = action(buttons, "读取参数", app.query_pid_params)
    app.write_btn = action(buttons, "写入整组", app.send_tune_params, True)
    app.read_btn.pack(side="left")
    app.write_btn.pack(side="left", padx=8)
    action(buttons, "恢复回读值", app.restore, compact=True).pack(side="right")
    app.tune_state = label(panel, "连接后先读取飞控参数", AMBER, 10)
    app.tune_state.pack(anchor="w", padx=18, pady=10)
    app.current_params_label = label(panel, "等待回读", MUTED, 10, justify="left")
    app.current_params_label.pack(anchor="w", padx=18)
    label(panel, "仅在锁定状态下允许写入。", MUTED, 9).pack(side="bottom", padx=18, pady=12, anchor="w")


def diagnostics(app, view):
    view.rowconfigure(1, weight=3)
    panel, bar = card(view, "RT-Thread 时序快照", row=0, column=0, pady=(0, 6))
    app.probe = action(bar, "读取 fc_status", app.query_status, True, True)
    app.probe.pack(side="right")
    app.probe_time = label(bar, "未读取", MUTED, 9)
    app.probe_time.pack(side="right", padx=14)
    board = tk.Frame(panel, bg=PANEL)
    board.pack(fill="both", expand=True, padx=18, pady=(3, 12))
    app.diag_fields = {}
    for i, (key, name) in enumerate(
        [
            ("wake_max", "唤醒峰值"),
            ("max_cycles", "计算峰值"),
            ("response_max", "响应峰值"),
            ("jitter_max", "周期抖动峰值"),
            ("over_budget", "超出 125 µs"),
            ("missed", "控制漏拍"),
            ("late", "延迟唤醒"),
            ("rejected", "样本拒绝"),
            ("timer_timeouts", "定时器超时"),
            ("rx_missed", "接收漏拍"),
            ("nav_missed", "导航漏拍"),
            ("telemetry_missed", "遥测漏拍"),
            ("telemetry_errors", "遥测错误"),
            ("uart_overflows", "串口溢出"),
            ("spi_errors", "SPI 错误"),
            ("imu_empty", "IMU 无新样本"),
            ("imu_stale", "IMU 连续缺样"),
            ("stale_output", "过期指令拦截"),
            ("dshot_errors", "DShot 异常"),
        ]
    ):
        r, c = i // 5, (i % 5) * 2
        board.columnconfigure(c + 1, weight=1, uniform="d")
        board.rowconfigure(r, weight=1)
        label(board, name, MUTED, 9).grid(row=r, column=c, sticky="w")
        app.diag_fields[key] = label(board, "—", INK, 11, True, True)
        app.diag_fields[key].grid(row=r, column=c + 1, sticky="e", padx=(0, 18), pady=7)
    panel, bar = card(view, "事件日志", row=1, column=0, pady=(6, 0))
    action(bar, "清空", app.clear_log, compact=True).pack(side="right")
    app.log_text = tk.Text(
        panel,
        state="disabled",
        height=8,
        bg=PANEL,
        fg=INK,
        font=(UI, 10),
        bd=0,
        wrap="word",
        highlightthickness=0,
        spacing3=5,
        padx=15,
    )
    scroll = tk.Scrollbar(panel, orient="vertical", command=app.log_text.yview)
    scroll.pack(side="right", fill="y", pady=8, padx=(0, 10))
    app.log_text.config(yscrollcommand=scroll.set)
    app.log_text.pack(fill="both", expand=True, pady=7)
    app.log_text.tag_config("when", foreground=MUTED, font=(NUM, 11))
    app.log_text.tag_config("problem", foreground=AMBER)
