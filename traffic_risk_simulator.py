import csv
import math
import random
import tkinter as tk
from dataclasses import dataclass
from datetime import datetime
from tkinter import ttk, messagebox, filedialog


WINDOW_W = 1320
WINDOW_H = 720
CANVAS_W = 950
CANVAS_H = 450

LANE_COUNT = 3
ROAD_LEFT = 20
ROAD_RIGHT = CANVAS_W - 20
ROAD_TOP = 60
ROAD_BOTTOM = 380
LANE_HEIGHT_PX = (ROAD_BOTTOM - ROAD_TOP) / LANE_COUNT

WORLD_LENGTH_M = 300.0
PX_PER_M = (ROAD_RIGHT - ROAD_LEFT) / WORLD_LENGTH_M

TIME_STEP_S = 0.05
FRAME_INTERVAL_MS = 50
CAR_LENGTH_M = 4.5
CAR_DRAW_SIZE = 24

MAX_ACCEL_MPS2 = 2.0
MAX_BRAKE_MPS2 = 8.0
TIME_HEADWAY_S = 1.25
MIN_GAP_M = 5.0
RISK_SCALE_M = 6.0
RISK_TRIGGER_THRESHOLD = 0.46
BRAKE_TRIGGER_MPS2 = -2.5


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def lane_center_y(lane_pos):
    return ROAD_TOP + (lane_pos + 0.5) * LANE_HEIGHT_PX


@dataclass
class Vehicle:
    vid: int
    lane: int
    x: float
    speed: float
    desired_speed: float
    accel: float = 0.0
    lane_pos: float = 0.0

    target_lane: int | None = None
    lane_from: int | None = None
    lane_change_start: float = 0.0
    lane_change_duration: float = 1.5

    hard_brake_until: float = 0.0
    hard_brake_value: float = 0.0

    reaction_due: float | None = None
    reaction_source: int | None = None
    reaction_reason: str = ""
    cooldown_until: float = 0.0

    current_risk: float = 0.0
    max_risk: float = 0.0
    action_state: str = "正常"
    collided: bool = False

    rect_id: int | None = None
    text_id: int | None = None

    def __post_init__(self):
        self.lane_pos = float(self.lane)

    @property
    def is_changing(self):
        return self.target_lane is not None

    def effective_lane(self):
        return self.target_lane if self.target_lane is not None else self.lane


class TrafficSimulationApp:
    def __init__(self, root):
        self.root = root
        self.root.title("多车道交通风险传播交互仿真")
        self.root.geometry(f"{WINDOW_W}x{WINDOW_H}")
        self.root.minsize(1120, 650)

        self.running = True
        self.sim_time = 0.0
        self.vehicles = []
        self.next_id = 1
        self.selected_id = None
        self.spawn_accumulator = 0.0
        self.last_spawn_lane = -1
        self.records = []

        self._build_ui()
        self._draw_road()
        self.reset()
        self.root.after(FRAME_INTERVAL_MS, self.update_loop)


    def _build_ui(self):
        self.root.columnconfigure(0, weight=1)
        self.root.columnconfigure(1, weight=0)
        self.root.rowconfigure(0, weight=1)

        left = ttk.Frame(self.root, padding=8)
        left.grid(row=0, column=0, sticky="nsew")
        left.rowconfigure(0, weight=1)
        left.columnconfigure(0, weight=1)

        self.canvas = tk.Canvas(
            left,
            width=CANVAS_W,
            height=CANVAS_H,
            bg="#e7e7e7",
            highlightthickness=1,
            highlightbackground="#666666",
        )
        self.canvas.grid(row=0, column=0, sticky="nsew")

        self.status_var = tk.StringVar()
        self.risk_var = tk.StringVar()
        ttk.Label(left, textvariable=self.status_var).grid(row=1, column=0, sticky="w", pady=(8, 0))
        ttk.Label(left, textvariable=self.risk_var).grid(row=2, column=0, sticky="w", pady=(4, 0))

        panel = ttk.Frame(self.root, padding=(4, 8, 10, 8))
        panel.grid(row=0, column=1, sticky="ns")
        panel.columnconfigure(0, weight=1)
        panel.rowconfigure(3, weight=1)


        box = ttk.LabelFrame(panel, text="仿真控制", padding=8)
        box.grid(row=0, column=0, sticky="ew", pady=(0, 8))

        row = ttk.Frame(box)
        row.grid(row=0, column=0, sticky="ew")
        ttk.Button(row, text="暂停/继续", command=self.toggle_pause).pack(side="left", padx=(0, 4))
        ttk.Button(row, text="重置", command=self.reset).pack(side="left", padx=4)
        ttk.Button(row, text="导出CSV", command=self.export_csv).pack(side="left", padx=4)
        ttk.Button(row, text="生成结果图", command=self.generate_result_figures).pack(side="left", padx=(4, 0))

        ttk.Label(box, text="车辆流入强度（辆/秒）").grid(row=1, column=0, sticky="w", pady=(8, 0))
        self.inflow_var = tk.DoubleVar(value=0.75)
        ttk.Scale(box, from_=0.15, to=1.8, variable=self.inflow_var, orient="horizontal", length=290).grid(row=2, column=0, sticky="ew")
        self.inflow_label = ttk.Label(box)
        self.inflow_label.grid(row=3, column=0, sticky="w")


        box = ttk.LabelFrame(panel, text="车辆选择与人工干预", padding=8)
        box.grid(row=1, column=0, sticky="ew", pady=(0, 8))
        ttk.Label(box, text="车辆ID（也可直接点击车辆）").grid(row=0, column=0, sticky="w")
        self.vehicle_id_var = tk.StringVar()
        ent = ttk.Entry(box, textvariable=self.vehicle_id_var)
        ent.grid(row=1, column=0, sticky="ew", pady=(2, 4))
        ent.bind("<Return>", lambda _e: self.select_from_entry())
        ttk.Button(box, text="选择车辆", command=self.select_from_entry).grid(row=2, column=0, sticky="ew")

        ttk.Label(box, text="急刹减速度（m/s²）").grid(row=3, column=0, sticky="w", pady=(8, 0))
        self.brake_var = tk.DoubleVar(value=6.0)
        ttk.Scale(box, from_=2.0, to=9.0, variable=self.brake_var, orient="horizontal").grid(row=4, column=0, sticky="ew")
        self.brake_label = ttk.Label(box)
        self.brake_label.grid(row=5, column=0, sticky="w")

        ttk.Label(box, text="急刹持续时间（s）").grid(row=6, column=0, sticky="w", pady=(5, 0))
        self.brake_duration_var = tk.DoubleVar(value=1.8)
        ttk.Scale(box, from_=0.4, to=4.0, variable=self.brake_duration_var, orient="horizontal").grid(row=7, column=0, sticky="ew")
        self.brake_duration_label = ttk.Label(box)
        self.brake_duration_label.grid(row=8, column=0, sticky="w")

        row = ttk.Frame(box)
        row.grid(row=9, column=0, sticky="ew", pady=(8, 0))
        ttk.Button(row, text="左变道", command=lambda: self.manual_lane_change(-1)).pack(side="left", fill="x", expand=True, padx=(0, 3))
        ttk.Button(row, text="急刹", command=self.manual_brake).pack(side="left", fill="x", expand=True, padx=3)
        ttk.Button(row, text="右变道", command=lambda: self.manual_lane_change(1)).pack(side="left", fill="x", expand=True, padx=(3, 0))


        box = ttk.LabelFrame(panel, text="周围车辆反应参数", padding=8)
        box.grid(row=2, column=0, sticky="ew", pady=(0, 8))

        ttk.Label(box, text="跟随制动权重").grid(row=0, column=0, sticky="w")
        self.p_brake_var = tk.DoubleVar(value=0.65)
        ttk.Scale(box, from_=0.0, to=1.0, variable=self.p_brake_var, orient="horizontal").grid(row=1, column=0, sticky="ew")
        self.p_brake_label = ttk.Label(box)
        self.p_brake_label.grid(row=2, column=0, sticky="w")

        ttk.Label(box, text="避让变道权重").grid(row=3, column=0, sticky="w", pady=(5, 0))
        self.p_lane_var = tk.DoubleVar(value=0.28)
        ttk.Scale(box, from_=0.0, to=1.0, variable=self.p_lane_var, orient="horizontal").grid(row=4, column=0, sticky="ew")
        self.p_lane_label = ttk.Label(box)
        self.p_lane_label.grid(row=5, column=0, sticky="w")

        ttk.Label(box, text="平均反应时间（s）").grid(row=6, column=0, sticky="w", pady=(5, 0))
        self.reaction_time_var = tk.DoubleVar(value=0.8)
        ttk.Scale(box, from_=0.2, to=2.2, variable=self.reaction_time_var, orient="horizontal").grid(row=7, column=0, sticky="ew")
        self.reaction_label = ttk.Label(box)
        self.reaction_label.grid(row=8, column=0, sticky="w")
        ttk.Label(box, text="制动与变道按权重随机选择；无法安全变道时自动改为制动。", wraplength=280).grid(row=9, column=0, sticky="w", pady=(6, 0))


        box = ttk.LabelFrame(panel, text="事件日志", padding=6)
        box.grid(row=3, column=0, sticky="nsew")
        self.log_text = tk.Text(box, width=39, height=13, state="disabled")
        self.log_text.pack(fill="both", expand=True)

        for var in (self.inflow_var, self.brake_var, self.brake_duration_var, self.p_brake_var, self.p_lane_var, self.reaction_time_var):
            var.trace_add("write", lambda *_: self.refresh_labels())
        self.refresh_labels()

    def refresh_labels(self):
        self.inflow_label.config(text=f"{self.inflow_var.get():.2f} 辆/秒")
        self.brake_label.config(text=f"{self.brake_var.get():.1f} m/s²")
        self.brake_duration_label.config(text=f"{self.brake_duration_var.get():.1f} s")
        self.p_brake_label.config(text=f"{self.p_brake_var.get():.2f}")
        self.p_lane_label.config(text=f"{self.p_lane_var.get():.2f}")
        self.reaction_label.config(text=f"{self.reaction_time_var.get():.2f} s")

    def _draw_road(self):
        self.canvas.delete("road")
        self.canvas.create_rectangle(ROAD_LEFT, ROAD_TOP, ROAD_RIGHT, ROAD_BOTTOM, fill="#4a4a4a", outline="#202020", width=2, tags="road")
        for k in range(1, LANE_COUNT):
            y = ROAD_TOP + k * LANE_HEIGHT_PX
            x = ROAD_LEFT + 8
            while x < ROAD_RIGHT - 8:
                self.canvas.create_line(x, y, min(x + 18, ROAD_RIGHT), y, fill="#f2f2f2", width=2, tags="road")
                x += 32
        for lane in range(LANE_COUNT):
            y = lane_center_y(lane)
            self.canvas.create_text(55, y - 30, text=f"车道 {lane + 1}", fill="white", tags="road")
            self.canvas.create_line(72, y, 125, y, fill="white", width=2, arrow=tk.LAST, tags="road")
        self.canvas.create_text(CANVAS_W / 2, 28, text="固定视野：车辆从左侧持续进入，从右侧驶出", font=("Arial", 13, "bold"), fill="#222222", tags="road")


    def reset(self):
        for v in self.vehicles:
            if v.rect_id:
                self.canvas.delete(v.rect_id)
            if v.text_id:
                self.canvas.delete(v.text_id)
        self.vehicles.clear()
        self.next_id = 1
        self.selected_id = None
        self.vehicle_id_var.set("")
        self.sim_time = 0.0
        self.spawn_accumulator = 0.0
        self.records.clear()
        self.clear_log()

        initial = {
            0: [25, 95, 165, 235],
            1: [10, 80, 150, 220, 285],
            2: [40, 115, 190, 260],
        }
        for lane, xs in initial.items():
            for x in xs:
                self.spawn_vehicle(lane, x)
        self.log("仿真已重置。点击任意车辆即可进行人工干预。")
        self.redraw_vehicles()

    def spawn_vehicle(self, lane, x=-5.0):
        v = Vehicle(
            vid=self.next_id,
            lane=lane,
            x=x,
            speed=random.uniform(21.0, 29.0),
            desired_speed=random.uniform(25.0, 31.0),
        )
        self.next_id += 1
        cx = self.world_x(v.x)
        cy = lane_center_y(v.lane_pos)
        h = CAR_DRAW_SIZE / 2
        v.rect_id = self.canvas.create_rectangle(cx-h, cy-h, cx+h, cy+h, fill="#72b980", outline="#202020", width=2, tags=("vehicle", f"vehicle_{v.vid}"))
        v.text_id = self.canvas.create_text(cx, cy, text=str(v.vid), fill="black", font=("Arial", 8, "bold"), tags=("vehicle_text", f"vehicle_{v.vid}"))
        self.canvas.tag_bind(f"vehicle_{v.vid}", "<Button-1>", lambda _e, vid=v.vid: self.select_vehicle(vid))
        self.vehicles.append(v)

    def spawn_if_due(self):
        self.spawn_accumulator += TIME_STEP_S
        rate = max(0.05, self.inflow_var.get())
        if self.spawn_accumulator < 1.0 / rate:
            return
        self.spawn_accumulator = 0.0

        candidates = list(range(LANE_COUNT))
        random.shuffle(candidates)
        if self.last_spawn_lane in candidates:
            candidates.remove(self.last_spawn_lane)
            candidates.append(self.last_spawn_lane)
        for lane in candidates:
            near = [v for v in self.vehicles if v.effective_lane() == lane and v.x < 28.0]
            if not near:
                self.spawn_vehicle(lane, -5.0)
                self.last_spawn_lane = lane
                return

    def get_vehicle(self, vid):
        if vid is None:
            return None
        for v in self.vehicles:
            if v.vid == vid:
                return v
        return None

    def select_from_entry(self):
        try:
            vid = int(self.vehicle_id_var.get())
        except ValueError:
            messagebox.showwarning("输入错误", "请输入有效的车辆ID。")
            return
        self.select_vehicle(vid)

    def select_vehicle(self, vid):
        v = self.get_vehicle(vid)
        if v is None:
            messagebox.showinfo("车辆不存在", f"车辆 {vid} 当前不在视野内。")
            return
        self.selected_id = vid
        self.vehicle_id_var.set(str(vid))
        self.log(f"选择车辆 {vid}：车道{v.lane+1}，速度 {v.speed:.1f} m/s。")
        self.redraw_vehicles()


    def manual_brake(self):
        v = self.get_vehicle(self.selected_id)
        if v is None:
            messagebox.showwarning("未选择车辆", "请先点击车辆，或输入车辆ID。")
            return
        decel = self.brake_var.get()
        duration = self.brake_duration_var.get()
        v.hard_brake_until = self.sim_time + duration
        v.hard_brake_value = decel
        v.action_state = "人工急刹"
        self.log(f"人工干预：车辆 {v.vid} 急刹，减速度 {decel:.1f} m/s²，持续 {duration:.1f}s。")
        self.schedule_followers(v, "前车急刹")

    def manual_lane_change(self, direction):
        v = self.get_vehicle(self.selected_id)
        if v is None:
            messagebox.showwarning("未选择车辆", "请先点击车辆，或输入车辆ID。")
            return
        if v.is_changing:
            self.log(f"车辆 {v.vid} 正在变道，忽略新的变道命令。")
            return
        target = v.lane + direction
        if not 0 <= target < LANE_COUNT:
            self.log(f"车辆 {v.vid} 已位于道路边缘，无法继续向该方向变道。")
            return
        self.start_lane_change(v, target, "人工变道", force=True)


    def world_x(self, x):
        return ROAD_LEFT + x * PX_PER_M

    def find_front_vehicle(self, follower, lane=None):
        lane = follower.effective_lane() if lane is None else lane
        cands = [v for v in self.vehicles if v.vid != follower.vid and v.effective_lane() == lane and v.x > follower.x]
        return min(cands, key=lambda u: u.x) if cands else None

    def find_rear_vehicle(self, source, lane):
        cands = [v for v in self.vehicles if v.vid != source.vid and v.effective_lane() == lane and v.x < source.x]
        return max(cands, key=lambda u: u.x) if cands else None

    def gap(self, follower, leader):
        return leader.x - follower.x - CAR_LENGTH_M

    def safe_distance(self, v):
        tau = max(0.2, self.reaction_time_var.get())
        return MIN_GAP_M + v.speed * tau + v.speed * v.speed / (2 * MAX_BRAKE_MPS2)

    def calculate_pair_risk(self, follower, leader):
        d = self.gap(follower, leader)
        margin = d - self.safe_distance(follower)
        closing = max(0.0, follower.speed - leader.speed)
        margin -= 2.0 * closing
        z = clamp(margin / RISK_SCALE_M, -60.0, 60.0)
        return 1.0 / (1.0 + math.exp(z))

    def calculate_base_acceleration(self, v):
        front = self.find_front_vehicle(v)
        free = clamp(0.45 * (v.desired_speed - v.speed), -2.0, MAX_ACCEL_MPS2)
        if front is None:
            return free
        d = max(0.1, self.gap(v, front))
        desired_gap = MIN_GAP_M + TIME_HEADWAY_S * v.speed
        closing = v.speed - front.speed
        err = d - desired_gap
        if err >= 0:
            acc = free - 0.18 * max(0.0, closing)
        else:
            acc = 0.18 * err - 0.55 * max(0.0, closing)
        return clamp(acc, -MAX_BRAKE_MPS2, MAX_ACCEL_MPS2)

    def is_lane_change_safe(self, v, target_lane):
        if not 0 <= target_lane < LANE_COUNT:
            return False
        front_gap = float("inf")
        back_gap = float("inf")
        for u in self.vehicles:
            if u.vid == v.vid or u.effective_lane() != target_lane:
                continue
            dx = u.x - v.x
            if dx >= 0:
                front_gap = min(front_gap, dx - CAR_LENGTH_M)
            else:
                back_gap = min(back_gap, -dx - CAR_LENGTH_M)
        return front_gap > max(12.0, 0.6 * v.speed) and back_gap > max(10.0, 0.45 * v.speed)

    def choose_escape_lane(self, v):
        options = []
        for target in (v.lane - 1, v.lane + 1):
            if 0 <= target < LANE_COUNT and self.is_lane_change_safe(v, target):
                front = self.find_front_vehicle(v, target)
                score = 999.0 if front is None else front.x - v.x
                options.append((score, target))
        if not options:
            return None
        options.sort(reverse=True)
        return options[0][1]

    def start_lane_change(self, v, target, source, force=False):
        if v.is_changing or not 0 <= target < LANE_COUNT:
            return False
        if not force and not self.is_lane_change_safe(v, target):
            return False
        v.lane_from = v.lane
        v.target_lane = target
        v.lane_change_start = self.sim_time
        v.lane_change_duration = random.uniform(1.2, 1.8)
        v.action_state = source
        self.log(f"{source}：车辆 {v.vid} 变道 {v.lane+1}→{target+1}。")


        back = self.find_rear_vehicle(v, target)
        if back is not None:
            d = v.x - back.x - CAR_LENGTH_M
            if d < max(45.0, 1.8 * back.speed):
                self.schedule_reaction(back, v, "前方车辆切入")
        return True

    def update_lane_change(self, v):
        if not v.is_changing:
            v.lane_pos = float(v.lane)
            return
        p = (self.sim_time - v.lane_change_start) / max(v.lane_change_duration, 0.1)
        if p >= 1.0:
            old = v.lane
            v.lane = int(v.target_lane)
            v.lane_pos = float(v.lane)
            v.target_lane = None
            v.lane_from = None
            v.action_state = "正常"
            self.log(f"车辆 {v.vid} 完成变道 {old+1}→{v.lane+1}。")
            return
        q = 0.5 - 0.5 * math.cos(math.pi * clamp(p, 0.0, 1.0))
        v.lane_pos = v.lane_from + (v.target_lane - v.lane_from) * q


    def schedule_reaction(self, follower, source, reason):
        if self.sim_time < follower.cooldown_until or follower.reaction_due is not None or follower.is_changing:
            return
        tau = clamp(random.gauss(max(0.2, self.reaction_time_var.get()), 0.18), 0.15, 2.8)
        follower.reaction_due = self.sim_time + tau
        follower.reaction_source = source.vid
        follower.reaction_reason = reason
        follower.cooldown_until = self.sim_time + tau + 1.0
        self.log(f"车辆 {follower.vid} 感知车辆 {source.vid} 的{reason}，预计 {tau:.2f}s 后反应。")

    def schedule_followers(self, source, reason):
        lanes = {source.effective_lane()}
        if source.is_changing and source.lane_from is not None:
            lanes.add(source.lane_from)
        for lane in lanes:
            follower = self.find_rear_vehicle(source, lane)
            if follower is None:
                continue
            d = source.x - follower.x - CAR_LENGTH_M
            if d < max(60.0, 2.3 * follower.speed):
                self.schedule_reaction(follower, source, reason)

    def execute_reactions(self):
        for v in list(self.vehicles):
            if v.reaction_due is None or self.sim_time < v.reaction_due:
                continue
            reason = v.reaction_reason
            v.reaction_due = None
            v.reaction_source = None
            v.reaction_reason = ""

            brake_weight = max(0.0, self.p_brake_var.get())
            lane_change_weight = max(0.0, self.p_lane_var.get())
            no_response_weight = 0.12
            total_weight = brake_weight + lane_change_weight + no_response_weight
            brake_probability = brake_weight / total_weight
            lane_change_probability = lane_change_weight / total_weight
            random_value = random.random()

            if random_value < brake_probability:
                decel = random.uniform(3.2, min(7.8, self.brake_var.get() + 1.0))
                duration = random.uniform(0.8, 1.8)
                v.hard_brake_until = self.sim_time + duration
                v.hard_brake_value = decel
                v.action_state = "随机跟随制动"
                self.log(f"随机反应：车辆 {v.vid} 因{reason}选择制动（{decel:.1f} m/s²）。")
                self.schedule_followers(v, "前车跟随制动")
            elif random_value < brake_probability + lane_change_probability:
                target = self.choose_escape_lane(v)
                if target is not None:
                    self.start_lane_change(v, target, "随机避让", force=False)
                else:
                    decel = random.uniform(3.5, 6.5)
                    v.hard_brake_until = self.sim_time + random.uniform(0.8, 1.6)
                    v.hard_brake_value = decel
                    v.action_state = "无法变道后制动"
                    self.log(f"车辆 {v.vid} 尝试避让但无安全车道，改为制动。")
                    self.schedule_followers(v, "前车避让失败制动")
            else:
                v.action_state = "暂不主动响应"
                self.log(f"随机反应：车辆 {v.vid} 对{reason}暂不主动响应。")

    def detect_hazards(self):
        for follower in self.vehicles:
            front = self.find_front_vehicle(follower)
            if front is None:
                follower.current_risk = 0.0
                continue
            r = self.calculate_pair_risk(follower, front)
            follower.current_risk = r
            follower.max_risk = max(follower.max_risk, r)
            d = self.gap(follower, front)
            if d <= 0:
                follower.collided = True
                front.collided = True
            danger = front.accel <= BRAKE_TRIGGER_MPS2 or r >= RISK_TRIGGER_THRESHOLD
            if danger and d < max(60.0, 2.4 * follower.speed):
                reason = "前车明显制动" if front.accel <= BRAKE_TRIGGER_MPS2 else "车距风险升高"
                self.schedule_reaction(follower, front, reason)


    def step(self):
        self.sim_time += TIME_STEP_S
        self.spawn_if_due()
        self.execute_reactions()

        for v in self.vehicles:
            self.update_lane_change(v)
            if self.sim_time < v.hard_brake_until:
                v.accel = -abs(v.hard_brake_value)
            else:
                if v.action_state in ("人工急刹", "随机跟随制动", "无法变道后制动"):
                    v.action_state = "正常"
                v.accel = self.calculate_base_acceleration(v)
            previous_speed = v.speed
            v.x += previous_speed * TIME_STEP_S + 0.5 * v.accel * TIME_STEP_S * TIME_STEP_S
            v.speed = max(0.0, previous_speed + v.accel * TIME_STEP_S)

        self.detect_hazards()


        for v in list(self.vehicles):
            if v.x > WORLD_LENGTH_M + 8.0:
                if v.rect_id:
                    self.canvas.delete(v.rect_id)
                if v.text_id:
                    self.canvas.delete(v.text_id)
                self.vehicles.remove(v)
                if self.selected_id == v.vid:
                    self.selected_id = None
                    self.vehicle_id_var.set("")

        self.record_state()

    def update_loop(self):
        if self.running:
            self.step()
            self.redraw_vehicles()
            self.update_status()
        self.root.after(FRAME_INTERVAL_MS, self.update_loop)


    def vehicle_color(self, v):
        if v.collided:
            return "#1d1d1d"
        if v.vid == self.selected_id:
            return "#55b7ff"
        if self.sim_time < v.hard_brake_until:
            return "#e85d54"
        if v.is_changing:
            return "#f1a23a"
        if v.current_risk >= 0.70:
            return "#eb7168"
        if v.current_risk >= 0.45:
            return "#f0c65f"
        return "#72b980"

    def redraw_vehicles(self):
        for v in self.vehicles:
            cx = self.world_x(v.x)
            cy = lane_center_y(v.lane_pos)
            h = CAR_DRAW_SIZE / 2
            self.canvas.coords(v.rect_id, cx-h, cy-h, cx+h, cy+h)
            self.canvas.coords(v.text_id, cx, cy)
            outline = "#0b4f82" if v.vid == self.selected_id else "#202020"
            width = 4 if v.vid == self.selected_id else 2
            self.canvas.itemconfig(v.rect_id, fill=self.vehicle_color(v), outline=outline, width=width)
        self.canvas.tag_lower("road")
        self.canvas.tag_raise("vehicle")
        self.canvas.tag_raise("vehicle_text")

    def update_status(self):
        selected = self.get_vehicle(self.selected_id)
        if selected:
            st = f"ID {selected.vid} | 车道{selected.lane+1} | v={selected.speed:.1f}m/s | a={selected.accel:.1f}m/s² | 风险={selected.current_risk:.2f}"
        else:
            st = "无"

        max_risk = 0.0
        max_pair = None
        for follower in self.vehicles:
            front = self.find_front_vehicle(follower)
            if front is None:
                continue
            r = self.calculate_pair_risk(follower, front)
            if r > max_risk:
                max_risk = r
                max_pair = (follower.vid, front.vid)

        pair_text = "无" if max_pair is None else f"{max_pair[0]}→{max_pair[1]}"
        self.status_var.set(f"时间：{self.sim_time:6.1f}s    视野内车辆：{len(self.vehicles):2d}    选中车辆：{st}")
        self.risk_var.set(f"最大风险：{max_risk:.3f}    最高风险跟驰对（后车→前车）：{pair_text}    绿色正常 / 黄色红色高风险 / 橙色变道 / 蓝色选中")


    def log(self, text):
        line = f"[{self.sim_time:6.2f}s] {text}"
        self.log_text.config(state="normal")
        self.log_text.insert("end", line + "\n")
        self.log_text.see("end")
        if int(self.log_text.index("end-1c").split(".")[0]) > 220:
            self.log_text.delete("1.0", "40.0")
        self.log_text.config(state="disabled")

    def clear_log(self):
        self.log_text.config(state="normal")
        self.log_text.delete("1.0", "end")
        self.log_text.config(state="disabled")

    def record_state(self):

        if int(round(self.sim_time / TIME_STEP_S)) % 2:
            return
        for v in self.vehicles:
            self.records.append({
                "time_s": round(self.sim_time, 3),
                "vehicle_id": v.vid,
                "lane": v.lane + 1,
                "lane_position": round(v.lane_pos + 1, 3),
                "x_m": round(v.x, 3),
                "speed_mps": round(v.speed, 3),
                "accel_mps2": round(v.accel, 3),
                "risk": round(v.current_risk, 4),
                "action": v.action_state,
                "selected": int(v.vid == self.selected_id),
            })

    def export_csv(self):
        if not self.records:
            messagebox.showinfo("无数据", "当前还没有可导出的仿真记录。")
            return
        default_name = "traffic_sim_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv"
        path = filedialog.asksaveasfilename(
            title="导出仿真数据",
            initialfile=default_name,
            defaultextension=".csv",
            filetypes=[("CSV文件", "*.csv")],
        )
        if not path:
            return
        fields = list(self.records[0].keys())
        with open(path, "w", newline="", encoding="utf-8-sig") as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            writer.writerows(self.records)
        self.log(f"已导出CSV：{path}")
        messagebox.showinfo("导出完成", f"已保存：\n{path}")


    def generate_result_figures(self):


        if not self.records:
            messagebox.showinfo("无数据", "当前还没有可用于绘图的仿真记录。")
            return

        if self.sim_time < 1.0:
            messagebox.showinfo("数据不足", "建议至少运行1秒以上再生成结果图。")
            return

        save_dir = filedialog.askdirectory(title="选择结果图保存文件夹")
        if not save_dir:
            return

        try:
            import matplotlib.pyplot as plt
            from matplotlib import rcParams
        except ImportError:
            messagebox.showerror(
                "缺少matplotlib",
                "结果绘图功能需要matplotlib。请先执行：\n\n"
                "pip install matplotlib"
            )
            return


        rcParams["font.sans-serif"] = [
            "Microsoft YaHei", "SimHei", "Noto Sans CJK SC",
            "PingFang SC", "Arial Unicode MS", "DejaVu Sans"
        ]
        rcParams["axes.unicode_minus"] = False
        rcParams["figure.dpi"] = 120
        rcParams["savefig.dpi"] = 600


        records = [r for r in self.records if r["time_s"] <= self.sim_time + 1e-9]
        if not records:
            messagebox.showinfo("无数据", "没有找到当前时刻之前的记录。")
            return

        by_time = {}
        by_vehicle = {}
        for r in records:
            by_time.setdefault(r["time_s"], []).append(r)
            by_vehicle.setdefault(r["vehicle_id"], []).append(r)

        times = sorted(by_time)
        scene_max_risk = []
        scene_mean_risk = []
        high_risk_count = []
        for t in times:
            rs = [float(x["risk"]) for x in by_time[t]]
            scene_max_risk.append(max(rs) if rs else 0.0)
            scene_mean_risk.append(sum(rs) / len(rs) if rs else 0.0)
            high_risk_count.append(sum(1 for x in rs if x >= RISK_TRIGGER_THRESHOLD))


        max_risk_by_vehicle = {
            vid: max(float(r["risk"]) for r in rows)
            for vid, rows in by_vehicle.items()
        }
        top_ids = [
            vid for vid, _ in sorted(
                max_risk_by_vehicle.items(),
                key=lambda kv: kv[1],
                reverse=True
            )[:6]
        ]


        intervention_ids = []
        for r in records:
            if str(r["action"]).startswith("人工") and r["vehicle_id"] not in intervention_ids:
                intervention_ids.append(r["vehicle_id"])
        response_ids = []
        for vid in intervention_ids + top_ids:
            if vid not in response_ids:
                response_ids.append(vid)
            if len(response_ids) >= 5:
                break


        intervention_times = []
        last_action_by_vehicle = {}
        for r in sorted(records, key=lambda x: (float(x["time_s"]), int(x["vehicle_id"]))):
            vid = r["vehicle_id"]
            action = str(r["action"])
            prev = last_action_by_vehicle.get(vid, "正常")


            if action.startswith("人工") and action != prev:
                intervention_times.append((float(r["time_s"]), vid, action))
            last_action_by_vehicle[vid] = action


        import os
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        prefix = f"仿真过程_0-{self.sim_time:.1f}s_{stamp}"
        generated = []

        def finish_and_save(fig, stem):
            fig.tight_layout()
            png = os.path.join(save_dir, f"{prefix}_{stem}.png")
            pdf = os.path.join(save_dir, f"{prefix}_{stem}.pdf")
            fig.savefig(png, bbox_inches="tight", facecolor="white")
            fig.savefig(pdf, bbox_inches="tight", facecolor="white")
            plt.close(fig)
            generated.extend([png, pdf])


        fig, ax = plt.subplots(figsize=(8.2, 4.8))
        ax.plot(times, scene_max_risk, linewidth=2.0, label="场景最大风险")
        ax.plot(times, scene_mean_risk, linewidth=1.5, linestyle="--", label="车辆平均风险")
        ax.axhline(RISK_TRIGGER_THRESHOLD, linewidth=1.2, linestyle=":", label=f"风险阈值 {RISK_TRIGGER_THRESHOLD:.2f}")

        for idx, (t0, vid, action) in enumerate(intervention_times[:8]):
            ax.axvline(t0, linewidth=1.0, linestyle="--", alpha=0.65)
            ax.text(
                t0, 0.98 - 0.07 * (idx % 4), f"{vid}:{action}",
                rotation=90, va="top", ha="right", fontsize=8,
                transform=ax.get_xaxis_transform()
            )

        ax.set_xlabel("仿真时间 / s")
        ax.set_ylabel("风险值")
        ax.set_ylim(-0.02, 1.02)
        ax.set_xlim(min(times), max(times))
        ax.grid(True, linestyle=":", alpha=0.35)
        ax.legend(frameon=False, ncol=2)
        ax.set_title("多车道交通流场景风险演化")
        finish_and_save(fig, "图1_场景风险演化")


        fig, ax = plt.subplots(figsize=(8.2, 4.8))
        for vid in top_ids:
            rows = sorted(by_vehicle[vid], key=lambda x: x["time_s"])
            tx = [float(r["time_s"]) for r in rows]
            ry = [float(r["risk"]) for r in rows]
            ax.plot(tx, ry, linewidth=1.6, label=f"车辆 {vid}")

        ax.axhline(RISK_TRIGGER_THRESHOLD, linewidth=1.1, linestyle=":", label="风险阈值")
        ax.set_xlabel("仿真时间 / s")
        ax.set_ylabel("车辆风险")
        ax.set_ylim(-0.02, 1.02)
        ax.grid(True, linestyle=":", alpha=0.35)
        ax.legend(frameon=False, ncol=3)
        ax.set_title("高风险车辆风险传播过程")
        finish_and_save(fig, "图2_车辆风险传播")


        fig, ax = plt.subplots(figsize=(8.2, 5.0))
        for vid, rows in sorted(by_vehicle.items()):
            rows = sorted(rows, key=lambda x: x["time_s"])
            tx = [float(r["time_s"]) for r in rows]
            xx = [float(r["x_m"]) for r in rows]
            lw = 1.7 if vid in top_ids else 0.75
            alpha = 0.95 if vid in top_ids else 0.32
            ax.plot(tx, xx, linewidth=lw, alpha=alpha)
            if vid in top_ids and tx:
                ax.text(tx[-1], xx[-1], f" {vid}", fontsize=8, va="center")

        for t0, _vid, _action in intervention_times[:8]:
            ax.axvline(t0, linewidth=0.9, linestyle="--", alpha=0.4)

        ax.set_xlabel("仿真时间 / s")
        ax.set_ylabel("纵向位置 / m")
        ax.set_ylim(-8, WORLD_LENGTH_M + 8)
        ax.grid(True, linestyle=":", alpha=0.3)
        ax.set_title("车辆时间—空间运行轨迹")
        finish_and_save(fig, "图3_时间空间轨迹")


        fig, ax = plt.subplots(figsize=(8.2, 4.8))
        for vid, rows in sorted(by_vehicle.items()):
            rows = sorted(rows, key=lambda x: x["time_s"])
            tx = [float(r["time_s"]) for r in rows]
            lane_y = [float(r["lane_position"]) for r in rows]
            lw = 1.7 if vid in top_ids else 0.75
            alpha = 0.95 if vid in top_ids else 0.35
            ax.plot(tx, lane_y, linewidth=lw, alpha=alpha)


            if vid in top_ids and tx:
                ax.text(tx[-1], lane_y[-1] + 0.035, str(vid), fontsize=8, ha="right")

        ax.set_xlabel("仿真时间 / s")
        ax.set_ylabel("车道")
        ax.set_yticks([1, 2, 3])
        ax.set_yticklabels(["车道1", "车道2", "车道3"])
        ax.set_ylim(0.65, LANE_COUNT + 0.35)
        ax.grid(True, axis="x", linestyle=":", alpha=0.3)
        ax.set_title("车辆车道占用与变道演化")
        finish_and_save(fig, "图4_车道时间轨迹")


        fig, ax = plt.subplots(figsize=(8.2, 4.8))
        for vid in response_ids:
            rows = sorted(by_vehicle[vid], key=lambda x: x["time_s"])
            tx = [float(r["time_s"]) for r in rows]
            vy = [float(r["speed_mps"]) * 3.6 for r in rows]
            ax.plot(tx, vy, linewidth=1.7, label=f"车辆 {vid}")

        for t0, _vid, _action in intervention_times[:8]:
            ax.axvline(t0, linewidth=0.9, linestyle="--", alpha=0.45)

        ax.set_xlabel("仿真时间 / s")
        ax.set_ylabel("速度 / (km·h$^{-1}$)")
        ax.grid(True, linestyle=":", alpha=0.35)
        ax.legend(frameon=False, ncol=3)
        ax.set_title("关键车辆速度响应过程")
        finish_and_save(fig, "图5_关键车辆速度响应")


        summary_path = os.path.join(save_dir, f"{prefix}_统计摘要.csv")
        with open(summary_path, "w", newline="", encoding="utf-8-sig") as f:
            writer = csv.writer(f)
            writer.writerow(["指标", "数值"])
            writer.writerow(["绘图时刻_s", f"{self.sim_time:.3f}"])
            writer.writerow(["记录车辆总数", len(by_vehicle)])
            writer.writerow(["场景峰值风险", f"{max(scene_max_risk):.4f}"])
            writer.writerow(["场景平均风险峰值", f"{max(scene_mean_risk):.4f}"])
            writer.writerow(["最大高风险车辆数", max(high_risk_count) if high_risk_count else 0])
            writer.writerow(["高风险车辆ID", ",".join(map(str, top_ids))])
            writer.writerow(["人工干预次数", len(intervention_times)])
        generated.append(summary_path)

        self.log(
            f"已生成结果图：0～{self.sim_time:.1f}s，共5组PNG/PDF，保存至 {save_dir}。"
        )
        messagebox.showinfo(
            "结果图已生成",
            "已输出5组结果图（PNG 600 dpi + PDF）以及1个统计摘要CSV。\n\n"
            f"仿真时间范围：0～{self.sim_time:.1f} s\n"
            f"保存位置：{save_dir}\n\n"
            "生成内容：\n"
            "图1 场景风险演化\n"
            "图2 车辆风险传播\n"
            "图3 时间-空间轨迹\n"
            "图4 车道-时间轨迹\n"
            "图5 关键车辆速度响应"
        )

    def toggle_pause(self):
        self.running = not self.running
        self.log("继续仿真。" if self.running else "仿真已暂停。")


def main():
    root = tk.Tk()
    TrafficSimulationApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
