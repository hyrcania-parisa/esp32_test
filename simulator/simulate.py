"""Launch with python simulator/simulate.py. Use --test for repeatable scenarios."""
import argparse
import ctypes as c
import math
from collections import deque
from pathlib import Path
import subprocess
import tkinter as tk
from tkinter import ttk

ROOT = Path(__file__).resolve().parents[1]
PALETTE = ("#d07525", "#237da4", "#6866a8")
F = c.c_float
U = c.c_uint32


class Model:
    def __init__(self):
        build = ROOT / ".pio" / "wall_sim"
        build.mkdir(parents=True, exist_ok=True)
        library = build / "wall_roi.dll"
        source = ROOT / "simulator" / "bridge.cpp"
        headers = tuple((ROOT / "include").glob("wall_*.h"))
        if not library.exists() or any(p.stat().st_mtime > library.stat().st_mtime
                                       for p in (source, *headers)):
            subprocess.run(["g++", "-std=c++11", "-O2", "-shared", "-I", str(ROOT / "include"),
                            str(source), "-o", str(library)], check=True)
        self.dll = c.CDLL(str(library))
        arguments = {
            "reset": [], "default_response": [], "set_response": [c.c_uint], "default_pose": [c.POINTER(F)], "set_pose": [F, F, F, c.c_int],
            "region": [c.POINTER(F)], "observe": [c.POINTER(F), c.c_int, U], "step": [U],
            "count_modules": [], "module_id": [c.c_int], "module_info": [c.c_int, c.POINTER(F)],
            "track_state": [U, c.POINTER(F)], "motion": [c.c_int, c.POINTER(F)],
        }
        returns = {"default_response": c.c_int, "count_modules": c.c_int, "module_id": c.c_char_p, "track_state": c.c_int}
        for name, args in arguments.items():
            fn = getattr(self.dll, name)
            fn.argtypes, fn.restype = args, returns.get(name)
        self.modules = [(self.dll.module_id(i).decode(), self.read("module_info", 9, i))
                        for i in range(self.dll.count_modules())]
        self.roi = self.read("region", 4)
        self.pose = self.read("default_pose", 4)
        self.apply_pose(self.pose)

    def read(self, name, size, *args):
        out = (F * size)()
        getattr(self.dll, name)(*args, out)
        return tuple(out)

    def apply_pose(self, pose):
        self.pose = pose
        x, y, yaw, direction = pose
        self.dll.set_pose(x, y, yaw, int(direction))
        self.now = 0

    def tick(self, points):
        self.now += 20
        if self.now % 100 == 0:
            x, y, yaw, direction = self.pose
            angle = math.radians(yaw)
            cs, sn = math.cos(angle), math.sin(angle)
            raw = []
            for px, py in points:
                dx, dy = px - x, py - y
                rx, ry = direction * (cs * dx + sn * dy), cs * dy - sn * dx
                if ry > 0:
                    raw.extend((round(rx), round(ry)))
            self.dll.observe((F * len(raw))(*raw), len(raw) // 2, self.now)
        self.dll.step(self.now)
        xy = (F * 2)()
        status = self.dll.track_state(self.now, xy)
        return status, tuple(xy), [self.read("motion", 4, i) for i in range(len(self.modules))]


# Each waypoint is time in seconds and table coordinates in mm.
ROUTES = {
    "Left to right": [(0, -650, 320), (1, -490, 320), (8, 490, 320), (9, 650, 320)],
    "Right to left": [(0, 650, 320), (1, 490, 320), (8, -490, 320), (9, -650, 320)],
    "Direct approach": [(0, 300, 1150), (6, 300, 180), (13, 300, 180)],
    "Stop between servos": [(0, 0, 1100), (5, 0, 210), (13, 0, 210)],
    "Reverse direction": [(0, -760, 350), (4, -180, 350), (8, -760, 350)],
    "Exit and dropout": [(0, 300, 200), (5, 300, 200), (10, 300, 1140)],
    "Distractors": [(0, -300, 220), (5, -300, 220), (10, 280, 220)],
}


def route(name, seconds):
    points = ROUTES[name]
    for (t0, x0, y0), (t1, x1, y1) in zip(points, points[1:]):
        if seconds <= t1:
            f = (seconds - t0) / (t1 - t0)
            return x0 + f * (x1 - x0), y0 + f * (y1 - y0)
    return points[-1][1:]


def observations(name, person, seconds):
    if name == "Exit and dropout" and 3 <= seconds < 3.2:
        return []
    if name == "Distractors" and 1 < seconds < 4:
        return [(300, 180), (530, 200), person]
    return [person]


def test(model):
    model.dll.set_response(2)
    for name, points in ROUTES.items():
        model.apply_pose(model.pose)
        rows = []
        previous = None
        for i in range(int((points[-1][0] + 7) * 50)):
            t = i / 50
            status, tracked, motors = model.tick(observations(name, route(name, t), t))
            for n, (goal, angle, velocity, _) in enumerate(motors):
                lo, hi, speed, accel = model.modules[n][1][5:]
                assert lo <= angle <= hi and lo <= goal <= hi, (name, motors)
                assert abs(velocity) <= speed + .001
                if previous:
                    assert abs(velocity - previous[n][2]) <= accel * .021 + .01, (name, t)
            rows.append((status, tracked, motors))
            previous = motors
        peak = [max(range(len(rows)), key=lambda j: rows[j][2][i][0]) for i in (0, 1)]
        end = rows[-1][2]
        if name == "Left to right":
            assert peak[1] < peak[0] and min(end[0][1], end[1][1]) == 0
        if name == "Right to left":
            assert peak[0] < peak[1]
        if name == "Direct approach":
            assert end[0][1] > 179 and end[1][1] == 0
        if name == "Stop between servos":
            assert min(end[0][1], end[1][1]) > 0 and all(abs(m[2]) < 0.1 for m in end)
        if name == "Reverse direction":
            assert any(row[2][1][2] < -1 for row in rows) and end[1][1] < 0.01
        if name == "Exit and dropout":
            assert rows[159][0] != 0 and rows[159][2][0][0] > 170
            assert max(m[1] for m in end) < 0.01
        if name == "Distractors":
            assert all(row[1][0] < -250 for row in rows[60:195])
        print("PASS", name)
    model.apply_pose((30, -45, 12, -1))
    for _ in range(20):
        status, point, _ = model.tick([(-190, 390)])
    assert status == 1 and math.dist(point, (-190, 390)) < 1
    model.apply_pose((0, 0, 0, 1))
    for p in [(model.roi[0]-1, 300), (model.roi[1]+1, 400), (0, 1001), (0, -1)]:
        for _ in range(40):
            assert model.tick([p])[0] == 0
    for _ in range(50):
        model.tick([(model.roi[0]+10, 350)])
    for i in range(50):
        status, _, _ = model.tick([(model.roi[0]+(-1 if i % 2 else 1), 350)])
        assert status in (1, 2)
    print("PASS radar pose, strict ROI, boundary jitter")
    times = []
    for profile in (0, 1, 2):
        model.dll.set_response(profile)
        model.apply_pose((0, 0, 0, 1))
        for _ in range(500):
            _, _, motors = model.tick([(300, 220)])
            if motors[0][1] >= 90:
                times.append(model.now)
                break
    assert len(times) == 3 and times[0] < times[1] < times[2], times
    print(f"PASS time to 90 deg for fast, medium, soft: {times} ms")
    model.dll.set_response(model.dll.default_response())


class Simulator:
    def __init__(self, root, model):
        self.root, self.model = root, model
        self.person = (0, 1100)
        self.history = deque(maxlen=500)
        self.route_name = tk.StringVar(value="Mouse control")
        self.show_clutter, self.hide_person = tk.BooleanVar(), tk.BooleanVar()
        self.seconds = 0
        root.title("Kinetic Wall | Spatial control simulator")
        root.configure(bg="#f3f1ec")
        root.geometry("1130x825")
        header = ttk.Frame(root, padding=(15, 10))
        header.pack(fill="x")
        ttk.Label(header, text="Kinetic Wall", font=("Segoe UI", 22, "bold")).pack(side="left")
        ttk.Label(header, text="Drag the person on the plan or play a scenario.").pack(side="left", padx=18)
        row = ttk.Frame(root, padding=(15, 3))
        row.pack(fill="x")
        menu = ttk.Combobox(row, textvariable=self.route_name, state="readonly", width=22,
                            values=("Mouse control", *ROUTES))
        menu.pack(side="left")
        menu.bind("<<ComboboxSelected>>", lambda _: self.restart())
        response = ttk.Combobox(row, state="readonly", width=9, values=("Fast", "Medium", "Soft"))
        response.current(model.dll.default_response())
        response.pack(side="left", padx=5)
        response.bind("<<ComboboxSelected>>", lambda _: model.dll.set_response(response.current()))
        ttk.Button(row, text="Restart", command=self.restart).pack(side="left", padx=5)
        ttk.Checkbutton(row, text="Add distractor", variable=self.show_clutter).pack(side="left", padx=8)
        ttk.Checkbutton(row, text="Drop detection", variable=self.hide_person).pack(side="left")
        controls = ttk.Frame(root, padding=(15, 6))
        controls.pack(fill="x")
        self.pose_fields = []
        for label, value in zip(("Radar X · mm", "Radar Y · mm", "Yaw · °", "X sign"), model.pose):
            ttk.Label(controls, text=label).pack(side="left", padx=(0, 4))
            entry = ttk.Entry(controls, width=7)
            entry.insert(0, str(value))
            entry.pack(side="left", padx=(0, 12))
            self.pose_fields.append(entry)
        ttk.Button(controls, text="Apply radar pose", command=self.change_pose).pack(side="left")
        self.notice = ttk.Label(controls, text="Initial pose is provisional")
        self.notice.pack(side="left", padx=10)
        view = ttk.Frame(root, padding=12)
        view.pack(fill="both", expand=True)
        self.plan = tk.Canvas(view, width=515, bg="#fffefd", highlightthickness=0)
        self.plan.pack(side="left", fill="both", expand=True, padx=(0, 8))
        self.chart = tk.Canvas(view, width=500, bg="#fffefd", highlightthickness=0)
        self.chart.pack(side="left", fill="both", expand=True)
        self.plan.bind("<Button-1>", self.drag)
        self.plan.bind("<B1-Motion>", self.drag)
        self.origin = (0, 0, 1)
        self.tick()

    def restart(self):
        self.model.apply_pose(self.model.pose)
        self.seconds = 0
        self.history.clear()

    def change_pose(self):
        try:
            pose = tuple(float(entry.get()) for entry in self.pose_fields)
            if not all(math.isfinite(v) for v in pose) or pose[3] not in (-1, 1):
                raise ValueError
            self.model.apply_pose(pose)
            self.restart()
            self.notice.configure(text="Pose applied to simulation")
        except ValueError:
            self.notice.configure(text="Enter numbers and X sign +1 or -1")

    def drag(self, event):
        self.route_name.set("Mouse control")
        x0, y0, scale = self.origin
        self.person = ((event.x-x0)/scale, (event.y-y0)/scale)

    def tick(self):
        name = self.route_name.get()
        if name in ROUTES:
            self.person = route(name, self.seconds)
        points = observations(name, self.person, self.seconds)
        if self.show_clutter.get():
            points = [(-360, 250), *points][:3]
        if self.hide_person.get():
            points = []
        status, tracked, motors = self.model.tick(points)
        self.history.append(motors)
        self.draw_plan(points, status, tracked, motors)
        self.draw_chart(motors)
        self.seconds += .02
        self.root.after(20, self.tick)

    def draw_plan(self, points, status, tracked, motors):
        canvas = self.plan
        canvas.delete("all")
        w, h = max(canvas.winfo_width(), 360), max(canvas.winfo_height(), 500)
        scale = min((w-30)/1450, (h-44)/1550)
        x0, y0 = w/2, 32 + 280*scale
        self.origin = (x0, y0, scale)

        def xy(x, y):
            return x0+x*scale, y0+y*scale

        def dot(point, radius, color):
            x, y = xy(*point)
            canvas.create_oval(x-radius, y-radius, x+radius, y+radius,
                               fill=color, outline="white", width=2)

        xmin, xmax, ymin, ymax = self.model.roi
        canvas.create_rectangle(*xy(xmin, ymin), *xy(xmax, ymax), fill="#e9f2ee", outline="")
        for i, ((name, spec), motor) in enumerate(zip(self.model.modules, motors)):
            x, y, radius, _, depth = spec[:5]
            color = PALETTE[i % len(PALETTE)]
            canvas.create_rectangle(*xy(max(xmin, x-radius), ymin), *xy(min(xmax, x+radius), depth),
                                    outline=color, dash=(6, 4))
            dot((x, y), 8, color)
            theta = math.radians(motor[1]-spec[5])
            canvas.create_line(*xy(x, y), *xy(x+85*math.cos(theta), y+85*math.sin(theta)),
                               width=4, fill=color)
            canvas.create_text(*xy(x, y-46), text=f"Servo {name}   {motor[3]:.0f}%", fill=color,
                               font=("Segoe UI", 11, "bold"))
        canvas.create_rectangle(*xy(xmin, ymin), *xy(xmax, ymax), outline="#526e64", width=2)
        canvas.create_line(*xy(-680, 0), *xy(680, 0), fill="#202b29", width=2)
        canvas.create_text(*xy(510, -38), text="Table edge", anchor="w")
        for y in (250, 500, 750, 1000):
            canvas.create_line(*xy(xmin, y), *xy(xmax, y), fill="#abbdb4", dash=(2, 5))
            canvas.create_text(*xy(xmax+30, y), text=f"{y/10:.0f} cm", anchor="w")
        rx, ry, yaw, _ = self.model.pose
        a = math.radians(yaw)
        canvas.create_line(*xy(rx, ry), *xy(rx-100*math.sin(a), ry+100*math.cos(a)),
                           arrow="last", fill="#313e3b")
        dot((rx, ry), 6, "#313e3b")
        canvas.create_text(*xy(rx, ry-45), text="Radar")
        for point in points:
            if point != self.person:
                dot(point, 7, "#828782")
        dot(self.person, 10, "#387649")
        if status in (1, 2):
            tx, ty = xy(*tracked)
            canvas.create_oval(tx-15, ty-15, tx+15, ty+15, outline="#1b6035", width=2)
        canvas.create_text(15, h-18, anchor="w", text=f"Tracking   {('Idle', 'Locked', 'Brief hold', 'Lost', 'Exit')[status]}")

    def draw_chart(self, motors):
        chart = self.chart
        chart.delete("all")
        w, h = max(chart.winfo_width(), 370), max(chart.winfo_height(), 500)
        chart.create_text(18, 14, anchor="nw", text="Servo angle over time", font=("Segoe UI", 16, "bold"))
        chart.create_text(18, 46, anchor="nw", text="Solid  simulated angle     Dashed  target angle")
        lo = min(spec[5] for _, spec in self.model.modules)
        hi = max(spec[6] for _, spec in self.model.modules)
        top, bottom = 147, h-56
        left, right = 52, w-20
        for n in range(5):
            fraction = n/4
            y = bottom-(bottom-top)*fraction
            chart.create_line(left, y, right, y, fill="#e1e6df")
            chart.create_text(left-7, y, text=f"{lo+(hi-lo)*fraction:.0f}°", anchor="e")
        for i, ((name, _), motor) in enumerate(zip(self.model.modules, motors)):
            color = PALETTE[i % len(PALETTE)]
            chart.create_text(18, 77+24*i, anchor="nw", fill=color,
                              text=f"{name}   target {motor[0]:.1f}°     angle {motor[1]:.1f}°     open {motor[3]:.0f}%")
            for channel in (0, 1):
                coordinates = []
                for j, row in enumerate(self.history, start=500-len(self.history)):
                    x = left+(right-left)*j/499
                    y = bottom-(bottom-top)*(row[i][channel]-lo)/(hi-lo)
                    coordinates.extend((x, y))
                if len(coordinates) >= 4:
                    if channel == 0:
                        chart.create_line(*coordinates, fill=color, dash=(4, 4))
                    else:
                        chart.create_line(*coordinates, fill=color, width=2)
        chart.create_text(left, bottom+20, text="−10 s")
        chart.create_text(right, bottom+20, text="Now")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--test", action="store_true")
    args = parser.parse_args()
    model = Model()
    if args.test:
        test(model)
    else:
        root = tk.Tk()
        app = Simulator(root, model)
        root.mainloop()
