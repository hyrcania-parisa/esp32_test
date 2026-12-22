"""Show live Kinetic Wall telemetry and enable the physical spatial controller."""
import argparse
import json
import math
import time
import tkinter as tk
from tkinter import ttk

import serial

from capture_walk import radar_to_table, read_frame, table_layout, table_roi


class LiveWall:
    colors = {"left": "#237da4", "right": "#bd671f"}

    def __init__(self, root, port):
        self.root, self.port = root, port
        self.pose, self.mounts = table_layout()
        self.roi = table_roi()
        self.display_point = None
        self.display_last = time.monotonic()
        self.pending = bytearray()
        self.latest = None
        self.last_frame = 0.0
        self.closed = False
        root.title("Kinetic Wall | Live")
        root.geometry("1080x740")
        root.minsize(730, 520)
        header = ttk.Frame(root, padding=(18, 10))
        header.pack(fill="x")
        ttk.Label(header, text="Kinetic Wall", font=("Segoe UI", 22, "bold")).pack(side="left")
        self.status = ttk.Label(header, text=f"Connecting to {port.port}")
        self.status.pack(side="left", padx=20)
        ttk.Button(header, text="Stop", command=self.close).pack(side="right")
        self.canvas = tk.Canvas(root, background="#fcfdfb", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True, padx=18, pady=(0, 15))
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.bind("<Escape>", lambda event: self.close())
        self.read()

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            self.port.write(b"x")
        except (OSError, serial.SerialException):
            pass
        self.root.destroy()

    def read(self):
        if self.closed:
            return
        try:
            self.pending.extend(self.port.read(min(self.port.in_waiting or 1, 8192)))
            while b"\n" in self.pending:
                line, _, rest = self.pending.partition(b"\n")
                self.pending = bytearray(rest)
                decoded = line.decode("utf8", errors="replace").strip()
                if not decoded.startswith("FRAME ") or "source=B" not in decoded:
                    continue
                row = read_frame(decoded, 0)
                if row is not None and row["mode"] == "p":
                    self.latest = row
                    self.last_frame = time.monotonic()
            if len(self.pending) > 65536:
                self.pending.clear()
        except (OSError, serial.SerialException):
            self.status.configure(text=f"{self.port.port} disconnected")
            self.draw(None)
            return
        row = self.latest if time.monotonic() - self.last_frame < 1 else None
        label = f"{self.port.port}   ·   B   ·   48°/s"
        self.status.configure(text=f"{label}   ·   {row['tracking']}" if row else f"{label}   ·   Waiting for data")
        self.update_display_point(row)
        self.draw(row)
        self.root.after(40, self.read)

    def update_display_point(self, row):
        now = time.monotonic()
        dt = min(now - self.display_last, .12)
        self.display_last = now
        if not row or row["tracking"] not in ("TRACKED", "HOLD") or row["filtered_x_mm"] == "":
            self.display_point = None
            return
        target = (row["filtered_x_mm"], row["filtered_y_mm"])
        if self.display_point is None:
            self.display_point = target
            return
        x, y = self.display_point
        dx, dy = target[0]-x, target[1]-y
        distance = math.hypot(dx, dy)
        if distance:
            # Interpolate observations without predicting unseen motion.
            blend = min(1 - math.exp(-dt/.07), 850*dt/distance)
            self.display_point = (x + blend*dx, y + blend*dy)

    def draw(self, row):
        canvas = self.canvas
        canvas.delete("all")
        w, h = max(690, canvas.winfo_width()), max(450, canvas.winfo_height())
        plan_width = w * .64
        left, right, front, back = self.roi
        scale = min((plan_width-62)/(right-left+280), (h-55)/1430)
        x0, y0 = plan_width/2, 22+300*scale

        def xy(x, y):
            return x0+x*scale, y0+y*scale

        def dot(x, y, radius, color):
            px, py = xy(x, y)
            canvas.create_oval(px-radius, py-radius, px+radius, py+radius,
                               fill=color, outline="#fcfdfb", width=2)

        canvas.create_text(18, 15, text="Table view · millimetres", anchor="nw",
                           fill="#273e36", font=("Segoe UI", 12, "bold"))
        canvas.create_rectangle(*xy(left, front), *xy(right, back), fill="#e7f1ec", outline="#557266", width=2)
        for x in (left, left/2, 0, right/2, right):
            canvas.create_line(*xy(x, 0), *xy(x, 1000), fill="#bdd1c6")
            px, py = xy(x, 1000)
            canvas.create_text(px, py+15, text=f"{x:.0f}", fill="#435850")
        for y in (0, 250, 500, 750, 1000):
            canvas.create_line(*xy(left, y), *xy(right, y), fill="#bdd1c6")
            px, py = xy(left, y)
            canvas.create_text(px-9, py, text=str(y), anchor="e", fill="#435850")
        canvas.create_line(*xy(-650, 0), *xy(650, 0), fill="#344840", width=2)
        px, py = xy(right, 0)
        canvas.create_text(px+8, py-10, text="Table edge", anchor="w", fill="#344840")

        for x, y, label in self.mounts:
            side = "left" if label == "L" else "right"
            color = self.colors[side]
            dot(x, y, 8, color)
            px, py = xy(x, y)
            canvas.create_text(px, py-20, text=f"Servo {label}", fill=color)
            if row:
                # The drawn arm follows the command reported by the board.
                angle = math.radians(row[f"{side}_command_deg"])
                canvas.create_line(px, py, *xy(x+110*math.cos(angle), y+110*math.sin(angle)),
                                   fill=color if row[f"{side}_pwm"] == "on" else "#87958f", width=4)

        rx, ry, yaw, _ = self.pose
        dot(rx, ry, 6, "#334a41")
        a = math.radians(yaw)
        canvas.create_line(*xy(rx, ry), *xy(rx-90*math.sin(a), ry+90*math.cos(a)),
                           fill="#334a41", arrow="last")
        px, py = xy(rx, ry)
        canvas.create_text(px+10, py-15, text="LD2450", anchor="w", fill="#334a41")

        if row:
            for raw in json.loads(row["raw_xy_mm"]):
                x, y = radar_to_table(raw, self.pose)
                if left-100 <= x <= right+100 and -240 <= y <= 1080:
                    dot(x, y, 5, "#8a9892")
            if self.display_point is not None:
                dot(*self.display_point, 10, "#238152")

        right_x = plan_width + 22
        canvas.create_line(plan_width, 12, plan_width, h-22, fill="#d0dfd7")
        canvas.create_text(right_x, 23, anchor="nw", text="Live radar", font=("Segoe UI", 16, "bold"), fill="#273e36")
        if row and row["tracking"] in ("TRACKED", "HOLD") and row["filtered_x_mm"] != "":
            text = f"X  {row['filtered_x_mm']:+.0f} mm   Y  {row['filtered_y_mm']:+.0f} mm"
        else:
            text = "Waiting for a radar target" if row else "Waiting for serial data"
        canvas.create_text(right_x, 60, anchor="nw", text=text, fill="#435850", font=("Segoe UI", 11))
        if row:
            canvas.create_text(right_x, 87, anchor="nw",
                               text=f"{row['tracking']}   ·   {row['target_count']} radar targets", fill="#435850")
        for i, side in enumerate(("left", "right")):
            y = 134 + i*148
            color = self.colors[side]
            canvas.create_text(right_x, y, anchor="nw", text=side.title(), fill=color,
                               font=("Segoe UI", 15, "bold"))
            if not row:
                continue
            opened = row[f"{side}_opening_pct"]
            pwm = row[f"{side}_pwm"].upper()
            angle = row[f"{side}_command_deg"]
            target = row[f"{side}_target_deg"]
            canvas.create_text(right_x, y+30, anchor="nw",
                               text=f"Target {target:.1f}°   Command {angle:.1f}°", fill="#435850")
            bar_right = w-20
            canvas.create_rectangle(right_x, y+57, bar_right, y+67, fill="#e3ebe7", outline="")
            canvas.create_rectangle(right_x, y+57, right_x+(bar_right-right_x)*opened/100,
                                    y+67, fill=color, outline="")
            canvas.create_text(right_x, y+77, anchor="nw", text=f"{opened:.0f}% open   ·   PWM {pwm}", fill=color)
        canvas.create_text(right_x, h-74, anchor="nw", width=max(100,w-right_x-16),
                           text="Green: tracked position. Gray: raw detections. Arms show the reported commands.",
                           fill="#435850")


def run(port_name):
    with serial.Serial(port_name, 115200, timeout=0, write_timeout=.3) as port:
        root = tk.Tk()
        try:
            # Select the smooth bounded profile before enabling outputs.
            port.write(b"Bvp")
            view = LiveWall(root, port)
            root.mainloop()
        finally:
            try:
                port.write(b"x")
            except (OSError, serial.SerialException):
                pass


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM5")
    args = parser.parse_args()
    run(args.port)
