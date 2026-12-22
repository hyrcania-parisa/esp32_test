"""Record one 60-second walk on COM5 and render the result locally."""
import argparse
import csv
from datetime import datetime
from html import escape
import json
import math
import os
from pathlib import Path
import re
import threading
import time
from tempfile import TemporaryDirectory


ROOT = Path(__file__).resolve().parents[1]
DURATION = 60
PREP = 5
FIELDS = [
    "time_s", "phase", "frame", "board_ms", "mode", "target_count",
    "raw_xy_mm", "filtered_x_mm", "filtered_y_mm", "tracking",
] + [
    f"{side}_{name}"
    for side in ("left", "right")
    for name in ("opening_pct", "target_deg", "command_deg", "gap_deg", "pwm")
]
FRAME = re.compile(r"^FRAME (\d+) ms=(\d+) mode=(\S) raw=(\S+) filtered=(\S+) (\w+)")
XY = re.compile(r"\(([-.\d]+),([-.\d]+)\)")
SERVO = re.compile(
    r"([LR]) target=([-.\d]+) cmd=([-.\d]+) gap=([+-.\d]+) open=([.\d]+)% pwm=(on|off)"
)


def read_frame(line, elapsed):
    header = FRAME.match(line)
    motors = SERVO.findall(line)
    if not header or {motor[0] for motor in motors} != {"L", "R"}:
        return None
    frame, board_ms, mode, raw, filtered, tracking = header.groups()
    raw_points = [(int(x), int(y)) for x, y in XY.findall(raw)]
    estimate = XY.fullmatch(filtered)
    row = dict(time_s=round(elapsed, 4), phase="prep" if elapsed < 0 else "walk",
               frame=int(frame), board_ms=int(board_ms), mode=mode, target_count=len(raw_points),
               raw_xy_mm=json.dumps(raw_points, separators=(",", ":")),
               filtered_x_mm=float(estimate[1]) if estimate else "",
               filtered_y_mm=float(estimate[2]) if estimate else "", tracking=tracking)
    for side, target, cmd, gap, opening, pwm in motors:
        name = "left" if side == "L" else "right"
        row.update({f"{name}_opening_pct": float(opening), f"{name}_target_deg": float(target),
                    f"{name}_command_deg": float(cmd), f"{name}_gap_deg": float(gap),
                    f"{name}_pwm": pwm})
    return row


def segments(rows, point):
    """Break a drawn line at missing observations or gaps in serial input."""
    current = []
    previous = None
    for row in rows:
        sample = point(row)
        now = row["time_s"]
        if sample is None or (previous is not None and now - previous > .32):
            if current:
                yield current
            current = []
        if sample is not None:
            current.append(sample)
        previous = now
    if current:
        yield current


def path_line(points, css):
    if len(points) == 1:
        x, y = points[0]
        return f'<circle class="{css}" cx="{x:.1f}" cy="{y:.1f}" r="2"/>'
    coords = " ".join(f"{x:.1f},{y:.1f}" for x, y in points)
    return f'<polyline class="{css}" points="{coords}"/>'


def table_roi():
    config = (ROOT / "include" / "wall_config.h").read_text(encoding="utf8")
    match = re.search(r"Region roi\{([^}]+)\}", config)
    return tuple(float(value) for value in match[1].split(",")[:4])


def table_layout():
    config = (ROOT / "include" / "wall_config.h").read_text(encoding="utf8")
    pose = re.search(r"radarPose\{([^}]+)\}", config)
    x, y, yaw, direction = (float(part) for part in pose[1].split(","))
    mounts = [(float(px), float(py), label)
              for label, px, py in re.findall(
                  r'\{"([LR])",\s*\d+,\s*\{([-\d.]+),\s*([-\d.]+)\}', config)]
    return (x, y, yaw, direction), mounts


def radar_to_table(point, pose):
    x, y = point
    px, py, yaw, direction = pose
    angle = math.radians(yaw)
    x *= direction
    return (px + x*math.cos(angle) - y*math.sin(angle),
            py + x*math.sin(angle) + y*math.cos(angle))


def plot_xy(rows):
    pose, mounts = table_layout()
    left, right, front, back = table_roi()
    # The fixed view shows the boundary and the immediate approach and exit around it.
    xmin, xmax, ymin, ymax = left-220, right+220, -225, 1325
    scale = min(456/(xmax-xmin), 434/(ymax-ymin))

    def xy(x, y):
        return 48 + (x - xmin) * scale, 39 + (y - ymin) * scale

    def inside(x, y):
        return xmin <= x <= xmax and ymin <= y <= ymax

    def dot(x, y, radius, css):
        px, py = xy(x, y)
        return f'<circle class="{css}" cx="{px:.1f}" cy="{py:.1f}" r="{radius}"/>'

    x, y = xy(left, front)
    rw, rh = (right-left)*scale, (back-front)*scale
    out = ['<svg viewBox="0 0 552 502" aria-label="Radar XY path">',
           f'<rect class="roi" x="{x}" y="{y}" width="{rw}" height="{rh}"/>']
    for x in (left, left/2, 0, right/2, right):
        px, py = xy(x, 0)
        out.append(f'<line class="grid" x1="{px}" y1="{py}" x2="{px}" y2="{py+rh}"/>')
        out.append(f'<text x="{px}" y="{py+rh+19}" text-anchor="middle">{x:.0f}</text>')
    for y in (0, 250, 500, 750, 1000):
        px, py = xy(left, y)
        out.append(f'<line class="grid" x1="{px}" y1="{py}" x2="{px+rw}" y2="{py}"/>')
        out.append(f'<text x="{px-10}" y="{py+4}" text-anchor="end">{y}</text>')
    first, edge = xy(left-130, 0)
    last, _ = xy(right+130, 0)
    out.append(f'<line class="edge" x1="{first}" y1="{edge}" x2="{last}" y2="{edge}"/>')
    for x, y, label in (*mounts, (pose[0], pose[1], "Radar")):
        out.append(dot(x, y, 4, "machine"))
        px, py = xy(x, y)
        out.append(f'<text x="{px+7}" y="{py-5}">{label}</text>')
    for row in rows:
        for raw in json.loads(row["raw_xy_mm"]):
            x, y = radar_to_table(raw, pose)
            if inside(x, y):
                out.append(dot(x, y, 1.5, "raw"))

    def estimate(row):
        if row["tracking"] != "TRACKED":
            return None
        x, y = row["filtered_x_mm"], row["filtered_y_mm"]
        if isinstance(x, float) and isinstance(y, float) and inside(x, y):
            return xy(x, y)
        return None

    for run in segments(rows, estimate):
        out.append(path_line(run, "path"))
    for second in range(0, 60, 5):
        row = next((r for r in rows if second <= r["time_s"] < second + 1 and estimate(r)), None)
        if row:
            px, py = estimate(row)
            out.append(f'<circle class="machine" cx="{px}" cy="{py}" r="3"/>')
            out.append(f'<text x="{px+6}" y="{py-4}">{second}s</text>')
    out.append('<text x="275" y="469" text-anchor="middle">X · mm</text>')
    out.append('<text x="16" y="275" transform="rotate(-90 16 275)">Y · mm from table edge</text></svg>')
    return "".join(out)


def plot_angles(rows, side):
    left, top, width, height = 45, 12, 572, 150
    out = [f'<svg viewBox="0 0 630 204" aria-label="{side} servo angles">']
    for angle in (0, 45, 90, 135, 180):
        y = top + height * (1 - angle / 180)
        out.append(f'<line class="grid" x1="{left}" x2="{left+width}" y1="{y}" y2="{y}"/>')
        out.append(f'<text x="{left-7}" y="{y+4}" text-anchor="end">{angle}°</text>')
    for second in range(0, 61, 10):
        x = left + width * second / 60
        out.append(f'<line class="grid" x1="{x}" x2="{x}" y1="{top}" y2="{top+height}"/>')
        out.append(f'<text x="{x}" y="{top+height+19}" text-anchor="middle">{second}s</text>')
    for series in ("target", "command"):
        def position(row):
            angle = row[f"{side}_{series}_deg"]
            return (left + width * row["time_s"] / 60, top + height * (1 - angle / 180))
        for run in segments(rows, position):
            out.append(path_line(run, series))
    out.append("</svg>")
    return "".join(out)


def report(path, rows, status, source="C"):
    walk = [r for r in rows if 0 <= r["time_s"] <= DURATION]
    gap_count = sum(max(0, b["frame"] - a["frame"] - 1) for a, b in zip(walk, walk[1:]))
    left, right, front, back = table_roi()
    dimensions = f"{(right-left)/1000:g} × {(back-front)/1000:g} m"
    html = f"""<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Kinetic Wall · 60-second walk</title>
<style>
:root {{background:#eef3ef;color:#21372f;font:16px system-ui,sans-serif}}
body {{max-width:1280px;margin:28px auto;padding:0 20px}}
header p {{color:#4c6057}}
main {{display:grid;grid-template-columns:minmax(320px,1fr) minmax(370px,1.08fr);gap:18px}}
section {{background:#fff;border:1px solid #cedbd3;border-radius:12px;padding:16px}}
h1,h2,h3 {{margin:0 0 8px}} svg {{width:100%;height:auto}}
svg text {{fill:#41544d;font:11px system-ui,sans-serif}}
.roi {{fill:#e6f2e9;stroke:#637f70}} .grid {{stroke:#cbd8d2;stroke-width:1}}
.edge {{stroke:#455b50;stroke-width:1.8}} .machine {{fill:#28443a}}
.raw {{fill:#ac7952;opacity:.33}}
polyline {{fill:none;stroke-width:2;stroke-linejoin:round;stroke-linecap:round}}
.path,.command {{stroke:#147861}} .target {{stroke:#ba5a29;stroke-dasharray:5 4}}
circle.path,circle.command {{fill:#147861}} circle.target {{fill:#ba5a29}}
a {{color:#0a6955}} @media(max-width:850px) {{main {{grid-template-columns:1fr}}}}
</style>
<header><h1>Kinetic Wall · 60-second walk</h1>
<p>Mode {escape(source)} · 240°/s trial · ROI {dimensions} · {escape(status)} · {len(walk)} logged frames · {gap_count} sequence gaps within the walk</p>
<p><a href="frames.csv">Frame data</a> · <a href="serial.log">Full serial log</a></p></header>
<main><section><h2>XY path</h2><p>Green line shows the filtered track. Orange dots show raw detections transformed into table coordinates. The rectangle marks the ROI.</p>
{plot_xy(walk)}<p>Raw points outside this view and the 5-second preparation interval are in the CSV.</p></section>
<section><h2>Servo angles</h2><p>Dashed orange is target. Solid green is commanded angle. CSV records whether PWM is on.</p>
<h3>Left</h3>{plot_angles(walk, "left")}
<h3>Right</h3>{plot_angles(walk, "right")}</section></main></html>"""
    path.write_text(html, encoding="utf8")


def beep(frequency, duration):
    import winsound
    threading.Thread(target=winsound.Beep, args=(frequency, duration), daemon=True).start()


def capture(port_name, source):
    import msvcrt
    import serial

    print("Path: BEFORE LEFT > LEFT > MIDDLE > RIGHT > AFTER RIGHT > back to LEFT > RIGHT > EXIT")
    print("Space starts logging. Five seconds later: start beep. After 60 seconds: end beep.")
    print("Q or X cancels. Keep the console focused until Space is pressed.", flush=True)
    port = serial.Serial(port_name, 115200, timeout=0, write_timeout=.25)
    started = None
    last_frame = None
    confirmed = False
    sounded = False
    pending = bytearray()
    output = None
    log = None
    csv_file = None
    rows = []
    status = "Cancelled"
    try:
        while True:
            now = time.monotonic()
            if msvcrt.kbhit():
                key = msvcrt.getwch().lower()
                if key in ("x", "q", chr(3)):
                    break
                if key == " " and started is None:
                    output = ROOT / ".pio" / "walk_tests" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                    output.mkdir(parents=True)
                    log = (output / "serial.log").open("w", encoding="utf8", buffering=1)
                    csv_file = (output / "frames.csv").open("w", encoding="utf8", newline="", buffering=1)
                    writer = csv.DictWriter(csv_file, fieldnames=FIELDS)
                    writer.writeheader()
                    started = now
                    go = started + PREP
                    print("Recording preparation. Begin walking at the high beep.", flush=True)
                    log.write("MARK PREP 5 s\n")
                    # Select 240 before enabling outputs.
                    port.write((source + "5p").encode("ascii"))
            if started is not None:
                elapsed = now - go
                if elapsed >= 0 and not sounded:
                    if not confirmed or last_frame is None or now - last_frame > 2:
                        status = "Aborted before start: radar stream or 240°/s mode unconfirmed"
                        beep(390, 700)
                        break
                    sounded = True
                    beep(1000, 350)
                    log.write("MARK GO t=0 s\n")
                if elapsed >= DURATION:
                    beep(450, 800)
                    log.write("MARK END t=60 s\n")
                    status = "Complete"
                    break
            pending.extend(port.read(min(port.in_waiting or 1, 8192)))
            while b"\n" in pending:
                line, _, remainder = pending.partition(b"\n")
                pending = bytearray(remainder)
                line = line.decode("utf8", errors="replace").strip()
                if not line:
                    continue
                arrived = time.monotonic()
                row = read_frame(line, arrived - go if started is not None else 0)
                if row:
                    last_frame = arrived
                if started is not None:
                    if " | p " in line and f"source={source}" in line and "limit=240deg/s" in line:
                        confirmed = True
                    log.write(line + "\n")
                    if row and row["time_s"] <= DURATION:
                        rows.append(row)
                        writer.writerow(row)
            if len(pending) > 65536:
                pending.clear()
            time.sleep(.006)
    except (KeyboardInterrupt, serial.SerialException, OSError) as exc:
        status = f"Stopped: {exc or 'operator'}"
    finally:
        if started is not None:
            try:
                port.write(b"x")
                log.write("MARK PWM_OFF sent\n")
            except (serial.SerialException, OSError):
                log.write("MARK PWM_OFF send failed\n")
            log.write(f"MARK RESULT {status}\n")
            log.close()
            csv_file.close()
        port.close()
    if output:
        report(output / "plots.html", rows, status, source)
        print(f"{status}\n{output}", flush=True)
        os.startfile(output / "plots.html")
    return status == "Complete"


def self_test():
    assert radar_to_table((270, 490), (0, -190, 0, 1)) == (270, 300)
    line = ("FRAME 10 ms=1200 mode=p raw=(-270,375)(1300,800) filtered=(-268.4,380.0) TRACKED "
            "| R target=45.0 cmd=45.0 gap=+0.0 open=0.0% pwm=off "
            "| L target=133.1 cmd=90.0 gap=+43.1 open=50.0% pwm=on")
    row = read_frame(line, -1)
    assert row["target_count"] == 2 and row["phase"] == "prep"
    assert row["left_gap_deg"] == 43.1 and row["right_pwm"] == "off"
    absent = line.replace("raw=(-270,375)(1300,800) filtered=(-268.4,380.0) TRACKED",
                          "raw=none filtered=none EMPTY")
    assert read_frame(absent, 2)["target_count"] == 0
    assert read_frame(line.replace("| L", "| ?"), 3) is None
    with TemporaryDirectory() as directory:
        target = Path(directory) / "plots.html"
        report(target, [row, read_frame(line, 10), read_frame(absent, 12),
                        read_frame(line.replace("FRAME 10", "FRAME 13"), 59.99)], "Complete")
        html = target.read_text(encoding="utf8")
        assert html.count("<svg ") == 3 and "2 sequence gaps" in html
        assert "ROI " in html and "raw detections" in html
    print("PASS multiple targets, offset time, missing tracks, complete XY and dual servo plots")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--source", choices=("B", "C"), default="C")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
    else:
        raise SystemExit(0 if capture(args.port, args.source) else 1)
