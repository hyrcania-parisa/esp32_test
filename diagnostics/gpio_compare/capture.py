from __future__ import annotations

import argparse
import msvcrt
from pathlib import Path
import time

import serial


DESCRIPTIONS = {
    "a": "GPIO18 and GPIO15 | Arduino allocation and GPIO interrupts",
    "b": "GPIO18 and GPIO15 | same allocation, interrupt-free polling",
    "c": "GPIO18 and GPIO15 | reversed LEDC channels and GPIO interrupts",
    "d": "GPIO18 and GPIO15 | separate timers, interrupt-free polling",
    "e": "GPIO18 and GPIO13 | Arduino LEDC channels and GPIO interrupts",
}


def run(port_name: str, selection: str, log_path: Path) -> None:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("w", encoding="utf8", buffering=1) as log:
        with serial.Serial(port_name, 115200, timeout=.12, write_timeout=.3) as port:
            port.write(b"?")
            deadline = time.monotonic() + 4
            while time.monotonic() < deadline:
                if b"READY a/b/c/d" in port.readline():
                    break
            else:
                raise RuntimeError("Diagnostic firmware did not reply")
            print("Press SPACE once to begin. Watch both arms at each pulse width.")
            print("Each step lasts 2.7 seconds. Press Q or X to stop.", flush=True)
            while True:
                if msvcrt.kbhit():
                    key = msvcrt.getwch().lower()
                    if key in ("x", "q", chr(3)):
                        return
                    if key == " ":
                        break
                time.sleep(.025)
            started = time.monotonic()
            try:
                port.write(selection.encode("ascii"))
                stop_at = "DONE case=d" if selection == "s" else f"DONE case={selection}"
                while time.monotonic() - started < 50:
                    if msvcrt.kbhit() and msvcrt.getwch().lower() in ("x", "q", chr(3)):
                        break
                    line = port.readline().decode(errors="replace").strip()
                    if not line:
                        continue
                    log.write(line + "\n")
                    if line.startswith("CONFIG"):
                        case = line.split()[1][-1]
                        print(DESCRIPTIONS[case], flush=True)
                    print(line, flush=True)
                    if line.startswith(stop_at) or line.startswith("ERROR"):
                        break
            finally:
                port.write(b"x")
                print("PWM off requested. Log:", log_path, flush=True)
    input("Press Enter to close.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--case", default="s", choices=("s", *DESCRIPTIONS))
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args()
    run(args.port, args.case, args.log)
