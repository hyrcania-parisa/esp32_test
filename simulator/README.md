# Kinetic Wall desktop tools

## Live view

```powershell
python -m pip install -r simulator/requirements.txt
python simulator/live_wall.py --port COM5
```

The window starts the physical controller using mode B and the smooth profile. The green marker is the filtered radar position. Gray dots are raw detections transformed into table coordinates. The drawing follows the commanded servo angles. Use **Stop** or close the window to turn PWM off.

## Offline simulator

```powershell
python simulator/simulate.py
python simulator/simulate.py --test
```

The simulator uses Python's Tkinter and MinGW g++. It builds a local DLL under `.pio/wall_sim` from the shared C++ headers. Drag the person on the plan or select an example trajectory.

## Optional capture

```powershell
python simulator/capture_walk.py --port COM5 --source B
```

The capture takes five seconds of preparation and a 60-second walk. It stores CSV, serial output, and plots in `.pio/walk_tests`. The live view does not write capture files.

## Serial commands

| Key | Action |
| --- | --- |
| `A` | Select the virtual input. Adjust speed with `+` or `-` and start the pass with `w`. |
| `B` | Select real radar. X controls the opening and Y gates the ROI. |
| `C` | Select real radar and the XY influence field. |
| `v` | Select the smooth bounded live profile. |
| `p` / `x` | Enable spatial control / turn PWM off. |
| `j` / `k` | Select the left / right servo for manual jog. Use `[` or `]` within the test range. |
| `1`, `2`, `3` | Select the standard fast, medium, or soft profile. |
| `4`, `5`, `6` | Select a bounded speed trial at 180, 240, or 360 degrees per second. |
| `l` / `d` | Toggle latency / detailed telemetry. |

Firmware boots with the outputs off. COM5 can be opened by one program at a time.
