# Kinetic Wall

An ESP32-S3 and LD2450 control two physical servos from a shared tracked position. The Windows live view displays the radar detections, filtered position, and each servo's commanded angle.

## Run the live view

From the project directory in PowerShell:

```powershell
python -m pip install -r simulator/requirements.txt
python simulator/live_wall.py --port COM5
```

The board starts with PWM off. Opening the live view selects mode B and starts the smooth profile immediately. **Stop** or closing the window sends the PWM-off command. The view shows the angles reported by the firmware.

### Current layout

Coordinates in millimetres are relative to the centre of the front table edge.

| Module | Position | Connection |
| --- | --- | --- |
| Left servo | `(-270, -190)` | GPIO18 |
| LD2450 | `(0, -190)` | UART1 with RX GPIO17 and TX GPIO16, 256000 baud |
| Right servo | `(270, -190)` | GPIO15 |

The ROI is X from -700 to +700 mm and Y from 0 to 1000 mm. Radar X is mirrored in the table coordinate transform. The live profile caps commanded speed at 48 degrees per second and uses the 1000 to 2000 microsecond pulse range at 50 Hz. The configuration is in [wall_config.h](include/wall_config.h).

## Build and upload

```powershell
pio run
pio run -t upload --upload-port COM6
```

Release COM5 before opening a new monitor or live-view window. The serial monitor uses COM5 at 115200 baud.

## Project layout

| Folder | Contents |
| --- | --- |
| [src](src) | ESP32 firmware and serial control |
| [include](include) | Module configuration and shared control code |
| [simulator](simulator) | Live view, offline simulator, and capture tools |
| [diagnostics/gpio_compare](diagnostics/gpio_compare) | Standalone GPIO and PWM comparison firmware |
| `.pio` | Local build outputs, captures, and backups ignored by Git |

Use a separate branch for each experiment so `main` remains the working baseline.

```powershell
git switch -c experiment/my-mode
```

See the [simulator guide](simulator/README.md) for offline scenarios and serial commands.
