# Hardware and bring-up

```
laptop ──USB-C──> XIAO ESP32-C3 (UART passthrough) ──UART 1 Mbps──> Seeed Bus Servo Driver Board ──hub──> 8 × SCS0009
laptop ──USB────> Arduino Nano ──> 4 × FSR 400 (fingertips)
```

The hand is the [AmazingHand](https://github.com/pollen-robotics/AmazingHand) by Pollen Robotics (right hand). Each finger is driven by two servos: turning them in opposite directions bends the finger, turning them the same way moves it sideways.

## Servo bring-up (`bringup/`)

Bring-up steps, in order:

| Step | File | What it does |
|---|---|---|
| 0 | `xiao_passthrough/xiao_passthrough.ino` | Flash the XIAO as a USB-to-UART passthrough (board XIAO_ESP32C3, USB CDC On Boot enabled) |
| 1 | `servo_bus.py` | Shared settings: port (`REMI_PORT` environment variable), finger-to-servo IDs, zero offsets |
| 2 | `scan_servos.py` | List the servos that answer, with their voltage (start with one servo) |
| 3 | `set_id.py old new` | Give a servo its ID, one servo plugged in at a time |
| 4 | `center_servos.py 1 2` | Hold the servos at neutral while the horns are mounted |
| 5 | `wiggle_test.py Index [deg]` | Gently bend one finger (default ±25°) |
| 6 | `fine_tune.py Index` | Interactive zero-offset tuning for one finger |

Other tools:

| File | What it does |
|---|---|
| `pose.py Index 30` | Hold one finger at a bend angle |
| `grasp.py 70 5` | Close all four fingers, hold, open |
| `identify.py ID` | Wiggle one servo by ±10° to find where it is |
| `xiao_standalone_id/` | Fallback: scan, set IDs and center from the XIAO alone (serial monitor) |

Power: the servos are rated 4.0 to 7.4 V (5 V 3 A adapter, measured 4.9 V). Unplug the adapter before plugging or unplugging servos, and never power the servos from USB.

## What went wrong on the way

- **Reversed IDs, then a missing washer.** After the first ID assignment every finger's two servos were registered the opposite way round from the assembly manual, so I swapped them in software. The next day we found a washer left out of the final finger assembly. The fingers were reassembled, the IDs reassigned in the manual's order and the zero offsets tuned again from scratch.
- **Horn screws.** One thumb servo horn kept coming off. The cause was mechanical: the center screw had never been fitted on any of the eight horns. After replacing two horns and screwing all eight down, the thumb was re-zeroed and stayed calibrated, and the software workarounds I had started on were dropped.
- **A sagging thumb that the data did not show.** During a recording session the thumb slowly drooped while the servo readings stayed normal; only the video showed it. A ball-joint nut on a thumb linkage had worked loose. Re-centered with `center_servos.py`, refitted, checked with `wiggle_test.py`.
- **Broken joints.** The joint at the base of the thumb broke, then the 3D-printed gimbal of the index finger on the same axis, and late in the experiments a middle finger axis. The likely cause: an object resting on the thumb base blocks the finger while the retargeting keeps commanding it to bend, so the same load repeats. The parts were reprinted and replaced, and the finger guard in `src/finger_guard.py` was added: when a servo stalls, it caps the command a few degrees past the finger's measured position, so a blocked finger is not driven further.

## Force sensors (`fsr/`)

Four FSR 400 sensors, one per fingertip, each wired as a voltage divider (sensor to 5 V, 10 kΩ to GND) into A0 to A3 of an Arduino Nano. `fsr_read.ino` prints `Index:..,Middle:..,Ring:..,Thumb:..` about 50 times per second. Raw values are 0 to 1023 and not linear in force; the dataset uses a short median filter and treats values under 50 as no contact.
