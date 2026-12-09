# Watchy Firmware

Firmware for the [Watchy](https://watchy.sqfmi.com/) V1.0 smartwatch (ESP32). It sends drive commands to the [car](../car/README.md) over ESP-NOW and shows the car's distance sensor readings as a radar on the e-paper display.

## Setup

```bash
./local_setup.sh   # once: installs ESP-IDF v5.5.4 and the Watchy libraries into esp/
./run.sh           # build, flash, monitor
```

`local_setup.sh` also applies the build files and fixes in [patches/](patches) to the libraries. At start the watch prints its MAC on the serial console. The car needs this address.

## Controls

| Input | Action |
|-------|--------|
| Tilt forward, backward | Gas forward, reverse |
| Tilt left, right | Steering |
| Top-right button | Toggles `D` (drive) and `P` (park). `P` stops the car. |
| Bottom-right button | Toggles `F` (freedom): the car no longer stops at obstacles |
| Top-left button | Reboots the watch |

After a switch to `D`, hold the watch level once. Gas is enabled only after that. The car accepts drive commands only in `MODE_REMOTE`.

## Display

| Element | Meaning |
|---------|---------|
| Triangle in the center | The car, facing up |
| Dotted ring | 1 m distance. The range is 2 m. |
| Dots | Obstacles. A line joins two neighbouring dots that fit one straight wall. |
| `D` or `P`, top right | Drive or park |
| `F`, bottom right | Freedom is on |
| `!` and a bar in front of the car | The car has stopped at an obstacle |

Readings older than 1 s are not shown.

## Configuration

All settings are in [main/config.h](main/config.h).

| Setting | Meaning |
|---------|---------|
| `CAR_MAC` | MAC of the car |
| `ESPNOW_CHANNEL` | 7, must match the car |
| `MAX_SPEED`, `MAX_ANGLE` | Largest gas and steering command |
| `TILT_FULL_DEG`, `TILT_DEAD_ZONE_DEG`, `TILT_EXPO` | Tilt for the full command, dead zone around level, response curve |
| `CONTROL_DEBUG`, `FRAME_DEBUG` | Serial output of every sent command and of every display frame as ASCII |

## Tasks

| Task | File | Role |
|------|------|------|
| `accel_task` | [main.cpp](main/main.cpp) | Every 20 ms: reads the BMA423 accelerometer and sends a drive command to the car |
| `map_task` | [main.cpp](main/main.cpp) | Every 400 ms: redraws the display if the picture has changed |

The button interrupt and the ESP-NOW receive callback pass their data to the tasks through queues of length 1 that hold the newest value. Received packets are kept in [sensor.cpp](main/sensor.cpp).
