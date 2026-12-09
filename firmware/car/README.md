# Car Firmware

Firmware for the ESP32-C6 in the car. It controls the motor controller (ESC) and the steering servo, reads 5 VL53L0X distance sensors, and exchanges packets with the [Watchy](../watchy/README.md) over ESP-NOW.

## Setup

```bash
git submodule update --init .   # sensor libraries in main/
source local_setup.sh           # first run installs ESP-IDF v5.5.4 into local_esp/
idf.py build flash monitor
```

## Configuration

| Setting | File | Meaning |
|---------|------|---------|
| `DRIVE_MODE` | [main/main.cpp](main/main.cpp) | `MODE_REMOTE` (watch), `MODE_SELFDRIVE` or `MODE_RACE` (needs the IMU) |
| `IMU_ENABLED` | [main/main.cpp](main/main.cpp) | ICM-20948 on or off |
| `LIGHT_ENABLED` | [main/light.h](main/light.h) | LED strip on or off |
| `paired_watch_addresses` | [main/wifi.cpp](main/wifi.cpp) | MAC of the watch. The ESP-NOW channel is 7 and must match the watch. |
| `SPEED_SCALE`, `STOP_*` | [main/drive.cpp](main/drive.cpp) | Gas scaling and obstacle stop distances |

## Tasks

| Task | File | Role |
|------|------|------|
| Sensor | [sensor.cpp](main/sensor.cpp) | Every 20 ms: reads distance sensors and IMU, passes the readings to the other tasks |
| Drive | [drive.cpp](main/drive.cpp) | Executes the newest drive command. Stops after 600 ms without a command. |
| Steer | [drive.cpp](main/drive.cpp) | Moves the steering servo at a limited rate |
| Send | [wifi.cpp](main/wifi.cpp) | Every 100 ms: sends the readings to the watch |
| Self Driving | [selfdrive.cpp](main/selfdriving/selfdrive.cpp) | `MODE_SELFDRIVE` only: steers towards free space, backs up and turns at obstacles |
| Race | [race.cpp](main/selfdriving/race.cpp) | `MODE_RACE` only: drives straight for 2 s by the IMU heading |

Queues are used for communication between tasks and hold only the newest value. Drive commands come from only the watch, the Self Driving task, or the Race task.

The drive task brakes when a sensor sees an obstacle in the steering direction. A drive command with the `freedom` flag from the watchy set turns this off.

## Pins

| GPIO | Use |
|------|-----|
| 6, 7 | I2C SDA, SCL |
| 0, 1, 2, 3, 10 | Power pins of the distance sensors |
| 11 | ESC |
| 18 | Steering servo |
| 19 | Sensor servo |
| 20 | LED strip |

The ESC is a Hobbywing QuicRun WP 10BL60 G2 in running mode "Forward with reverse". Its drag brake stops the car. For different ESCs, the PWM values may need to be adapted.
