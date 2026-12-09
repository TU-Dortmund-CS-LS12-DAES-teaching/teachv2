# TEACHv2

RC car with an ESP32-C6, controlled by a [Watchy](https://watchy.sqfmi.com/) smartwatch over ESP-NOW. The car can also drive on its own. We use a [Reely Rat Max
Brushless](https://asset.conrad.com/media10/add/160267/c1/-/gl/002350334ML00/bedienungs-und-sicherheitshinweise-2350334-reely-rat-max-brushless-110-xl-rc-modellauto-elektro-rally-allradantrieb-4wd-rtr-24-ghz.pdf) off-the-shelf RC car as a basis.

| Path | Content |
|------|---------|
| [firmware/car](firmware/car) | Car firmware: motor and steering, 5 VL53L0X distance sensors on a servo, optional ICM-20948 IMU ([README](firmware/car/README.md)) |
| [firmware/watchy](firmware/watchy) | Watch firmware: tilt to steer, radar view on the display ([README](firmware/watchy/README.md)) |
| [firmware/common](firmware/common) | Packet structs shared by both firmwares |
| [main_pcb](main_pcb), [sensor_pcb](sensor_pcb) | KiCad boards |

## Build

Both firmwares use ESP-IDF v5.5.4. The setup scripts install it locally.

```bash
git submodule update --init firmware/car/main

cd firmware/car
source local_setup.sh        # first run installs ESP-IDF
idf.py build flash monitor

cd ../watchy
./local_setup.sh             # once
./run.sh                     # build, flash, monitor
```

## Configuration

- Drive mode: `DRIVE_MODE` in [firmware/car/main/main.cpp](firmware/car/main/main.cpp). Options: `MODE_REMOTE` (watch), `MODE_SELFDRIVE`, `MODE_RACE` (needs `IMU_ENABLED 1`).
- Watch MAC: `paired_watch_addresses` in [firmware/car/main/wifi.cpp](firmware/car/main/wifi.cpp).
- Car MAC: `CAR_MAC` in [firmware/watchy/main/config.h](firmware/watchy/main/config.h).
- After a change to [interface.h](firmware/common/interface.h), flash both devices.
