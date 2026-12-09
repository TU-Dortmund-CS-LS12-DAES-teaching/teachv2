#!/bin/bash
# Sets up the development environment: clones ESP-IDF v5.5.4 and all required
# Arduino/Watchy libraries into esp/, then applies compatibility patches.
# arduino-esp32 is now pulled via the ESP Component Manager (see idf_component.yml).
# Prerequisites: git, Python 3
set -e

thispath=$(realpath .)

if [ -d "esp" ]; then
    source esp/esp-idf/export.sh
else
    mkdir -p esp
    cd esp
    git clone --depth 1 --branch v5.5.4 --recursive --shallow-submodules https://github.com/espressif/esp-idf.git

    mkdir watchy
    cd watchy
    git clone --depth 1 --branch 1.17.4 https://github.com/adafruit/Adafruit_BusIO.git
    git clone --depth 1 --branch 1.12.6 https://github.com/adafruit/Adafruit-GFX-Library.git
    git clone --depth 1 --branch 0.2.0 https://github.com/arduino-libraries/Arduino_JSON.git
    git clone --depth 1 --branch 2.0.1 https://github.com/JChristensen/DS3232RTC.git
    git clone --depth 1 --branch 1.6.9 https://github.com/ZinggJM/GxEPD2.git
    git clone --depth 1 --branch 3.2.1 https://github.com/arduino-libraries/NTPClient.git
    git clone --depth 1 --branch 1.0.3 https://github.com/orbitalair/Rtc_Pcf8563.git
    git clone --depth 1 --branch v1.6.1 https://github.com/PaulStoffregen/Time.git
    git clone --depth 1 --branch v1.4.15 https://github.com/sqfmi/Watchy.git
    git clone --depth 1 --branch v2.0.17 https://github.com/tzapu/WiFiManager.git

    cd $thispath
    cp patches/Arduino_JSON.cmake esp/watchy/Arduino_JSON/CMakeLists.txt
    cp patches/DS3232RTC.cmake esp/watchy/DS3232RTC/CMakeLists.txt
    cp patches/GxEPD2.cmake esp/watchy/GxEPD2/CMakeLists.txt
    cp patches/NTPClient.cmake esp/watchy/NTPClient/CMakeLists.txt
    cp patches/Rtc_Pcf8563.cmake esp/watchy/Rtc_Pcf8563/CMakeLists.txt
    cp patches/Time.cmake esp/watchy/Time/CMakeLists.txt
    cp patches/Watchy.cmake esp/watchy/Watchy/CMakeLists.txt

    cp patches/watchy-patch.diff esp/watchy/Watchy/
    cp patches/wifimanager-patch.diff esp/watchy/WiFiManager/

    cd $thispath/esp/watchy/Watchy/
    git apply watchy-patch.diff || echo "watchy-patch.diff did not apply cleanly (may be obsolete)"

    cd $thispath/esp/watchy/WiFiManager/
    git apply wifimanager-patch.diff || echo "wifimanager-patch.diff did not apply cleanly (may be obsolete)"

    # Rename the `arduino` component requirement so it resolves to the managed
    # component `espressif__arduino-esp32` (arduino-esp32 pulled via idf_component.yml).
    cd $thispath
    sed -i.bak 's/PRIV_REQUIRES arduino$/PRIV_REQUIRES espressif__arduino-esp32/' esp/watchy/WiFiManager/CMakeLists.txt && rm esp/watchy/WiFiManager/CMakeLists.txt.bak
    sed -i.bak 's/REQUIRES arduino Adafruit_BusIO/REQUIRES espressif__arduino-esp32 Adafruit_BusIO/' esp/watchy/Adafruit-GFX-Library/CMakeLists.txt && rm esp/watchy/Adafruit-GFX-Library/CMakeLists.txt.bak
    sed -i.bak 's/REQUIRES arduino-esp32/REQUIRES espressif__arduino-esp32/' esp/watchy/Adafruit_BusIO/CMakeLists.txt && rm esp/watchy/Adafruit_BusIO/CMakeLists.txt.bak

    cd $thispath/esp/esp-idf/
    chmod +x install.sh
    ./install.sh esp32
    source ./export.sh
    cd ..
    cd ..
fi