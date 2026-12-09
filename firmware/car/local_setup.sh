#!/bin/bash

#check if local_esp directory exists
if [ -d "local_esp" ]; then
    source local_esp/esp-idf/export.sh
else
    mkdir -p local_esp
    cd local_esp
    git clone -b v5.5.4 --depth=1 --recursive --shallow-submodules https://github.com/espressif/esp-idf.git
    cd esp-idf
    ./install.sh esp32c6
    source ./export.sh
    cd ..
    cd ..
fi