idf_component_register(SRCS selfdriving/selfdrive.cpp selfdriving/race.cpp main.cpp sensor.cpp lidar.cpp imu.cpp wifi.cpp drive.cpp light.cpp vl53l0x-arduino/VL53L0X.cpp SparkFun_ICM-20948_ArduinoLibrary/src/ICM_20948.cpp SparkFun_ICM-20948_ArduinoLibrary/src/util/ICM_20948_C.c
                       PRIV_REQUIRES common spi_flash nvs_flash esp_wifi efuse esp_driver_ledc
                       INCLUDE_DIRS "")
