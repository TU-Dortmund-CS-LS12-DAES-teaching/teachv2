idf_component_register( SRCS "src/DS3232RTC.cpp"
    INCLUDE_DIRS "src" 
    REQUIRES espressif__arduino-esp32 Time)
project(DS3232RTC)