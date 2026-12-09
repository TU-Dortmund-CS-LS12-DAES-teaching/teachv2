idf_component_register( SRCS "src/GxEPD2_EPD.cpp"
    INCLUDE_DIRS "src" "src/bitmaps" "src/epd" "src/epd3c" "src/it8951" 
    REQUIRES espressif__arduino-esp32)
project(GxEPD2)