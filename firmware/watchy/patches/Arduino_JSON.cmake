idf_component_register( SRCS "src/JSON.cpp" "src/JSONVar.cpp"
    INCLUDE_DIRS "src"
    REQUIRES espressif__arduino-esp32)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=uninitialized)
project(ArduinoJSON)
