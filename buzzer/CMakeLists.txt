include($ENV{IDF_PATH}/tools/cmake/version.cmake)

set(srcs "src/buzzer.cpp")

idf_component_register(SRCS ${srcs}
                    REQUIRES "esp_driver_gpio" "esp_driver_ledc"
                    INCLUDE_DIRS "include")
