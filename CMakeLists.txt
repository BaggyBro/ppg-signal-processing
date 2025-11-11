# ============================================================
# Max30102 Wi-Fi JSON Sender (Zephyr App)
# Author: Bhavik Desai
# Board: B-L475E-IOT01A (disco_l475_iot1)
# ============================================================

cmake_minimum_required(VERSION 3.20.0)

# Find Zephyr package and set project name
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(max30102_wifi_sender)

# Add your source files
target_sources(app PRIVATE
  src/main.c
  src/wifi.c
)

# Add your include directory
target_include_directories(app PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# Optional: Enable extra warnings and optimization
zephyr_compile_options(-Wall -Wextra -Wno-unused-parameter)
