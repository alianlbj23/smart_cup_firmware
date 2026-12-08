# For more information about build system see
# https://docs.espressif.com/projects/esp-idf/en/latest/api-guides/build-system.html
# The following five lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

# 韌體版號只寫在 main/ble_gatt_svr.h 的 CUP_FW_*：這裡讀出來當 PROJECT_VER，寫進映像檔的 esp_app_desc_t，
# 藍牙更新工具（tools/ble_ota.py）讀 .bin 就知道是哪一版
file(STRINGS "${CMAKE_CURRENT_LIST_DIR}/main/ble_gatt_svr.h" _cup_fw REGEX "^#define CUP_FW_(MAJOR|MINOR|PATCH) ")
string(REGEX REPLACE ".*CUP_FW_MAJOR ([0-9]+).*" "\\1" _maj "${_cup_fw}")
string(REGEX REPLACE ".*CUP_FW_MINOR ([0-9]+).*" "\\1" _min "${_cup_fw}")
string(REGEX REPLACE ".*CUP_FW_PATCH ([0-9]+).*" "\\1" _pat "${_cup_fw}")
set(PROJECT_VER "${_maj}.${_min}.${_pat}")
# 改了版號要重新執行 CMake，PROJECT_VER 才會跟著變
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/main/ble_gatt_svr.h")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(smart_cup_test)