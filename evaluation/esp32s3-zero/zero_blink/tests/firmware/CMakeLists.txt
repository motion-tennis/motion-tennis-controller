cmake_minimum_required(VERSION 3.20.0)

# Unit tests for the hardware-independent firmware modules of zero_blink
# (pending.c, motion_codec.c, control_codec.c), run with ztest on native_sim.
# The modules are compiled unchanged from ../../src; the ESP32 timer and the
# trace recorder are replaced by test doubles (src/fakes.c).

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(zero_blink_firmware_tests LANGUAGES C)

set(APP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../..)

# Same contract and hashes as the application (see ../../CMakeLists.txt).
list(APPEND CMAKE_MODULE_PATH ${ZEPHYR_BASE}/modules/nanopb)
include(nanopb)
set(NANOPB_GENERATE_CPP_STANDALONE OFF)
nanopb_generate_cpp(proto_srcs proto_hdrs RELPATH ${APP_DIR} ${APP_DIR}/proto/motion.proto)
target_include_directories(app PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
target_sources(app PRIVATE ${proto_srcs} ${proto_hdrs})

file(SHA256 ${APP_DIR}/proto/motion.proto APP_SCHEMA_SHA256)
file(SHA256 ${APP_DIR}/proto/reference-profile.json APP_PROFILE_SHA256)
zephyr_compile_definitions(
  APP_SCHEMA_SHA256_HEX="${APP_SCHEMA_SHA256}"
  APP_PROFILE_SHA256_HEX="${APP_PROFILE_SHA256}"
)

# include/esp_timer.h stands in for the ESP-IDF header used by app_time.h.
target_include_directories(app PRIVATE include ${APP_DIR}/src)

target_sources(app PRIVATE
  ${APP_DIR}/src/pending.c
  ${APP_DIR}/src/motion_codec.c
  ${APP_DIR}/src/control_codec.c
  src/fakes.c
  src/test_pending.c
  src/test_motion_codec.c
  src/test_control_codec.c
)
