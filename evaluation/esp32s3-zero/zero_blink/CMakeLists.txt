cmake_minimum_required(VERSION 3.20.0)

# Zephyr Utilities: retain automatic overlays and add this application's editable overlay.
if(NOT DEFINED ZEPHYR_UTILS_DEFAULT_OVERLAY)
  if(DEFINED DTC_OVERLAY_FILE)
    set(ZEPHYR_UTILS_DEFAULT_OVERLAY OFF CACHE BOOL "Include the generated default application overlay")
  else()
    set(ZEPHYR_UTILS_DEFAULT_OVERLAY ON CACHE BOOL "Include the generated default application overlay")
  endif()
endif()
if(ZEPHYR_UTILS_DEFAULT_OVERLAY AND "${BOARD}" STREQUAL "esp32s3_zero/esp32s3/procpu")
  list(PREPEND EXTRA_DTC_OVERLAY_FILE "${CMAKE_CURRENT_SOURCE_DIR}/overlays/esp32s3_zero_esp32s3_procpu.overlay")
endif()
# End Zephyr Utilities default overlay.


find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(zero_blink LANGUAGES C)

# Protobuf contracts, encoded with nanopb. Copies of the documentation repository:
#   proto/motion.proto, motion.options <- spec/motion.proto, scripts/contract/motion.options
#   proto/reference-profile.json       <- spec/reference-profile.json (hashed only)
#   proto/trace.proto, trace.options   <- spec/trace.proto, spec/trace.options
list(APPEND CMAKE_MODULE_PATH ${ZEPHYR_BASE}/modules/nanopb)
include(nanopb)
zephyr_nanopb_sources(app proto/motion.proto proto/trace.proto)

# Hello.schema_sha256 and Hello.profile_sha256: SHA-256 over the exact bytes of the
# compiled schema and of the profile copy (proto/reference-profile.json <-
# spec/reference-profile.json). Computed here so the announced hashes cannot drift
# from the built code. CRLF line endings would silently change both hashes.
foreach(contract_file motion.proto reference-profile.json)
  file(READ ${CMAKE_CURRENT_SOURCE_DIR}/proto/${contract_file} contract_content)
  string(FIND "${contract_content}" "\r" contract_cr)
  if(NOT contract_cr EQUAL -1)
    message(FATAL_ERROR "proto/${contract_file} has CRLF line endings; its contract hash would not match. Check it out with LF (see .gitattributes).")
  endif()
endforeach()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  ${CMAKE_CURRENT_SOURCE_DIR}/proto/motion.proto ${CMAKE_CURRENT_SOURCE_DIR}/proto/reference-profile.json)
file(SHA256 ${CMAKE_CURRENT_SOURCE_DIR}/proto/motion.proto APP_SCHEMA_SHA256)
file(SHA256 ${CMAKE_CURRENT_SOURCE_DIR}/proto/reference-profile.json APP_PROFILE_SHA256)
message(STATUS "Contract schema SHA-256: ${APP_SCHEMA_SHA256}")
message(STATUS "Contract profile SHA-256: ${APP_PROFILE_SHA256}")
zephyr_compile_definitions(
  APP_SCHEMA_SHA256_HEX="${APP_SCHEMA_SHA256}"
  APP_PROFILE_SHA256_HEX="${APP_PROFILE_SHA256}"
)

target_sources(app PRIVATE
  src/main.c
  src/led.c
  src/buzzer.c
  src/imu.c
  src/motion_codec.c
  src/pending.c
  src/udp_sender.c
  src/feedback.c
  src/control.c
  src/control_codec.c
  src/health.c
  src/trace.c
  src/tp.c
  src/wifi.c
)
