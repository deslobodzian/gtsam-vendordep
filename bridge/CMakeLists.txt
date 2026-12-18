cmake_minimum_required(VERSION 3.20)
project(gtsam_bridge LANGUAGES CXX C)

set(GTSAM_SOURCE_DIR "" CACHE PATH "Path to GTSAM 4.3.0 source tree")
if(NOT EXISTS "${GTSAM_SOURCE_DIR}/CMakeLists.txt")
  message(FATAL_ERROR "GTSAM_SOURCE_DIR must point to extracted GTSAM source (got: '${GTSAM_SOURCE_DIR}')")
endif()

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_C_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-fno-gnu-unique>)
endif()

add_subdirectory("${GTSAM_SOURCE_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/gtsam" EXCLUDE_FROM_ALL)

set_target_properties(gtsam PROPERTIES
  CXX_VISIBILITY_PRESET hidden
  C_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON
)
if(TARGET cephes-gtsam)
  set_target_properties(cephes-gtsam PROPERTIES
    C_VISIBILITY_PRESET hidden
  )
endif()

add_library(gtsam_bridge STATIC
  src/GtsamPoseGraphBridge.cpp
)

target_compile_features(gtsam_bridge PRIVATE cxx_std_17)
set_target_properties(gtsam_bridge PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
  CXX_EXTENSIONS OFF
  CXX_VISIBILITY_PRESET hidden
  C_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON
  POSITION_INDEPENDENT_CODE ON
)

if(MSVC)
  target_compile_options(gtsam_bridge PRIVATE /W3 /WX)
else()
  target_compile_options(gtsam_bridge PRIVATE
    -Wall
    -Wextra
    -pedantic
    -Werror
    -Wno-unused-parameter
  )
endif()

target_include_directories(gtsam_bridge PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_include_directories(gtsam_bridge SYSTEM BEFORE PRIVATE
  "${GTSAM_SOURCE_DIR}"
  "${CMAKE_CURRENT_BINARY_DIR}/gtsam"
  "${GTSAM_SOURCE_DIR}/gtsam/3rdparty/Eigen"
)

target_link_libraries(gtsam_bridge PRIVATE gtsam)

set(GTSAM_BUNDLE_WORK_DIR "${CMAKE_CURRENT_BINARY_DIR}/bundle_work")

if(MSVC)
  set(GTSAM_BUNDLED_LIB "${CMAKE_BINARY_DIR}/lib/$<CONFIG>/gtsam_bridge_bundled.lib")
  if(CMAKE_AR)
    set(GTSAM_BRIDGE_MSVC_LIB "${CMAKE_AR}")
  else()
    find_program(GTSAM_BRIDGE_MSVC_LIB NAMES lib.exe REQUIRED)
  endif()
  add_custom_command(
    OUTPUT "${GTSAM_BUNDLED_LIB}"
    DEPENDS gtsam_bridge gtsam cephes-gtsam
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${CMAKE_BINARY_DIR}/lib/$<CONFIG>"
    COMMAND "${GTSAM_BRIDGE_MSVC_LIB}" /NOLOGO "/OUT:${GTSAM_BUNDLED_LIB}"
      $<TARGET_FILE:gtsam_bridge>
      $<TARGET_FILE:gtsam>
      $<TARGET_FILE:cephes-gtsam>
    COMMENT "Bundling gtsam_bridge_bundled.lib (MSVC)"
    VERBATIM
  )
elseif(APPLE)
  set(GTSAM_BUNDLED_LIB "${CMAKE_BINARY_DIR}/lib/libgtsam_bridge_bundled.a")
  find_program(GTSAM_BRIDGE_LIPO NAMES lipo REQUIRED)
  set(GTSAM_BUNDLE_APPLE_SCRIPT "${CMAKE_CURRENT_BINARY_DIR}/bundle_apple.sh")
  string(REPLACE ";" " " _gtsam_osx_archs "${CMAKE_OSX_ARCHITECTURES}")
  file(WRITE "${GTSAM_BUNDLE_APPLE_SCRIPT}" [=[#!/usr/bin/env bash
set -euo pipefail
LIPO_BIN="$1"
AR_BIN="$2"
LD_BIN="$3"
BRIDGE_LIB="$4"
GTSAM_LIB="$5"
CEPHES_LIB="$6"
OSX_ARCHS="$7"
WORK_DIR="$8"
OUT_LIB="$9"

rm -rf "${WORK_DIR}"
mkdir -p "${WORK_DIR}"

ARCHS=()
if [ -n "${OSX_ARCHS}" ]; then
  read -r -a ARCHS <<< "${OSX_ARCHS}"
else
  ARCHS=("$(uname -m)")
fi

extract_slice() {
  local src="$1"
  local arch="$2"
  local dst="$3"
  local arch_list
  arch_list="$("${LIPO_BIN}" -archs "${src}")"
  if [[ "${arch_list}" == *" "* ]]; then
    "${LIPO_BIN}" "${src}" -thin "${arch}" -output "${dst}"
  else
    cp "${src}" "${dst}"
  fi
}

THIN_LIBS=()
for ARCH in "${ARCHS[@]}"; do
  ARCH_DIR="${WORK_DIR}/${ARCH}"
  mkdir -p "${ARCH_DIR}/bridge_objs"
  extract_slice "${BRIDGE_LIB}" "${ARCH}" "${ARCH_DIR}/libgtsam_bridge.a"
  extract_slice "${GTSAM_LIB}" "${ARCH}" "${ARCH_DIR}/libgtsam.a"
  extract_slice "${CEPHES_LIB}" "${ARCH}" "${ARCH_DIR}/libcephes-gtsam.a"
  (cd "${ARCH_DIR}/bridge_objs" && "${AR_BIN}" x "${ARCH_DIR}/libgtsam_bridge.a")
  BRIDGE_OBJS=()
  while IFS= read -r obj; do
    BRIDGE_OBJS+=("${obj}")
  done < <(find "${ARCH_DIR}/bridge_objs" -maxdepth 1 -name '*.o' | sort)
  "${LD_BIN}" -r -arch "${ARCH}" \
    -exported_symbol '__ZN7frc56876detail20GtsamPoseGraphBridge*' \
    -exported_symbol '__ZNK7frc56876detail20GtsamPoseGraphBridge*' \
    -o "${ARCH_DIR}/combined.o" \
    "${BRIDGE_OBJS[@]}" \
    "${ARCH_DIR}/libgtsam.a" \
    "${ARCH_DIR}/libcephes-gtsam.a"
  rm -f "${ARCH_DIR}/libgtsam_bridge_bundled.a"
  ZERO_AR_DATE=1 "${AR_BIN}" rcs "${ARCH_DIR}/libgtsam_bridge_bundled.a" "${ARCH_DIR}/combined.o"
  THIN_LIBS+=("${ARCH_DIR}/libgtsam_bridge_bundled.a")
done

if [ "${#THIN_LIBS[@]}" -gt 1 ]; then
  "${LIPO_BIN}" -create "${THIN_LIBS[@]}" -output "${OUT_LIB}.tmp"
else
  cp "${THIN_LIBS[0]}" "${OUT_LIB}.tmp"
fi
mv "${OUT_LIB}.tmp" "${OUT_LIB}"
]=])
  add_custom_command(
    OUTPUT "${GTSAM_BUNDLED_LIB}"
    DEPENDS gtsam_bridge gtsam cephes-gtsam "${GTSAM_BUNDLE_APPLE_SCRIPT}"
    COMMAND /bin/bash "${GTSAM_BUNDLE_APPLE_SCRIPT}"
      "${GTSAM_BRIDGE_LIPO}"
      "${CMAKE_AR}"
      "${CMAKE_LINKER}"
      $<TARGET_FILE:gtsam_bridge>
      $<TARGET_FILE:gtsam>
      $<TARGET_FILE:cephes-gtsam>
      "${_gtsam_osx_archs}"
      "${GTSAM_BUNDLE_WORK_DIR}"
      "${GTSAM_BUNDLED_LIB}"
    COMMENT "Localizing and bundling libgtsam_bridge_bundled.a (Apple)"
    VERBATIM
  )
else()
  set(GTSAM_BUNDLED_LIB "${CMAKE_BINARY_DIR}/lib/libgtsam_bridge_bundled.a")
  if(DEFINED CMAKE_OBJCOPY AND EXISTS "${CMAKE_OBJCOPY}")
    set(GTSAM_BRIDGE_OBJCOPY "${CMAKE_OBJCOPY}")
  else()
    get_filename_component(_gtsam_toolchain_bin "${CMAKE_LINKER}" DIRECTORY)
    find_program(GTSAM_BRIDGE_OBJCOPY
      NAMES aarch64-systemcore2027-linux-gnu-objcopy objcopy
      HINTS "${_gtsam_toolchain_bin}"
      NO_DEFAULT_PATH
    )
    if(NOT GTSAM_BRIDGE_OBJCOPY)
      find_program(GTSAM_BRIDGE_OBJCOPY NAMES objcopy REQUIRED)
    endif()
  endif()

  add_custom_command(
    OUTPUT "${GTSAM_BUNDLED_LIB}"
    DEPENDS gtsam_bridge gtsam cephes-gtsam
    COMMAND "${CMAKE_COMMAND}" -E rm -rf "${GTSAM_BUNDLE_WORK_DIR}"
    COMMAND "${CMAKE_COMMAND}" -E make_directory "${GTSAM_BUNDLE_WORK_DIR}"
    COMMAND "${CMAKE_LINKER}" -r --force-group-allocation -o "${GTSAM_BUNDLE_WORK_DIR}/combined.o"
      $<TARGET_OBJECTS:gtsam_bridge>
      --start-group
      $<TARGET_FILE:gtsam>
      $<TARGET_FILE:cephes-gtsam>
      --end-group
    COMMAND "${GTSAM_BRIDGE_OBJCOPY}" --wildcard
      --keep-global-symbol=_ZN7frc56876detail20GtsamPoseGraphBridge*
      --keep-global-symbol=_ZNK7frc56876detail20GtsamPoseGraphBridge*
      "${GTSAM_BUNDLE_WORK_DIR}/combined.o"
      "${GTSAM_BUNDLE_WORK_DIR}/combined_local.o"
    COMMAND "${CMAKE_COMMAND}" -E rm -f "${GTSAM_BUNDLED_LIB}"
    COMMAND "${CMAKE_AR}" rcDs "${GTSAM_BUNDLED_LIB}" "${GTSAM_BUNDLE_WORK_DIR}/combined_local.o"
    COMMENT "Localizing and bundling libgtsam_bridge_bundled.a (ELF)"
    VERBATIM
  )
endif()

add_custom_target(gtsam_bridge_bundled ALL
  DEPENDS "${GTSAM_BUNDLED_LIB}"
)
