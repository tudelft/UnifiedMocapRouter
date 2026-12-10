# Copyright 2026 Delft University of Technology / The Paparazzi Team
# SPDX-License-Identifier: GPL-3.0-or-later
#
# Generates version_info.hpp with:
#   "UnifiedMocapRouter <TAG>"          when HEAD matches an exact git tag
#   "UnifiedMocapRouter Git SHA: <SHA>" when HEAD has no exact tag
# Only updates OUTPUT_FILE when contents actually change to avoid unnecessary rebuilds.

find_program(GIT_EXECUTABLE git)

set(UMR_VERSION_DETAIL "Git SHA: unknown")

if(GIT_EXECUTABLE)
    execute_process(
        COMMAND "${GIT_EXECUTABLE}" -C "${SOURCE_DIR}" describe --tags --exact-match HEAD
        RESULT_VARIABLE TAG_RES
        OUTPUT_VARIABLE GIT_TAG
        ERROR_QUIET
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    if(TAG_RES EQUAL 0 AND NOT "${GIT_TAG}" STREQUAL "")
        set(UMR_VERSION_DETAIL "${GIT_TAG}")
    else()
        execute_process(
            COMMAND "${GIT_EXECUTABLE}" -C "${SOURCE_DIR}" rev-parse --short HEAD
            RESULT_VARIABLE SHA_RES
            OUTPUT_VARIABLE GIT_SHA
            ERROR_QUIET
            OUTPUT_STRIP_TRAILING_WHITESPACE
        )
        if(SHA_RES EQUAL 0 AND NOT "${GIT_SHA}" STREQUAL "")
            set(UMR_VERSION_DETAIL "Git SHA: ${GIT_SHA}")
        endif()
    endif()
endif()

set(NEW_CONTENT
"#ifndef H_UMR_VERSION_INFO
#define H_UMR_VERSION_INFO

#define UMR_VERSION_STRING \"UnifiedMocapRouter ${UMR_VERSION_DETAIL}\"

#endif // H_UMR_VERSION_INFO
")

get_filename_component(OUT_DIR "${OUTPUT_FILE}" DIRECTORY)
file(MAKE_DIRECTORY "${OUT_DIR}")

set(EXISTING_CONTENT "")
if(EXISTS "${OUTPUT_FILE}")
    file(READ "${OUTPUT_FILE}" EXISTING_CONTENT)
endif()

if(NOT "${EXISTING_CONTENT}" STREQUAL "${NEW_CONTENT}")
    file(WRITE "${OUTPUT_FILE}" "${NEW_CONTENT}")
endif()
