cmake_minimum_required(VERSION 3.16)

set(EXTRA_COMPONENT_DIRS
    ${CMAKE_CURRENT_SOURCE_DIR}/components
    ${CMAKE_CURRENT_SOURCE_DIR}/../md7_protocol
)
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/../md7_protocol/include/md7_protocol.h")
    message(FATAL_ERROR
        "md7_protocol component not found next to this project.\n"
        "It holds the shared board-to-board protocol header — check out "
        "md7_protocol alongside ml_synth_sampler_example.")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(ml_synth_sampler_example)
