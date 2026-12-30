cmake_minimum_required(VERSION 3.19)

project(mviewCRG VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
        set(CMAKE_BUILD_TYPE Release CACHE STRING "Build Type")
        set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS Debug Release RelWithDebInfo MinSizeRel)
    endif()
endif()

find_package(OpenGL REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGLWidgets)

# Configurable OpenCRG locations for standalone builds (when mviewCRG is shipped without OpenCRG-v2.0.1)
set(OPENCRG_ROOT "" CACHE PATH "Path to an external OpenCRG-v2.0.1 repository root")
set(OPENCRG_LIBRARY "" CACHE FILEPATH "Optional path to a prebuilt libOpenCRG library (.a/.so/.lib)")

if(OPENCRG_ROOT)
    set(_DEFAULT_OPENCRG_BASELIB_DIR "${OPENCRG_ROOT}/c-api/baselib")
else()
    set(_DEFAULT_OPENCRG_BASELIB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../baselib")
endif()

set(OPENCRG_BASELIB_DIR "${_DEFAULT_OPENCRG_BASELIB_DIR}" CACHE PATH "Path to OpenCRG c-api/baselib directory")
set(OPENCRG_BASELIB_INC "${OPENCRG_BASELIB_DIR}/inc" CACHE PATH "Path to OpenCRG baselib include directory (contains crgBaseLib.h)")
set(MVIEWCRG_OUTPUT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/bin" CACHE PATH "Output directory for the mviewCRG executable")

# Resolve OpenCRG dependency:
#   1) Root c-api CMake build (target OpenCRG already exists)
#   2) Prebuilt library specified via -DOPENCRG_LIBRARY=... and -DOPENCRG_BASELIB_INC=...
#   3) Source build via -DOPENCRG_ROOT=... or -DOPENCRG_BASELIB_DIR=... (or in-tree ../baselib)
if(TARGET OpenCRG)
    set(MVIEWCRG_OPENCRG_TARGET OpenCRG)
elseif(OPENCRG_LIBRARY)
    if(NOT EXISTS "${OPENCRG_LIBRARY}")
        message(FATAL_ERROR "OPENCRG_LIBRARY does not exist: ${OPENCRG_LIBRARY}")
    endif()
    if(NOT EXISTS "${OPENCRG_BASELIB_INC}/crgBaseLib.h")
        message(FATAL_ERROR "crgBaseLib.h not found in OPENCRG_BASELIB_INC: ${OPENCRG_BASELIB_INC}")
    endif()
    add_library(OpenCRG_Prebuilt UNKNOWN IMPORTED)
    set_target_properties(OpenCRG_Prebuilt PROPERTIES
        IMPORTED_LOCATION "${OPENCRG_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${OPENCRG_BASELIB_INC}"
    )
    set(MVIEWCRG_OPENCRG_TARGET OpenCRG_Prebuilt)
elseif(EXISTS "${OPENCRG_BASELIB_DIR}/CMakeLists.txt")
    add_subdirectory("${OPENCRG_BASELIB_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/baselib")
    set(MVIEWCRG_OPENCRG_TARGET OpenCRG)
else()
    message(FATAL_ERROR
        "OpenCRG was not found.\n"
        "Since mviewCRG is distributed without OpenCRG-v2.0.1, specify one of:\n"
        "  -DOPENCRG_ROOT=/path/to/OpenCRG-v2.0.1\n"
        "  -DOPENCRG_BASELIB_DIR=/path/to/OpenCRG-v2.0.1/c-api/baselib\n"
        "  -DOPENCRG_BASELIB_INC=/path/to/inc -DOPENCRG_LIBRARY=/path/to/libOpenCRG.a"
    )
endif()

add_executable(mviewCRG
    src/main.cpp
    src/CrgRoadModel.h
    src/CrgRoadModel.cpp
    src/Simulation.h
    src/Simulation.cpp
    src/MeshPrimitives.h
    src/CrRendererWidget.h
    src/CrRendererWidget.cpp
    src/TelemetryChartWidget.h
    src/TelemetryChartWidget.cpp
    src/MainWindow.h
    src/MainWindow.cpp
)

set_target_properties(mviewCRG PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "$<1:${MVIEWCRG_OUTPUT_DIR}>"
)

target_include_directories(mviewCRG PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${OPENCRG_BASELIB_INC}"
)

target_link_libraries(mviewCRG PRIVATE
    ${MVIEWCRG_OPENCRG_TARGET}
    Qt6::Widgets
    Qt6::OpenGLWidgets
    OpenGL::GL
)

if(UNIX AND NOT APPLE)
    target_link_libraries(mviewCRG PRIVATE m)
endif()
