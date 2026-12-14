cmake_minimum_required(VERSION 3.14)

project(libOpenDrive VERSION 0.6.0 DESCRIPTION ".xodr library")

include(FetchContent)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

option(OPENDRIVE_BUILD_TESTS "Build OpenDrive tests" OFF)

find_package(pugixml QUIET CONFIG)
if(NOT TARGET pugixml::pugixml)
    if(TARGET pugixml)
        add_library(pugixml::pugixml ALIAS pugixml)
    else()
        FetchContent_Declare(
            pugixml
            GIT_REPOSITORY https://github.com/zeux/pugixml.git
            GIT_TAG v1.14
        )
        FetchContent_MakeAvailable(pugixml)
        add_library(pugixml::pugixml ALIAS pugixml)
    endif()
endif()

find_package(fmt QUIET CONFIG)
if(NOT TARGET fmt::fmt)
    if(TARGET fmt)
        add_library(fmt::fmt ALIAS fmt)
    else()
        if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
            set(FMT_INSTALL ON CACHE BOOL "" FORCE)
        endif()
        FetchContent_Declare(
            fmtlib
            GIT_REPOSITORY https://github.com/fmtlib/fmt.git
            GIT_TAG 12.1.0
        )
        FetchContent_MakeAvailable(fmtlib)
    endif()
endif()

find_package(magic_enum QUIET CONFIG)
if(NOT TARGET magic_enum::magic_enum)
    if(TARGET magic_enum)
        add_library(magic_enum::magic_enum ALIAS magic_enum)
    else()
        if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
            set(MAGIC_ENUM_OPT_INSTALL ON CACHE BOOL "" FORCE)
        endif()
        FetchContent_Declare(
            magic_enum
            GIT_REPOSITORY https://github.com/Neargye/magic_enum.git
            GIT_TAG v0.9.8
        )
        FetchContent_MakeAvailable(magic_enum)
    endif()
endif()

set(SOURCES
    src/Geometries/Arc.cpp
    src/Geometries/CubicSpline.cpp
    src/Geometries/Line.cpp
    src/Geometries/ParamPoly3.cpp
    src/Geometries/Poly3.cpp
    src/Geometries/RoadGeometry.cpp
    src/Geometries/Spiral.cpp
    src/Geometries/Spiral/odrSpiral.cpp
    src/Junction.cpp
    src/Lane.cpp
    src/Sampler.cpp
    src/LaneSection.cpp
    src/Mesh.cpp
    src/OdrNode.cpp
    src/OpenDriveMap.cpp
    src/RefLine.cpp
    src/Road.cpp
    src/RoadMark.cpp
    src/RoadObject.cpp
    src/RoadSignal.cpp
    src/RoutingGraph.cpp
)

add_library(OpenDrive ${SOURCES})
add_library(OpenDrive::OpenDrive ALIAS OpenDrive)
set_target_properties(OpenDrive PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
    POSITION_INDEPENDENT_CODE ON
)
if(MSVC)
    target_compile_options(OpenDrive PRIVATE /W3 /EHsc)
    target_compile_definitions(OpenDrive PRIVATE _USE_MATH_DEFINES)
else()
    target_compile_options(OpenDrive PRIVATE -Wall -Wextra)
endif()

target_link_libraries(OpenDrive PUBLIC pugixml::pugixml)
target_link_libraries(OpenDrive PUBLIC fmt::fmt)
target_link_libraries(OpenDrive PUBLIC magic_enum::magic_enum)

target_include_directories(
    OpenDrive PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

if(OPENDRIVE_BUILD_TESTS)
    include(CTest)
    FetchContent_Declare(
        Catch2
        GIT_REPOSITORY https://github.com/catchorg/Catch2.git
        GIT_TAG v3.4.0
    )
    FetchContent_MakeAvailable(Catch2)
    include(Catch)

    add_executable(tests tests/test.cpp)
    set_target_properties(tests PROPERTIES
        CXX_STANDARD 17
        CXX_STANDARD_REQUIRED ON
    )
    target_link_libraries(tests PRIVATE OpenDrive Catch2::Catch2WithMain)
    catch_discover_tests(tests WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/tests)
endif()

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    install(
        TARGETS OpenDrive
        EXPORT OpenDriveTargets
        INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )

    install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/libodr DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

    install(
        EXPORT OpenDriveTargets
        NAMESPACE OpenDrive::
        FILE OpenDriveTargets.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/OpenDrive
    )

    write_basic_package_version_file(
        "${CMAKE_CURRENT_BINARY_DIR}/OpenDriveConfigVersion.cmake"
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY ExactVersion
    )

    configure_package_config_file(
        "${CMAKE_CURRENT_SOURCE_DIR}/OpenDriveConfig.cmake.in"
        "${CMAKE_CURRENT_BINARY_DIR}/OpenDriveConfig.cmake"
        INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/OpenDrive
    )

    install(FILES
        "${CMAKE_CURRENT_BINARY_DIR}/OpenDriveConfig.cmake"
        "${CMAKE_CURRENT_BINARY_DIR}/OpenDriveConfigVersion.cmake"
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/OpenDrive
    )
endif()
