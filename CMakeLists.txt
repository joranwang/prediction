cmake_minimum_required(VERSION 3.15.1)
# TODO: revert to cmake version 3.16, cause Clion cannot support 3.19, need to update to cmake 3.19
#file(READ "package.json" PACKAGE_JSON)
#string(JSON PACKAGE_JSON_NAME GET ${PACKAGE_JSON} "name")
#string(JSON PACKAGE_JSON_VERSION GET ${PACKAGE_JSON} "version")
#string(JSON PACKAGE_JSON_DESCRIPTION GET ${PACKAGE_JSON} "description")
set(PACKAGE_JSON_NAME TK_prediction)
set(PACKAGE_JSON_VERSION 3.6.38.3)
set(CMAKE_CXX_COMPILER "/usr/bin/g++")
set(CMAKE_CXX_FLAGS "-std=c++14")
set(RELEASE_VERSION "3.0")
set(LOG_TAG "glog")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
project(${PACKAGE_JSON_NAME} VERSION ${PACKAGE_JSON_VERSION} LANGUAGES CXX)

option(BUILD_SHARED_LIBS "Build shared libraries" ON)
option(INSTALL_OPT_TK "Install on TK path" ON)
option(INSTALL_HEADERS "Install lib headers" ON)
option(JIAN "use TK jian log" ON)

if(INSTALL_OPT_TK)
  set(CMAKE_INSTALL_PREFIX "/opt/TK_master")
endif()

#if(INSTALL_OPT_TK)
#  set(CMAKE_INSTALL_PREFIX "/home/TK/port_new_ws/install_release")
#endif()

include(cmake/TK_utils.cmake)
include(CMakePackageConfigHelpers)
include(CMakeDependentOption)
include(CheckCXXCompilerFlag)
include(GNUInstallDirs)
include(CTest)

set(TARGET_NAME ${PROJECT_NAME})
set(PROJECT_DESCRIPTION "TK prediction")

if(NOT PACKAGE_HUB)
    TK_make_package(${TARGET_NAME} ${PROJECT_VERSION} ${PROJECT_DESCRIPTION})
endif()

find_package(Boost REQUIRED COMPONENTS system thread)
find_package(PkgConfig REQUIRED)
pkg_check_modules(TK_COMMON REQUIRED TK_common)
find_package(Eigen3 REQUIRED)
find_package(absl REQUIRED)
#pkg_check_modules(glog REQUIRED)

if(JIAN)
  set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -s")
  set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -s")
  pkg_check_modules(JIAN REQUIRED jian>=1.0.16)
  add_definitions(-DENABLE_JIAN)
  set(LOG_TAG "jian")
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

file(GLOB_RECURSE sources ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cc)
file(GLOB_RECURSE headers ${CMAKE_CURRENT_SOURCE_DIR}/src/*.h)

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/src)

include_directories(
  ${TK_COMMON_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
  )

link_directories(
  ${TK_COMMON_LIBRARY_DIRS}
  )

add_library(${TARGET_NAME} ${headers} ${sources} src/evaluator/KalmanFilter.cc src/evaluator/KalmanFilter.h)

if (USE_TEST AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/test)
  add_subdirectory(test)
endif()

target_compile_options(${TARGET_NAME} PUBLIC -fPIC)

# target_include_directories(${TARGET_NAME} PUBLIC
#   ${TK_COMMON_INCLUDE_DIRS}
#   ${Boost_INCLUDE_DIRS}
#   )

# target_link_directories(${TARGET_NAME} PUBLIC
#   ${TK_COMMON_LIBRARY_DIRS}
#   )

target_link_libraries(${TARGET_NAME}
  ${TK_COMMON_LIBRARIES}
  absl::str_format
  absl::strings
  absl::flat_hash_map
  absl::time
  #glog
  )
target_include_directories(${TARGET_NAME} PUBLIC
        ${EIGEN3_INCLUDE_DIRS}
  )

set_property(TARGET ${TARGET_NAME} PROPERTY POSITION_INDEPENDENT_CODE 1)

install(TARGETS ${TARGET_NAME}
  EXPORT ${TARGET_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  )

install(DIRECTORY src/
  DESTINATION include/TK/prediction
  FILES_MATCHING
  PATTERN "*.hpp"
  PATTERN "*.h"
  )

set_target_properties(${TARGET_NAME} PROPERTIES
  VERSION "${PROJECT_VERSION}"
  SOVERSION "${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}"
  PROJECT_LABEL ${TARGET_NAME}
  DEBUG_POSTFIX "${CMAKE_DEBUG_POSTFIX}"
  )

configure_file(cmake/config.cmake.in  "${PROJECT_BINARY_DIR}/${TARGET_NAME}-config-install.cmake" @ONLY)
configure_file(cmake/version.cmake.in "${PROJECT_BINARY_DIR}/${TARGET_NAME}-config-version.cmake" @ONLY)

install (
  FILES "${PROJECT_BINARY_DIR}/${TARGET_NAME}-config-install.cmake"
  RENAME ${TARGET_NAME}-config.cmake
  DESTINATION ${CMAKE_INSTALL_DATADIR}/cmake/${TARGET_NAME}
  )
install (
  FILES "${PROJECT_BINARY_DIR}/${TARGET_NAME}-config-version.cmake"
  DESTINATION ${CMAKE_INSTALL_DATADIR}/cmake/${TARGET_NAME}
  )
install (
  EXPORT ${TARGET_NAME}
  NAMESPACE ${TARGET_NAME}::
  DESTINATION ${CMAKE_INSTALL_DATADIR}/cmake/${TARGET_NAME}
  )
install (
  EXPORT ${TARGET_NAME}
  FILE ${TARGET_NAME}-nonamespace-targets.cmake
  DESTINATION ${CMAKE_INSTALL_DATADIR}/cmake/${TARGET_NAME}
  )

configure_file(cmake/package.pc.in ${TARGET_NAME}.pc @ONLY)

install(
  FILES "${PROJECT_BINARY_DIR}/${TARGET_NAME}.pc"
  DESTINATION "${CMAKE_INSTALL_DATADIR}/pkgconfig"
  )

# tadp
if (TARGET_SYSTEM_PROCESSOR)
include(tadp.cmake)
endif()
