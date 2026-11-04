# SPDX-License-Identifier: BSD-3-Clause
# SPDX-FileCopyrightText: Czech Technical University in Prague

cmake_minimum_required(VERSION 3.10.2)
project(gnsstk_ros)

# This is crucial for working around an ABI bug in gnsstk 14.2-14.3. Libraries that use it cannot use C++17!
set(CMAKE_CXX_STANDARD 14)

find_package(catkin REQUIRED COMPONENTS
  cras_cpp_common
  geographic_msgs
  geometry_msgs
  gnss_info_msgs
  roscpp
)

find_package(GNSSTK REQUIRED)

# Work around not having https://github.com/SGL-UT/gnsstk/commit/29f5a76f481faa58b7c8d1749da08f59883b4a13
if(GNSSTK_VERSION VERSION_GREATER_EQUAL 14.2.0 AND GNSSTK_VERSION VERSION_LESS 14.4.0)
  message("GNSSTK is in version with ABI bug, checking that you do not build against C++17")
  if(CMAKE_CXX_VERSION GREATER_EQUAL 17)
    message(FATAL_ERROR "")
  endif()
endif()

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS geographic_msgs geometry_msgs gnss_info_msgs roscpp
)

include_directories(include ${catkin_INCLUDE_DIRS})

add_library(${PROJECT_NAME} src/constellations.cpp src/position.cpp src/time.cpp)
target_link_libraries(${PROJECT_NAME} PUBLIC ${catkin_LIBRARIES} PRIVATE gnsstk)
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)

if (CATKIN_ENABLE_TESTING)
  find_package(roslint REQUIRED)

  roslint_custom(catkin_lint "-W2" .)

  # Roslint C++ - checks formatting and some other rules for C++ files
  file(GLOB_RECURSE ROSLINT_SRC src/*.cpp include/${PROJECT_NAME}/*.h)

  set(ROSLINT_CPP_OPTS "--extensions=h,hpp,hh,c,cpp,cc;--linelength=120;--filter=\
    -build/header_guard,-readability/namespace,-whitespace/braces,-runtime/references,\
    -build/c++11,-readability/nolint,-readability/todo,-legal/copyright,-build/namespaces")
  roslint_cpp(${ROSLINT_SRC})

  roslint_add_test()
endif()
