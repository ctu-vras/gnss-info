# SPDX-License-Identifier: BSD-3-Clause
# SPDX-FileCopyrightText: Czech Technical University in Prague

cmake_minimum_required(VERSION 3.10.2)
project(gnss_info)

# This is crucial for working around an ABI bug in gnsstk 14.2-14.3. Libraries that use it cannot use C++17!
set(CMAKE_CXX_STANDARD 14)

#catkin_lint: ignore_once literal_project_name
find_package(catkin REQUIRED COMPONENTS
  angles
  cras_cpp_common
  geographic_msgs
  gnss_info_msgs
  gnsstk_ros
  roscpp
)

find_package(CURL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(GNSSTK REQUIRED)
find_package(jsoncpp REQUIRED)
find_package(YAML-CPP REQUIRED)

# Work around not having https://github.com/SGL-UT/gnsstk/commit/29f5a76f481faa58b7c8d1749da08f59883b4a13
if(GNSSTK_VERSION VERSION_GREATER_EQUAL 14.2.0 AND GNSSTK_VERSION VERSION_LESS 14.4.0)
  message("GNSSTK is in version with ABI bug, checking that you do not build against C++17")
  if(CMAKE_CXX_VERSION GREATER_EQUAL 17)
    message(FATAL_ERROR "")
  endif()
endif()

#catkin_lint: ignore_once literal_project_name
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES orbital_data satellite_metadata
  CATKIN_DEPENDS geographic_msgs gnss_info_msgs roscpp
)

include_directories(include ${catkin_INCLUDE_DIRS} ${CURL_INCLUDE_DIRS} ${YAML_CPP_INCLUDE_DIRS})

add_library(${PROJECT_NAME}_common src/cache.cpp src/cache_index.cpp)
add_dependencies(${PROJECT_NAME}_common ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME}_common PUBLIC ${catkin_LIBRARIES} PRIVATE ${CURL_LIBRARIES} stdc++fs)

add_library(satellite_metadata src/igs_satellite_metadata.cpp)
add_dependencies(satellite_metadata ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(satellite_metadata PUBLIC ${catkin_LIBRARIES} PRIVATE ${PROJECT_NAME}_common gnsstk ${YAML_CPP_LIBRARIES} stdc++fs)
if (CXX_FILESYSTEM_TYPE STREQUAL "Boost")
  target_compile_definitions(satellite_metadata PRIVATE -DCXX_FILESYSTEM_IS_BOOST=1)
endif()

add_library(orbital_data
    src/ethz_satdb_datasource.cpp src/nav_library_orbital_data_provider.cpp src/orbital_data_manager.cpp src/tle.c
    src/tle_nav_data_factory.cpp src/vras_satdb_datasource.cpp)
add_dependencies(orbital_data ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(orbital_data
    PUBLIC ${catkin_LIBRARIES}
    PRIVATE Eigen3::Eigen ${PROJECT_NAME}_common gnsstk jsoncpp_lib stdc++fs)

add_executable(publish_all_satellites nodes/publish_all_satellites.cpp)
target_link_libraries(publish_all_satellites satellite_metadata)

add_executable(publish_sky_view nodes/publish_sky_view.cpp)
target_link_libraries(publish_sky_view orbital_data)

install(TARGETS publish_all_satellites publish_sky_view
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS ${PROJECT_NAME}_common orbital_data satellite_metadata
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

catkin_install_python(PROGRAMS
  nodes/sky_plot
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)

install(DIRECTORY data/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/data)

if (CATKIN_ENABLE_TESTING)
  find_package(roslint REQUIRED)

  roslint_custom(catkin_lint "-W2" .)

  # Roslint C++ - checks formatting and some other rules for C++ files
  file(GLOB_RECURSE ROSLINT_SRC src/*.cpp include/${PROJECT_NAME}/*.h nodes/*.cpp test/*.cpp)

  set(ROSLINT_CPP_OPTS "--extensions=h,hpp,hh,c,cpp,cc;--linelength=120;--filter=\
    -build/header_guard,-readability/namespace,-whitespace/braces,-runtime/references,\
    -build/c++11,-readability/nolint,-readability/todo,-legal/copyright,-build/namespaces")
  roslint_cpp(${ROSLINT_SRC})

  # Run roslint on Python sources
  file(GLOB_RECURSE python_files nodes/sky_plot)
  roslint_python("${python_files}")

  roslint_add_test()

  catkin_add_gtest(test_igs_satellite_metadata test/test_igs_satellite_metadata.cpp)
  target_link_libraries(test_igs_satellite_metadata satellite_metadata ${catkin_LIBRARIES})
  target_compile_definitions(test_igs_satellite_metadata PRIVATE TEST_CACHE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/")

  catkin_add_gtest(test_ethz_satdb test/test_ethz_satdb.cpp)
  target_link_libraries(test_ethz_satdb orbital_data satellite_metadata ${catkin_LIBRARIES} gnsstk)
  target_compile_definitions(test_ethz_satdb PRIVATE TEST_CACHE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/")

  catkin_add_gtest(test_vras_satdb test/test_vras_satdb.cpp)
  target_link_libraries(test_vras_satdb orbital_data satellite_metadata ${catkin_LIBRARIES} gnsstk)
  target_compile_definitions(test_vras_satdb PRIVATE TEST_CACHE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/")
endif()
