# SPDX-License-Identifier: BSD-3-Clause
# SPDX-FileCopyrightText: Czech Technical University in Prague

cmake_minimum_required(VERSION 3.10.2)
project(gnss_info)

set(CMAKE_CXX_STANDARD 17)

#catkin_lint: ignore_once literal_project_name
find_package(catkin REQUIRED COMPONENTS
  angles
  cras_cpp_common
  geographic_msgs
  gnss_info_msgs
  gnsstk_ros
  roscpp
  gazebo_ros
  geometry_msgs
)

find_package(CURL REQUIRED)
find_package(Eigen3 REQUIRED)
# Provided by cras_cpp_common, produces std::filesystem target using the newest possible implementation
find_package(Filesystem REQUIRED COMPONENTS Final Experimental Boost)
find_package(GNSSTK REQUIRED)
find_package(jsoncpp REQUIRED)
find_package(YAML-CPP REQUIRED)
find_package(gazebo REQUIRED)
find_package(ZLIB REQUIRED)

#catkin_lint: ignore_once literal_project_name
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES orbital_data satellite_metadata
  CATKIN_DEPENDS geographic_msgs gnss_info_msgs roscpp gazebo_ros
)

include_directories(${GNSSTK_INCLUDE_DIRS})
include_directories(include ${catkin_INCLUDE_DIRS} ${CURL_INCLUDE_DIRS} ${YAML_CPP_INCLUDE_DIRS})

add_library(${PROJECT_NAME}_common src/cache.cpp src/cache_index.cpp src/DateTime.cpp src/RinexDownloader.cpp)
add_dependencies(${PROJECT_NAME}_common ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME}_common PUBLIC ${catkin_LIBRARIES} PRIVATE ${CURL_LIBRARIES} ${ZLIB_LIBRARIES} std::filesystem)

add_library(satellite_metadata src/igs_satellite_metadata.cpp)
add_dependencies(satellite_metadata ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(satellite_metadata PUBLIC ${catkin_LIBRARIES} PRIVATE ${PROJECT_NAME}_common gnsstk std::filesystem ${YAML_CPP_LIBRARIES})
if (CXX_FILESYSTEM_TYPE STREQUAL "Boost")
  target_compile_definitions(satellite_metadata PRIVATE -DCXX_FILESYSTEM_IS_BOOST=1)
endif()

add_library(orbital_data src/ethz_satdb_datasource.cpp src/nav_library_orbital_data_provider.cpp src/orbital_data_manager.cpp src/tle.c)
add_dependencies(orbital_data ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(orbital_data PUBLIC ${catkin_LIBRARIES} PRIVATE Eigen3::Eigen ${PROJECT_NAME}_common gnsstk jsoncpp_lib std::filesystem)

add_executable(publish_all_satellites nodes/publish_all_satellites.cpp)
target_link_libraries(publish_all_satellites satellite_metadata)

add_executable(publish_sky_view nodes/publish_sky_view.cpp)
target_link_libraries(publish_sky_view orbital_data)

# truhlvac pridavky ----------------

add_executable(gnss_receiver_simulator nodes/simulate_gnss_receiver.cpp)
target_link_libraries(gnss_receiver_simulator gnsstk ${catkin_LIBRARIES} ${PROJECT_NAME}_common)

add_executable(position_comparator simulation/positionComparisons.cpp)
target_link_libraries(position_comparator gnsstk ${catkin_LIBRARIES} ${PROJECT_NAME}_common)

get_target_property(LIBA_INCLUDES gnsstk INCLUDE_DIRECTORIES)
message(WARNING "TEST ${LIBA_INCLUDES}")

# Find ROS
find_package(roscpp REQUIRED)
find_package(std_msgs REQUIRED)
include_directories(${roscpp_INCLUDE_DIRS})
include_directories(${std_msgs_INCLUDE_DIRS})

# Find Gazebo
find_package(gazebo REQUIRED)
include_directories(${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${GAZEBO_CXX_FLAGS} -O0")

set(CMAKE_CXX_STANDARD 11)

# Build our plugin
add_library(world_ray_controller SHARED simulation/world_ray_controller.cc)
target_link_libraries(world_ray_controller ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES} ${PROJECT_NAME}_common gnsstk)

# ----------------------------------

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
  target_link_libraries(test_ethz_satdb orbital_data satellite_metadata ${catkin_LIBRARIES})
  target_compile_definitions(test_ethz_satdb PRIVATE TEST_CACHE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/")
endif()
