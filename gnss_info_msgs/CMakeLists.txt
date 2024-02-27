# SPDX-License-Identifier: BSD-3-Clause
# SPDX-FileCopyrightText: Czech Technical University in Prague

cmake_minimum_required(VERSION 3.10.2)
project(gnss_info_msgs)

find_package(catkin REQUIRED COMPONENTS
  geographic_msgs
  geometry_msgs
  message_generation
  std_msgs
)

add_message_files(FILES
  DOP.msg
  Enums.msg
  SatelliteInfo.msg
  SatelliteObservation.msg
  SatellitePosition.msg
  SatelliteSignal.msg
  SatelliteSkyPosition.msg
  SatellitesList.msg
  SatellitesObservations.msg
  SatellitesPositions.msg
  SignalObservation.msg
  SkyView.msg
)

generate_messages(DEPENDENCIES
  geographic_msgs
  geometry_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS geographic_msgs geometry_msgs message_runtime std_msgs
)

if (CATKIN_ENABLE_TESTING)
  find_package(roslint REQUIRED)

  roslint_custom(catkin_lint "-W2" .)
  roslint_add_test()
endif()
