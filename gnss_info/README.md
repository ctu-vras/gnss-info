<!--
SPDX-License-Identifier: BSD-3-Clause
SPDX-FileCopyrightText: Czech Technical University in Prague
-->

# gnss_info

Information about GNSS satellites and their constellations.

## Provided C++ libraries

- `libsatellite_metadata.so / igs_satellite_metadata.h`: General information about satellites downloaded from IGS.
- `liborbital_data.so / orbital_data_manager.h`: Library that manages downloads of almanac/ephemeris data to support
  computing satellite orbits. It can also generate a sky view from given place and time.

## Nodes

### publish_all_satellites

An example node using `IGSSatelliteMetadata` to construct a list of all GNSS satellites that existed in a given 
time instant.

#### Published topics
- `satellites` (`gnss_info_msgs/SatellitesList`, latched): The list of satellites.

#### Parameters
- `~time` (float, defaults to ros::Time::now() ): The reference time for which satellites should be looked up.
- `~only_active` (bool, default true): Return only satellites active at the reference time.
- `~only_constellations` (list of string): If nonempty, limits the published satellites to only those belonging to
                                           the listed constellations.
- `~only_signals` (list of string): If nonempty, limits the published satellites to only those transmitting at least
                                    one of the listed signals.

### publish_sky_view

An example node using `OrbitalDataManager` with `EthzSatdbProvider` to get approximate locations of satellites.

#### Published topics
- `satellites_positions` (`gnss_info_msgs/SatellitesPositions`, latched): ECEF positions of all satellites from
  `satellites` topic for which orbital data are available.
- `sky_view` (`gnss_info_msgs/SkyView`, latched): Sky view of all satellites from `satellites` topic which are
  visible from the last position received on `position` topic.

#### Subscribed topics
- `satellites` (`gnss_info_msgs/SatellitesList`): The list of satellites.
- `position` (`geographic_msgs/GeoPoint`): Reference position for the sky view.

#### Parameters
- `~elevation_mask_deg` (float, default 5.0°): Minimum elevation of satellites to be considered in the sky view.
- `~refresh_rate` (double, default 0.1 Hz): Rate at which updates of the positions should be published and recomputed.

### sky_plot

A node turning `gnss_info_msgs/SkyView` into a plot of satellites.

#### Published topics
- `sky_plot` (`sensor_msgs/Image`): The sky plot.

#### Subscribed topics
- `satellites` (`gnss_info_msgs/SatellitesList`): The list of satellites.
- `sky_view` (`gnss_info_msgs/SkyView`): Sky view of some satellites.

#### Parameters
- `~plot_color` (str, default "white"): Background color of the plot. Anything that matplotlib reads (e.g. `#ABCDEF00`).
- `~show_legend` (bool, default `True`): Whether to show legend in the plot.
- `~show_labels` (bool, default `True`): Whether to show labels of the individual satellites.
- `~show_title` (bool, default `True`): Whether to show title with plot time and reference location.
- `~show_elevation_mask` (bool, default `True`): Whether to show a greyed-out area in masked parts of the plot.
- `~width` (int, default 840): Width of the plot in px.
- `~height` (int, default 720): Height of the plot in px.
- `~dpi` (float, default 120.0): DPI of the plot.
- `~only_constellations` (str or list[str], default ""): Either a comma-separated list or a list of string defining
                                                         which constellations to plot. If empty, everything is plotted.

### simulate_gnss_receiver

A node that downloads ephemerides from BKG data center and sends satellite positions to Gazebo plugin for visibility check.

#### Published topics
- `satellite_positions` (`gnss_info_msgs/SatellitesPositions`): All obtained satellite positions in ECEF coordinates.
- `satellites` (`gnss_info_msgs/SatellitesList`): The list of satellites.

#### Subscribed topics
- `visible_satellite_positions` (`gnss_info_msgs/SatellitesPositions`): Visible satellite positions from Gazebo in ECEF coordinates.
- `robot_position_ecef` (`geometry_msgs/Pose`): Virtual receiver position in ECEF coordinates.

#### Parameters
- `~time` (float, defaults to ros::Time::now() ): The start time of the simulation.
- `~only_signals` (list[str], defaults to std::unordered_set<std::string>() ): List of strings defining which signals to simulate.
  If empty, every signal is simulated. Supported signals:
  - "GPS" or "G" + "_" +: "L1", "L2", "L5", 
  - "GAL" or "E" + "_" +: "E1", "E5", "E5a", "E5b", "E6",
  - "QZS" or "J" + "_" +: "L1", "L2", "L5", "L6",
  - "BDS" or "C" + "_" +: "L1", "B1", "B2", "B2a", "B2b", "B3",
  - "IRN" or "I" + "_" +: "S", "L5"
- `~only_systems` (list[str], defaults to std::unordered_set<std::string>() ): List of strings defining which GNSS systems to simulate.
  If empty, every system is simulated. Supported systems:
  - "GPS" or "G" 
  - "GAL" or "E"
  - "QZS" or "J"
  - "BDS" or "C"
  - "IRN" or "I"

#### Launch `simulator.launch`
- `gnss_simulator`: This node
- `sky_view`: `sky_plot` node
- `rviz`: Visualization of the `sky_view`
- `gazebo`: Gazebo world with 3D model and `world_ray_controller` plugin for visibility check

### world_ray_controller

A Gazebo plugin with ROS node for visibility check on satellites from the simulator.

#### Published topics
- `visible_satellite_positions` (`gnss_info_msgs/SatellitesPositions`): Visible satellite positions in ECEF coordinates.
- `robot_position_ecef` (`geometry_msgs/Pose`): Virtual receiver position in ECEF coordinates.
- `sky_view` (`gnss_info_msgs/SkyView`): Sky view of some satellites.

#### Subscribed topics
- `satellite_positions` (`gnss_info_msgs/SatellitesPositions`): All obtained satellite positions from simulator in ECEF coordinates.

#### Parameters
- `~robot_position/x` (float, default 0.0): X coordinate of the simulated receiver in local frame of the Gazebo world.
- `~robot_position/y` (float, default 0.0): Y coordinate of the simulated receiver in local frame of the Gazebo world.
- `~robot_position/z` (float, default 0.7): Z coordinate of the simulated receiver in local frame of the Gazebo world. Value 0.7 corresponds to the real world placement of the antenna above ground.

## Possible improvements:

- Get GPS outages from https://www.navcen.uscg.gov/sites/default/files/gps/sof/current_sof.sof .
- Get Galileo outages from NAGUs
  - https://www.gsc-europa.eu/sites/default/files/sites/all/files/UNP_UNUFN.txt
  - https://www.gsc-europa.eu/system-status/user-notifications-archived
- Precise orbits from http://ftp.aiub.unibe.ch/CODE_MGEX/CODE/2023/ (ORB.SP3 files)
  - `gnsstk/core/lib/GNSSEph/EphemerisRange.hpp`
  - `gnsstk/core/lib/Geomatics/PreciseRange.cpp`
