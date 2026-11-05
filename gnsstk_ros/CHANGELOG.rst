^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package gnsstk_ros
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.1.0 (2026-11-05)
------------------
* fix: Worked around ABI bug in gnsstk 14.2 and 14.3
  It is not compatible with C++17, so the libraries had to be forced to build in C++14 mode.
* Contributors: Martin Pecka

1.0.2 (2024-02-27)
------------------
* Removed catkin_lint buildfarm hacks.
* Contributors: Martin Pecka

1.0.1 (2023-11-14)
------------------
* Add computation of ECEF position covariance.
* Refactor out gnsstk_ros package.
* Contributors: Martin Pecka
