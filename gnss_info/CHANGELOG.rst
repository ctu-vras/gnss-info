^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package gnss_info
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.1.0 (2026-11-05)
------------------
* fix: Fixed roslint.
* fix: Hardened TLE reading of malformed data.
* feat: Added VRAS satdb as an alternative source of orbit data.
* fix: Adapted IGS metadata to 2026 format.
* fix: Worked around ABI bug in gnsstk 14.2 and 14.3
  It is not compatible with C++17, so the libraries had to be forced to build in C++14 mode.
* Contributors: Martin Pecka

1.0.2 (2024-02-27)
------------------
* Removed catkin_lint buildfarm hacks.
* Do not overwrite test data.
* Fixed CMake compatibility.
* Contributors: Martin Pecka

1.0.1 (2023-11-14)
------------------
* Added support for plotting GPSFix messages.
* Added tests.
* Refactored out NavLibraryOrbitalDataProvider.
* Extracted CacheIndex class.
* Extracted cache validity checking.
* Switched to std::filesystem.
* Extracted common functionality.
* Add computation of ECEF position covariance.
* Refactor out gnsstk_ros package.
* Added sky view and sky plot publishers.
* Initial commit
* Contributors: Martin Pecka
