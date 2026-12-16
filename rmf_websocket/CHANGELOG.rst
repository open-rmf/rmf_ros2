^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rmf_websocket
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.15.1 (2026-12-11)
-------------------

2.15.0 (2026-11-13)
-------------------
* fix old cmake target for websocket and update other cmake vars (`#580 <https://github.com/open-rmf/rmf_ros2/issues/580>`_)
* Fix typos in docs, launch args, log messages and comments (`#568 <https://github.com/open-rmf/rmf_ros2/issues/568>`_)
  Co-authored-by: Mosiwon <Lots-ninety-nine@users.noreply.github.com>
* Contributors: Aaron Chong, Mosiwon

2.14.0 (2026-09-26)
-------------------
* Support both JSON schema validator target names (`#541 <https://github.com/open-rmf/rmf_ros2/issues/541>`_)
* Fix spelling: occured -> occurred in rmf_websocket exception logs (`#533 <https://github.com/open-rmf/rmf_ros2/issues/533>`_)
  Co-authored-by: Lots-ninety-nine <261080291+Lots-ninety-nine@users.noreply.github.com>
* Contributors: Wolf Vollprecht

2.13.0 (2026-06-15)
-------------------
* Migrate to ROS Lyrical (`#520 <https://github.com/open-rmf/rmf_ros2/issues/520>`_)
* Force C++-17 for rmf_websocket (`#517 <https://github.com/open-rmf/rmf_ros2/issues/517>`_)
* Resolve compilation warnings (`#514 <https://github.com/open-rmf/rmf_ros2/issues/514>`_)
  * resolve compilation warnings
  * more deprecated changes
  * differentiate deprecated
  * capture only one variable for cumulative delay
  * revert string literal
  ---------
* Contributors: Aaron Chong, Grey, Luca Della Vedova

2.12.0 (2026-02-23)
-------------------
* Added RCL logging for BroadcastServer (`#458 <https://github.com/open-rmf/rmf_ros2/issues/458>`_)
* Fix BroadcastServer shutdown errors (`#457 <https://github.com/open-rmf/rmf_ros2/issues/457>`_)
* Contributors: Saurabh Kamat

2.11.1 (2025-07-21)
-------------------

2.11.0 (2025-06-09)
-------------------

2.10.1 (2025-05-13)
-------------------

2.10.0 (2025-05-09)
-------------------
* Use unique name for exported targets and avoid exporting binary targets (`#396 <https://github.com/open-rmf/rmf_ros2/issues/396>`_)
* Contributors: Luca Della Vedova

2.9.0 (2024-11-27)
------------------

2.8.0 (2024-06-12)
------------------

2.7.1 (2024-06-11)
------------------

2.7.0 (2024-06-01)
------------------
* Fix race condition for ingesting/dispensing and disable uncrustify tests by default (`#362 <https://github.com/open-rmf/rmf_ros2/pull/362>`_)
* Fix deadlock in websocket server (`#342 <https://github.com/open-rmf/rmf_ros2/pull/342>`_)
* Lower debug level of some messages in rmf_websocket (`#340 <https://github.com/open-rmf/rmf_ros2/pull/340>`_)
* Refactors the socket broadcast client (`#329 <https://github.com/open-rmf/rmf_ros2/pull/329>`_)
* Contributors: Arjo Chakravarty, Grey, Luca Della Vedova, Yadunund

2.6.0 (2024-03-13)
------------------

2.5.0 (2023-12-22)
------------------

2.4.0 (2023-12-15)
------------------

2.3.2 (2023-08-28)
------------------

2.3.1 (2023-08-10)
------------------

2.3.0 (2023-06-08)
------------------

2.2.0 (2023-06-06)
------------------
* Switch to rst changelogs (`#276 <https://github.com/open-rmf/rmf_ros2/pull/276>`_)
* Contributors: Yadunund

2.1.5 (2023-05-20)
------------------

2.1.4 (2023-04-27)
------------------

2.1.3 (2023-04-26)
------------------

2.1.2 (2022-10-10)
------------------
* Add find_package for vendored project.
  The vendor package for nlohmann_json_schema_validator was previously
  exporting dependency info for that package, however that is not the
  recommended workflow for vendor packages which are ideally as
  transparent as possible.
* Contributors: Steven! Ragnarök

2.1.0 (2022-10-03)
------------------
* Initial release
