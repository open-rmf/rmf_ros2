^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rmf_task_ros2
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.15.1 (2026-12-11)
-------------------
* Keep timestamp task IDs unique within the same millisecond (`#578 <https://github.com/open-rmf/rmf_ros2/issues/578>`_)
* Contributors: Lim Jooyoung

2.15.0 (2026-11-13)
-------------------
* fix old cmake target for websocket and update other cmake vars (`#580 <https://github.com/open-rmf/rmf_ros2/issues/580>`_)
* bump cmake version (`#570 <https://github.com/open-rmf/rmf_ros2/issues/570>`_)
* Fix typos in docs, launch args, log messages and comments (`#568 <https://github.com/open-rmf/rmf_ros2/issues/568>`_)
  Co-authored-by: Mosiwon <Lots-ninety-nine@users.noreply.github.com>
* Contributors: Aaron Chong, Mosiwon

2.14.0 (2026-09-26)
-------------------
* Support both JSON schema validator target names (`#541 <https://github.com/open-rmf/rmf_ros2/issues/541>`_)
* Contributors: Wolf Vollprecht

2.13.0 (2026-06-15)
-------------------

2.12.0 (2026-02-23)
-------------------
* Removed /task_summaries publishers from rmf_fleet_adapter (`#487 <https://github.com/open-rmf/rmf_ros2/issues/487>`_)
* Fix indefinite growth of active_dispatch_states (`#468 <https://github.com/open-rmf/rmf_ros2/issues/468>`_)
* Contributors: cheriehu, kj

2.11.1 (2025-07-21)
-------------------
* Remove deprecated Pose2D message (`#450 <https://github.com/open-rmf/rmf_ros2/issues/450>`_)
* Allow creating Auctioneer with node interfaces to support lifecycle nodes (`#420 <https://github.com/open-rmf/rmf_ros2/issues/420>`_)
* Contributors: Aaron Chong, Luca Della Vedova

2.11.0 (2025-06-09)
-------------------

2.10.1 (2025-05-13)
-------------------

2.10.0 (2025-05-09)
-------------------
* Do not update assignments if bid notice is for a dry run (`#401 <https://github.com/open-rmf/rmf_ros2/issues/401>`_)
* Use unique name for exported targets and avoid exporting binary targets (`#396 <https://github.com/open-rmf/rmf_ros2/issues/396>`_)
* Contributors: Luca Della Vedova, yadunund

2.9.0 (2024-11-27)
------------------
* Publish fleet and task updates over ROS 2 if websocket is not provided (`#383 <https://github.com/open-rmf/rmf_ros2/issues/383>`_)
* Fix incorrect std rounding function used when generating timestamp strings for task ID (`#366 <https://github.com/open-rmf/rmf_ros2/issues/366>`_)
* Contributors: Aaron Chong

2.8.0 (2024-06-12)
------------------

2.7.1 (2024-06-11)
------------------

2.7.0 (2024-06-01)
------------------
* Fix race condition for ingesting/dispensing and disable uncrustify tests by default (`#362 <https://github.com/open-rmf/rmf_ros2/pull/362>`_)
* Dispatcher only use websockets when dispatch fails (`#355 <https://github.com/open-rmf/rmf_ros2/pull/355>`_)
* Contributors: Aaron Chong, Grey, Luca Della Vedova, Yadunund

2.6.0 (2024-03-13)
------------------
* Add Backward-ROS for improved logging in event of segfaults (`#327 <https://github.com/open-rmf/rmf_ros2/pull/327>`_)
* Explicitly specify all qos depth (`#323 <https://github.com/open-rmf/rmf_ros2/pull/323>`_)
* Adds an option to generate unique hex strings for new task ids, fix time stamp logic (`#319 <https://github.com/open-rmf/rmf_ros2/pull/319>`_)
* Contributors: Aaron Chong, Arjo Chakravarty, Teo Koon Peng

2.5.0 (2023-12-22)
------------------

2.4.0 (2023-12-15)
------------------

2.3.2 (2023-08-28)
------------------
* Improve linking time (`#297 <https://github.com/open-rmf/rmf_ros2/pull/297>`_)
* Contributors: Grey, Luca Della Vedova

2.3.1 (2023-08-10)
------------------
* Adding initiator and request time to booking (`#267 <https://github.com/open-rmf/rmf_ros2/pull/267>`_)
* Contributors: Aaron Chong

2.3.0 (2023-06-08)
------------------

2.2.0 (2023-06-06)
------------------
* Switch to rst changelogs (`#276 <https://github.com/open-rmf/rmf_ros2/pull/276>`_)
* Contributors: Yadunund

2.1.5 (2023-05-20)
------------------
* Reformat code to meet expectations of uncrustify-0.72.0: (`#274 <https://github.com/open-rmf/rmf_ros2/pull/274>`_)
* Contributors: Yadunund

2.1.4 (2023-04-27)
------------------

2.1.3 (2023-04-26)
------------------
* Link Threads to fix build errors on certain platforms: (`#204 <https://github.com/open-rmf/rmf_ros2/pull/204>`_)
* Contributors: decada-robotics, Grey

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
* Change default task auction evaluator to `QuickestFinishEvaluator`: (`#211 <https://github.com/open-rmf/rmf_ros2/pull/211>`_)
* ws broadcast client in dispatcher node (`#212 <https://github.com/open-rmf/rmf_ros2/pull/212>`_)
* create unique task_id with timestamp (`#223 <https://github.com/open-rmf/rmf_ros2/pull/223>`_)
* Changes for humble compatibility: (`#215 <https://github.com/open-rmf/rmf_ros2/pull/215>`_)

2.0.0 (2022-03-18)
------------------
No changes yet

1.5.0 (2022-02-14)
------------------
* Support flexible task definitions (`#168 <https://github.com/open-rmf/rmf_ros2/pull/168>`_)

1.3.0 (2021-01-13)
------------------
* Introduce dispatcher node to facilitate dispatching of tasks: (`#217 <https://github.com/osrf/rmf_core/pull/217>`_)
