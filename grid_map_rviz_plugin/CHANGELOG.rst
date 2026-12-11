^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package grid_map_rviz_plugin
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.5.1 (2026-12-11)
------------------

2.5.0 (2026-11-15)
------------------
* fix: build on ROS 2 Lyrical (`#551 <https://github.com/ANYbotics/grid_map/issues/551>`_)
* Contributors: Mete Fatih Cırıt

2.4.0 (2025-09-14)
------------------
* Remove map_msgs exported dependency (`#524 <https://github.com/ANYbotics/grid_map/issues/524>`_)
  * This is unused
* Contributors: Ryan

2.3.0 (2024-07-29)
------------------

2.2.0 (2024-07-23)
------------------
* Merge pull request `#443 <https://github.com/ANYbotics/grid_map/issues/443>`_ from Ryanf55/update-maintainers
  Add Ryan as maintainer, remove Steve
* Add Ryan as maintainer, remove Steve
* Merge pull request `#422 <https://github.com/ANYbotics/grid_map/issues/422>`_ from jtaveau/feature/deprecation_ogre_vector3_h
  update deprecated ogre header file
* update header file
* Contributors: JTaveau, Ryan, Ryan Friedman

2.1.0 (2022-11-08)
------------------

2.0.0 (2022-09-13)
------------------
* fix: mark Eigen library as SYSTEM
* fix: build error on jammy
* Initial ROS2 port
* Contributors: Maximilian Wulf, Steve Macenski

1.6.2 (2019-10-14)
------------------

1.6.1 (2019-02-27)
------------------
* Made FrameManager and MessageFilterDisplay ROS version dependent.
* Update to tf2 MessageFilters
* Updated host changes.
* Updated author e-mail address.
* Contributors: Marco Sütterlin, Peter Fankhauser, Péter Fankhauser

1.6.0 (2017-11-24)
------------------
* Added option to rviz plugin to hide color faces.
* Fixed bug for RViz plugin.
* Fixing cpp-check warnings and errors.
* Contributors: Péter Fankhauser

1.5.2 (2017-07-25)
------------------
* Fixes error in grid_map_rviz_plugin when rendering lines.
* Contributors: Peter Fankhauser

1.5.1 (2017-07-25)
------------------

1.5.0 (2017-07-18)
------------------
* Improved visualization to support triangles in all directions.
* Fixes transparency issue for grid maps in RViz. (`#68 <https://github.com/anybotics/grid_map/issues/68>`_).
* Fixed package XML tag.
* Contributors: Perry Franklin, Stefan Fabian, Peter Fankhauser

1.4.2 (2017-01-24)
------------------
* Cleanup thanks to message traits.
* Contributors: Peter Fankhauser

1.4.1 (2016-10-23)
------------------
* Added functionality to display color from grid map layer.
* Added better handling of basic layers in Grid Map RViz plugin.
* Added functionality to invert rainbow colors in RViz plugin.
* Contributors: Philipp Kruesi, Péter Fankhauser

1.4.0 (2016-08-22)
------------------
* Added new package grid_map_rviz_plugin to visualize grid map layers as 3d surfaces.
* Updated documentation.
* Contributors: Péter Fankhauser, Philipp Kruesi
