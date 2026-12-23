# Third-party components

This repository is MIT licensed (see `LICENSE`), except for the parts below, which keep their
original licences.

| Path | Origin | Licence |
|---|---|---|
| `src/m-explore-ros2/explore` | [robo-friends/m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) (explore_lite), by Carlos Alvarez and contributors. **Modified here:** goal hysteresis fixed to match goals by distance, initial spin, resume service. | BSD 3-Clause, `src/m-explore-ros2/LICENSE` |
| `src/cleaning_robot_gazebo/models/aws_robomaker_*` | [AWS RoboMaker Small House World](https://github.com/aws-robotics/aws-robomaker-small-house-world) and [Small Warehouse World](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world) | MIT-0 |
| `src/cleaning_robot_gazebo/models/{cafe, cafe_table, cafe_counter, brown_table, cardboard_box, coke_can, ground_plane, sun, …}` | [OSRF gazebo_models](https://github.com/osrf/gazebo_models) / Gazebo Fuel, authors as listed in each `model.config` | as stated by the original authors |
| `src/cleaning_robot_gazebo/models/Apriltag36_11_00000` | [koide3/gazebo_apriltag](https://github.com/koide3/gazebo_apriltag), Kenji Koide | as stated by the original author |
| `cad/urdf/*` | Exported with the SolidWorks to URDF Exporter | generated files, MIT with the rest of the CAD |

The showcase apartment (`src/cleaning_robot_showcase/worlds/showcase_apartment.world`) is generated
by `tools/gen_showcase_world.py` in the showcase package and uses no third-party models.
