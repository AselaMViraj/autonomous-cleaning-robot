# explore_lite (modified)

Frontier exploration from [robo-friends/m-explore-ros2](https://github.com/robo-friends/m-explore-ros2)
(BSD 3-Clause, see `LICENSE`). Only the `explore` package is included. Changes for this project:

- **Goal hysteresis:** the original compared the previous goal with each frontier's centroid while
  goals are sent to the frontier's middle point, so it never matched and the robot switched goals
  every planning cycle. Goals are now matched by distance (1 m) and kept unless another frontier is
  1.5x cheaper.
- An initial in-place spin to seed the map, and a `/explore/resume` service.
