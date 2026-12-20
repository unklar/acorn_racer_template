# acorn_racer_template

A very small, easy-to-read Python example that drives the ACORN robot through
the default `acorn_maize_racer_gazebo` race track using only forward-looking
freespace from the 3D lidar.

## How it works

1. Subscribe to `/ouster/points`.
2. Rotate the tilted lidar points into the level robot frame and ignore points
   at ground height.
3. Split the forward view into **left**, **center**, and **right** sectors and
   find the nearest obstacle in each sector.
4. Publish `/cmd_vel`: stay centered between the left and right obstacles, slow
   down for an obstacle ahead, and turn toward the more open side when blocked.

The whole controller is in `scripts/freespace_racer.py`.

## Run

Build the workspace first, then start the default race environment:

```bash
source /opt/ros/lyrical/setup.bash   # or jazzy / humble
source install/setup.bash
ros2 launch acorn_maize_racer_gazebo acorn_race_track.launch.py
```

In another terminal, start the template racer:

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch acorn_racer_template freespace_racer.launch.py
```

Stop it with `Ctrl+C`. The node publishes zero velocity before exiting.

## Evaluated race

To start the race simulation, the template racer, and the race evaluator
together:

```bash
ros2 launch acorn_maize_racer_gazebo acorn_race_eval.launch.py
```

The racer starts 5 seconds after launch (`start_delay:=5.0`), and evaluation
starts on the first `/cmd_vel`. The default time limit is 180 seconds
(`time_limit:=180.0`) and the JSON report is written to
`/tmp/acorn_race_evaluation.json` (`report_file:=...`). When the report is
written, the launch exits and shuts down the racer, ROS nodes, and Gazebo.
