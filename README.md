# acorn_racer_template

Reference starter package for the Osnabotics navigation hackathon. It contains
a very small, easy-to-read Python example that drives the ACORN robot through
the race track using forward-looking freespace from the 3D lidar.

See the workspace root `README.md` for the complete competition rules,
allowed interfaces, parameter ranges, scoring, and submission checklist.

## Use it as a team package

Copy this folder and rename the package:

```bash
cp -r src/acorn_racer_template src/acorn_racer_<team_name>
```

Update the package name in:

- `package.xml`
- `CMakeLists.txt` (or `setup.py`)
- `launch/racer.launch.py` (`package="acorn_racer_<team_name>"`)

Declare any dependencies you add in `package.xml`. Keep `launch/racer.launch.py`
as the standard entrypoint — the evaluation launch includes it when run with
`racer_package:=acorn_racer_<team_name>`.

Build and test locally:

```bash
colcon build --symlink-install --packages-select acorn_racer_<team_name>
source install/setup.bash
ros2 launch acorn_maize_racer_gazebo acorn_race_eval.launch.py \
  racer_package:=acorn_racer_<team_name>
```

## How the reference freespace example works

1. Subscribe to `/ouster/points`.
2. Rotate the tilted lidar points into the level robot frame and ignore points
   at ground height.
3. Split the forward view into **left**, **center**, and **right** sectors and
   find the nearest obstacle in each sector.
4. Publish `/cmd_vel`: stay centered between left and right obstacles, slow
   down for an obstacle ahead, and turn toward the more open side when blocked.

The whole controller is in `scripts/freespace_racer.py`.

The reference racer starts 5 seconds after launch (`start_delay:=5.0`), timing
starts on the first `/cmd_vel`, the default simulated time limit is 180 seconds
(`time_limit:=180.0`), and the JSON report is written to
`/tmp/acorn_race_evaluation.json` (`report_file:=...`). When the report is
written, the launch exits and shuts down the racer, ROS nodes, and Gazebo.
