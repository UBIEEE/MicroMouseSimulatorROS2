# MicroMouse ROS 2 Simulator 

A simple MicroMouse simulator, controlled over ROS 2. It drives a differential drive robot through a maze at the velocities you command and simulates its sensors: IR distance sensors, wheel encoders, an IMU, buttons, a battery and a buzzer. A GUI shows the robot in the maze and its sensor readings, and lets you edit the maze.

![The simulator's GUI: a robot drives through a 16x16 maze with its IR emitters on, while its sensor readings update](docs/demo.gif)

> [!NOTE]
> This is fundamentally a different type of simulator than the likes of [mackorone/mms](https://github.com/mackorone/mms). mms simulates the maze at the level of cells, whereas this simulator simulates the robot at the level of its hardware.
> 
> - Use __mms__ when you're working on the maze-solving algorithm itself (flood fill, DFS, BFS, etc.).
> - Use __this simulator__ when you're working on everything between the sensors and the solver: wall detection, odometry, motion control, etc. This simulator is meant to provide a somewhat realistic simulated environment to run your robot code in.

The simulator is a plain CMake project rather than a ROS package, so it doesn't need colcon or a workspace. It only
uses standard ROS message types, so any ROS 2 node can talk to it.

- Robots are described by a YAML configuration file: their outline, wheels, encoders, IR sensors and buttons.
- Mazes use the text format of [micromouseonline/mazefiles](https://github.com/micromouseonline/mazefiles)
- The robot moves kinematically: it follows `cmd_vel` exactly, with no motor model. Walls stop it.
- Optionally, its hardware can have [realistic errors](#hardware-errors): sensor noise and bias, mismatched wheels, and wheel slip.

## Building

You need:

- ROS 2 (tested with ROS 2 Lyrical).
- CMake, Ninja, pkg-config
- A C++23 compiler, such as GCC 13 or Clang 17 or newer.
- OpenGL. On Linux, GLFW and the file dialogs also need X11, Wayland and D-Bus development packages.

### Ubuntu

Set up the ROS 2 apt repository by following the
[ROS 2 installation guide](https://docs.ros.org/en/lyrical/Get-Started/Installation/Ubuntu-Install-Debs.html), then:

```sh
sudo apt install ros-lyrical-ros-base \
    build-essential cmake ninja-build git pkg-config \
    libgl-dev libwayland-dev libxkbcommon-dev xorg-dev libdbus-1-dev
source /opt/ros/lyrical/setup.bash
```

### macOS

To install ROS 2 on macOS, use [RoboStack](https://robostack.github.io/index.html), as conda packages. Install conda (for
example Miniforge) as its [getting started guide](https://robostack.github.io/conda.html) describes, then:

```sh
xcode-select --install   # The macOS SDK, if you don't have Xcode or its command line tools yet
conda create -n ros_env -c conda-forge -c robostack-lyrical ros-lyrical-ros-base
conda activate ros_env
conda install -c conda-forge compilers cmake ninja pkg-config
```

Build in that environment, so that CMake finds ROS and uses its compiler.

### Compiling

Third-party libraries are downloaded by CMake when you configure (with `FetchContent`), at fixed versions, and are built with the simulator: Dear ImGui, GLFW, yaml-cpp, nativefiledialog-extended, [cppoptionparser](https://github.com/petelilley/cppoptionparser) and GoogleTest. 

Then, with ROS 2 sourced (or its conda environment active):

```sh
cmake --preset release
cmake --build --preset release
ctest --preset release   # Optional: run the tests
```

The executable is `./build/release/micromouse_simulator`. Use the `debug` preset for a debug build.

### Installing

Optionally, install the simulator, for example to `~/.local`:

```sh
cmake --install build/release --prefix ~/.local
```

This installs the executable to `~/.local/bin` (add it to your `PATH` if it isn't already there), and the example configuration to `~/.local/share/micromouse_simulator/example.yaml`.

The installed executable still uses the ROS 2 libraries it was built with, so run it with ROS 2 sourced (or its conda environment active), and rebuild and reinstall it if you upgrade or move ROS 2.

## Running

```sh
micromouse_simulator [--config robot.yaml] [--maze maze.txt] [--headless] [--ros-args ...]
```

| Option                | Description                                                     |
| --------------------- | --------------------------------------------------------------- |
| `-c, --config <path>` | Configuration file, see [config/example.yaml](config/example.yaml). Without one, the defaults are used. |
| `-m, --maze <path>`   | Maze file to load, instead of the configuration's `maze_file`.  |
| `--headless`          | Run without the GUI.                                            |
| `--realistic`         | Simulate [hardware errors](#hardware-errors), as if the configuration's `errors.enabled` was on. |
| `-h, --help`          | Show the options.                                               |

Values can also be given as `--maze=<path>`.

The ROS node is named `micromouse_simulator`, and its topic names are relative. Standard ROS arguments work, for example to
put the topics in a namespace: `micromouse_simulator --ros-args -r __ns:=/mouse`.

The simulation runs in real time, in steps of 1 ms. Stop it with Ctrl+C, or by closing the window.

## Topics

Units are SI (meters, radians, seconds). The robot frame follows ROS conventions ([REP 103](https://www.ros.org/reps/rep-0103.html)):
+X is forward, +Y is to the left and angles are counter-clockwise.

### Inputs (subscribed)

| Topic                    | Type                     | Description |
| ------------------------ | ------------------------ | ----------- |
| `cmd_vel`                | `geometry_msgs/Twist`    | Robot velocity: `linear.x` (m/s) and `angular.z` (rad/s). Kept until the next message, unless `simulation.cmd_vel_timeout` is set. |
| `ir/<sensor>/emitter`    | `std_msgs/Bool`          | Turns the sensor's IR emitter on or off. All emitters start off, and readings are 0 while it's off (or only ambient light, with [hardware errors](#hardware-errors)). |
| `buzzer`                 | `std_msgs/Float32`       | Buzzer frequency in Hz, 0 for off. It's only shown in the GUI, not played. |
| `set_battery_voltage`    | `std_msgs/Float32`       | Battery voltage in V. Also settable from the GUI. |
| `reset`                  | `std_msgs/Empty`         | Moves the robot back to the start and stops it. |
| `set_pose`               | `geometry_msgs/Pose`     | Moves the robot to a pose in the maze frame (only the position's X/Y and the orientation's yaw are used) and stops it. |
| `load_maze`              | `std_msgs/String`        | Path of a maze file to load. The robot moves to the start. |
| `save_maze`              | `std_msgs/String`        | Path to save the current maze to. |
| `load_config`            | `std_msgs/String`        | Path of a configuration file to load. |

### Outputs (published)

All of these are published at `simulation.publish_rate` (200 Hz by default).

| Topic                    | Type                        | Description |
| ------------------------ | --------------------------- | ----------- |
| `ir/<sensor>/reading`    | `std_msgs/Float32`          | Reflected IR intensity, from 0 to 1. |
| `encoders/left`, `encoders/right` | `std_msgs/Int64`   | Total encoder ticks, counting up when the wheel moves forward. |
| `imu`                    | `sensor_msgs/Imu`           | Yaw rate in `angular_velocity.z`, and acceleration in `linear_acceleration` (including gravity on Z). There is no orientation, so `orientation_covariance[0]` is -1. Frame `base_link`. |
| `buttons/<button>`       | `std_msgs/Bool`             | Whether the button is pressed. Buttons are pressed in the GUI. |
| `battery/voltage`        | `std_msgs/Float32`          | Battery voltage in V. |
| `ground_truth/pose`      | `geometry_msgs/PoseStamped` | The robot's true pose, in the `maze` frame. |
| `ground_truth/colliding` | `std_msgs/Bool`             | Whether a wall is blocking the robot. |

Besides pressing the robot's buttons, you can click "Wave hand" in the GUI's Readings page to hold a hand in front of the IR sensors that face forward (within 45 degrees of straight ahead), for example to signal the robot to start.

The maze frame's origin is the center of the maze's south-west (bottom left) corner post, +X is east and +Y is north.

### Examples

```sh
# Turn on an emitter and read its sensor
ros2 topic pub --once /ir/front_left/emitter std_msgs/msg/Bool "{data: true}"
ros2 topic echo /ir/front_left/reading

# Drive forward at 0.2 m/s while turning left
ros2 topic pub -r 50 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.5}}"

# Put the robot in the middle of cell (1, 1), facing north (90 degrees)
ros2 topic pub --once /set_pose geometry_msgs/msg/Pose "{position: {x: 0.27, y: 0.27}, orientation: {z: 0.7071, w: 0.7071}}"

ros2 topic pub --once /load_maze std_msgs/msg/String "{data: /path/to/maze.txt}"
```

## Configuration

The configuration file describes the robot, the maze's dimensions and some simulation settings. Every setting is optional, so a file only needs the ones that differ from the defaults. [config/example.yaml](config/example.yaml) lists them all, with their default values and descriptions.

In the file, lengths are in millimeters and angles in degrees. Points on the robot are relative to its center of rotation (the middle of its axle), with +X forward and +Y to the left.

- `maze_file`: a maze to load, relative to the configuration file.
- `maze`: the cell width and wall thickness. Use 90 and 6 for half-size mazes.
- `robot`: the outline used for collisions and drawing, the wheels and encoders, the battery voltage, the button names,
  and the IR sensors: each one's name, position and direction, and how they respond.
- `simulation`: the publish rate, whether walls stop the robot, and a `cmd_vel` timeout.
- `errors`: [hardware errors](#hardware-errors).

Sensor and button names become topic names, so they can only contain letters, digits and underscores, and must start with a letter.

Loading a configuration (at startup, with `load_config`, or from the GUI's File menu) turns the IR emitters off, releases the buttons, resets the battery voltage and hardware errors, and moves the robot to the start. If it has a `maze_file`, that maze is loaded too, otherwise the current maze is kept.

### Hardware errors

By default the robot is ideal: its sensors are exact and it moves exactly as commanded. To see how your code copes with a more realistic robot, turn on hardware errors in any of these ways:

- Run with `--realistic`.
- Set `errors.enabled: true` in the configuration file.
- In the GUI, open Pages > Errors, and check "Simulate hardware errors". You can also change each error there while the simulator runs. Changes made there aren't saved to the configuration file.

| Error | Effect |
| ----- | ------ |
| IMU bias and noise | Added to each axis of the gyro and accelerometer. |
| Gyro scale | The gyro measures slightly more or less than the robot turns. |
| Wheel diameters | The robot moves further or less than its encoders say, and curves if its wheels differ. |
| Track width | The robot turns less than its encoders say, because its tires scrub. |
| Wheel slip | The wheels turn faster than the robot moves when it accelerates, and slower when it brakes. |
| IR gain, ambient light and noise | IR sensors differ from each other, and their readings are noisy and never quite 0. |

The default values are guesses at what's typical for a real robot, so turning errors on is enough to get started. [config/example.yaml](config/example.yaml) describes them all, and any that you leave out of your `errors` section keep those values. The `ground_truth` topics are always exact.

## Mazes

Mazes are text files like this one, with `o` for posts, `---` and `|` for walls, `S` for the start cell and `G` for goal cells:

```
o---o---o---o---o---o
|       |       | G |
o   o   o   o   o   o
|   |       |   |   |
o   o---o   o---o   o
|   |           |   |
o   o   o---o---o   o
|   |       |       |
o   o   o   o   o   o
| S |   |       |   |
o---o---o---o---o---o
```

The [mazefiles](https://github.com/micromouseonline/mazefiles) repository has hundreds of real contest mazes.
