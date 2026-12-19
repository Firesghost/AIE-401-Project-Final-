# S&A Autonomous Delivery Robot

A simulated warehouse delivery robot for ROS 2, Nav2 and Gazebo.

- **Sprint 1 – Robot and map in simulation:** warehouse world, custom robot with
  2D LiDAR and RGB camera, 5 cm occupancy map recovered from LiDAR scans.
- **Sprint 2 – Navigation between delivery points:** localization on the saved
  map, Nav2 path planning and LiDAR obstacle avoidance, and a `go_to` command
  that drives the robot to named delivery stations, one or several in a row.
- **Sprint 3 – Multiple deliveries, tests and video:** a delivery manager that
  runs several pickup → dropoff orders in order (first in, first out), accepts
  new orders while driving, reports every step, returns to the charging
  station when done, and a notifier that announces each finished delivery
  (terminal, desktop popup, CSV log). Unit tests, full simulation test runs
  (see [TESTING.md](TESTING.md)) and a demo video (`media/sprint3_demo.mp4`).

Tested on ROS 2 **Lyrical** (Ubuntu 26.04, Gazebo Jetty) and ROS 2 **Jazzy**
(Ubuntu 24.04, Gazebo Harmonic), including on a slow VMware virtual machine.

## 1. Install

Find your ROS version with `ls /opt/ros` (`lyrical` or `jazzy`) and use it
below in place of `<distro>`.

    source /opt/ros/<distro>/setup.bash
    sudo apt update
    sudo apt install ros-$ROS_DISTRO-navigation2 ros-$ROS_DISTRO-nav2-bringup \
      ros-$ROS_DISTRO-ros-gz ros-$ROS_DISTRO-slam-toolbox \
      ros-$ROS_DISTRO-teleop-twist-keyboard python3-colcon-common-extensions \
      libnotify-bin unzip

## 2. Build

Put this folder in `~/ros2_ws/src` (only one copy of it), then:

    cd ~/ros2_ws
    source /opt/ros/<distro>/setup.bash
    colcon build --symlink-install
    source install/setup.bash

To load ROS automatically in every new terminal (run once):

    echo "source /opt/ros/<distro>/setup.bash" >> ~/.bashrc
    echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc

## 3. Run Sprint 2: navigation between delivery points

**Terminal 1** – Gazebo (in the background), robot, map, Nav2 and RViz:

    ros2 launch autonomous_delivery_robot navigation.launch.py

Wait about 20–40 seconds until RViz opens and shows the warehouse map with the
robot on the charging station (bottom middle). The terminal prints
`Managed nodes are active` when Nav2 is ready. A few red
"Timed out waiting for transform" lines right at the start are normal.

**Terminal 2** – send the robot to stations:

    ros2 run autonomous_delivery_robot go_to --list
    ros2 run autonomous_delivery_robot go_to packing
    ros2 run autonomous_delivery_robot go_to packing dispatch returns receiving charging

The terminal counts down the distance and prints `Arrived at <station>`.
In RViz you can also click **Nav2 Goal** and then a point on the map.

| Station   | x     | y    | Facing     |
|-----------|-------|------|------------|
| receiving | -11.6 | -4.5 | west bench |
| packing   | -11.6 |  4.5 | west bench |
| dispatch  |  11.6 |  4.5 | east bench |
| returns   |  11.6 | -4.5 | east bench |
| charging  |   0.0 | -8.4 | north      |

Stations are in `config/stations.yaml` (map frame = Gazebo world frame).

Stop everything with **Ctrl+C** in terminal 1.

### Localization

| `localization:=` | How the robot knows where it is | Use when |
|---|---|---|
| `odom` (default) | Exact odometry from the simulator; map frame = odom frame | Always works, also on slow PCs and VMs |
| `amcl` | AMCL matches LiDAR scans against the saved map (green particle cloud in RViz) | Fast computer; shows real-robot localization |

    ros2 launch autonomous_delivery_robot navigation.launch.py localization:=amcl

Wheel odometry alone drifts about 0.5 m per 50 m in this simulation, so it is
not used for localization. With AMCL on a slow VM the LiDAR scans arrive too
late, the particle cloud spreads over the map and the robot gets lost — use
the default `odom` there.

### Options

    ros2 launch autonomous_delivery_robot navigation.launch.py headless:=false   # also open the Gazebo window
    ros2 launch autonomous_delivery_robot navigation.launch.py use_rviz:=false   # no RViz
    ros2 launch autonomous_delivery_robot navigation.launch.py nav2_delay:=15    # very slow machine

Gazebo runs without its window by default: the robot is watched in RViz, and
the Gazebo window is the heaviest part of the simulation (and shows only black
inside many virtual machines).

## 4. Run Sprint 3: multiple deliveries

**Terminal 1** – everything from Sprint 2 plus the delivery manager and notifier,
with three demo orders from `config/orders.yaml`:

    ros2 launch autonomous_delivery_robot delivery.launch.py demo:=true

When Nav2 is ready the manager prints `Delivery robot ready`, queues the demo
orders and starts driving. For each order the robot drives to the **pickup**
station, loads (3 s), drives to the **dropoff** station and unloads. The next
order starts right after; when the queue is empty the robot returns to
`charging`.

**Terminal 2** – add orders while it runs (they join the end of the queue):

    ros2 run autonomous_delivery_robot deliver returns dispatch "Spare battery"
    ros2 run autonomous_delivery_robot deliver --file my_orders.yaml
    ros2 run autonomous_delivery_robot deliver --status

Without `demo:=true` the robot waits on the charger until orders arrive.
Unknown stations are rejected (`Order rejected: unknown station ...`).

**What you see**

- Terminal 1: `[DELIVERED] Delivery #1 done: Parts crate delivered to packing in 71 s`
  and every other step, from the notifier.
- A desktop popup for every finished or failed delivery (Ubuntu `notify-send`).
- RViz: a **Deliveries** display with the stations (orange = pickup, green =
  dropoff of the current order), the current order and the latest message.
- `~/.ros/delivery_log.csv`: one line per event, with times and durations.

**Topics**

| Topic | Type | |
|---|---|---|
| `/delivery_requests` | `std_msgs/String` | new order: `"pickup dropoff item"` or JSON `{"pickup", "dropoff", "item"}` |
| `/delivery_notifications` | `std_msgs/String` | JSON event per step: `order_received`, `heading_to_pickup`, `loading`, `picked_up`, `heading_to_dropoff`, `unloading`, `delivered`, `failed`, `returning_home`, `all_done` … |
| `/delivery_status` | `std_msgs/String` | JSON queue summary (latched) |
| `/delivery_markers` | `visualization_msgs/MarkerArray` | RViz markers |

Launch options: `orders_file:=<yaml>`, `handling_time:=3.0`,
`return_home:=true`, plus all Sprint 2 options (`localization`, `headless`,
`use_rviz`, `nav2_delay`).

## Tests

    python3 -m pytest test/

23 unit tests, no ROS needed: delivery queue (order parsing, first-in
first-out, failures, live orders), demo order file, and map checks (every
station is free for the robot's footprint and reachable from the others).
Full simulation runs and their results are in [TESTING.md](TESTING.md).

## Other commands

Simulation only, drive with the keyboard:

    ros2 launch autonomous_delivery_robot sim.launch.py
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p speed:=0.3 -p turn:=0.6

Rebuild the map with slam_toolbox:

    ros2 launch autonomous_delivery_robot mapping.launch.py
    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p speed:=0.3 -p turn:=0.6
    ros2 run nav2_map_server map_saver_cli -f maps/my_new_map

## Troubleshooting

| Problem | Cause | Fix |
|---|---|---|
| `/opt/ros/jazzy/setup.bash: No such file` | A different ROS version is installed | `ls /opt/ros` and use that name |
| `colcon: command not found` | Build tool missing | `sudo apt install python3-colcon-common-extensions` |
| `Package 'autonomous_delivery_robot' not found` | Workspace not sourced | `source ~/ros2_ws/install/setup.bash` |
| `duplicate package` when building | Two copies of the project in `~/ros2_ws/src` | Keep only one |
| Low disk space warning | Downloaded packages and logs | `sudo apt clean` and `rm -rf ~/.ros/log/*` |
| Gazebo window is black | VM graphics cannot draw Gazebo's 3D view | Default is already headless; watch the robot in RViz |
| Map missing in RViz | RViz missed the map message | In Displays, untick and tick **Map** |
| Things act strangely after a crash or force-quit | Old processes still running | `pkill -f gz; pkill -f rviz2; pkill -f nav2; pkill -f ros2` and launch again |
| Robot lost, green AMCL dots spread over the map, robot swings left/right | `localization:=amcl` on a machine too slow for it | Use the default `localization:=odom` |
| Keyboard teleop does not move the robot | Commands are `TwistStamped` | Add `-p stamped:=true` |
| Nav2 stuck at `Waiting for service .../get_state` | ROS programs cannot find each other (leftovers of killed processes, or a network change) | Stop everything, `ros2 daemon stop`, `rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*`, and add `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` to `~/.bashrc` |
| No desktop popup | `notify-send` missing | `sudo apt install libnotify-bin` (terminal and CSV notifications work anyway) |

### Settings chosen for slow machines and VMs

- Nav2 servers run as separate processes (`use_composition: False`), so one
  slow part cannot hold up the controller.
- `default_server_timeout: 500` ms in the navigator (default 20 ms is too short
  for a VM).
- The collision monitor is off by default (`enabled: false`); late LiDAR data
  on a slow machine made it stop the robot. The planner and controller still
  avoid obstacles using the costmaps. Turn it on while running with
  `ros2 service call /collision_monitor/toggle nav2_msgs/srv/Toggle "{enable: true}"`.
- Physics at 250 Hz, camera 320×240 at 2 Hz (navigation does not use it),
  controller at 10 Hz, AMCL with 1000 particles / 60 beams.
- RViz starts after Nav2 so the map is already published.
- Localization from the simulator's exact odometry by default (see Localization).

## Layout

    launch/      sim, navigation (Sprint 2), delivery (Sprint 3) and mapping launch files
    config/      Nav2 params, stations, demo orders, ROS–Gazebo bridge, slam_toolbox params
    models/      delivery robot (SDF, used by Gazebo)
    urdf/        same robot for TF and RViz
    worlds/      logistics warehouse
    maps/        saved occupancy map
    autonomous_delivery_robot/
      go_to.py              drive to stations (Sprint 2)
      delivery_queue.py     orders and the FIFO queue (plain Python, unit-tested)
      delivery_manager.py   runs the orders with Nav2, publishes notifications
      delivery_notifier.py  terminal / desktop / CSV notifications
      deliver.py            command to send orders
    test/        unit tests (queue, orders, map and stations)
    media/       Sprint 3 demo video
    TESTING.md   test plan and results

## Robot

- Differential drive, wheels under `base_link`, front and rear casters.
- 2D LiDAR (`lidar_link`, 360 beams, 15 m), front camera (`camera_optical_frame`).
- Footprint 0.62 × 0.50 m, top speed 0.4 m/s.
- Velocity commands on `/cmd_vel` are `geometry_msgs/TwistStamped`.
- `/odom` and the `odom -> base_link` transform come from Gazebo's exact robot
  pose (OdometryPublisher); raw wheel odometry is on `/wheel_odom` inside Gazebo.
