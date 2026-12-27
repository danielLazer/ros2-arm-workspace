# Reference: running and changing the arm simulation

Quick commands for teammates. You don't need to know ROS2 to use these. Copy, paste, run.

Setup: Ubuntu 22.04, ROS2 Humble, Gazebo 11 (classic). The repo root is the ROS workspace.

---

## 1. First-time setup

```bash
# 1. Install what the sim needs
sudo apt update
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-xacro \
  ros-humble-joint-state-publisher-gui ros-humble-rviz2

# 2. Clone the repo AS the workspace (not into an existing src folder)
git clone https://github.com/danielLazer/ros2-arm-workspace ~/ros2_ws

# 3. Build and load it
cd ~/ros2_ws
colcon build
source install/setup.bash
```

Run `source ~/ros2_ws/install/setup.bash` in every new terminal, and again after every build.

On WSL, run these before launching Gazebo. The first fixes the "Ogre Framebuffer incomplete" error. The second stops Gazebo from stalling about 30 seconds at startup while it looks for a sound card, which makes the arm fail to spawn:

```bash
export LIBGL_ALWAYS_SOFTWARE=1
export ALSOFT_DRIVERS=null
```

Put both lines in `~/.bashrc` if you don't want to retype them.

---

## 2. Launch the simulation

```bash
ros2 launch rrr_arm gazebo.launch.py
```

Opens Gazebo with the arm and loads three controllers after about 5 seconds. To check they are running (in a second terminal, after sourcing):

```bash
ros2 control list_controllers
```

You should see `joint_state_broadcaster`, `arm_controller` and `gripper_controller`, all `active`.

To only look at the arm model (no physics):

```bash
ros2 launch rrr_arm rviz.launch.py
```

In RViz, set Fixed Frame to `world`, then add a RobotModel display using `/robot_description`.

---

## 3. Move the arm and gripper by hand

Joints and limits (radians):

| Joint | Range |
|---|---|
| `joint_1` (base) | -1.57 to 1.57 |
| `joint_2` (shoulder) | 0 to 1.57 |
| `joint_3` (elbow) | 0 to 2.09 |
| `joint_4` (wrist) | -1.57 to 1.57 |

Move the arm to a pose (reaches it in 2 seconds):

```bash
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [joint_1, joint_2, joint_3, joint_4], points: [{positions: [0.5, 0.5, 1.0, 0.0], time_from_start: {sec: 2}}]}"
```

Home pose is all zeros: `positions: [0.0, 0.0, 0.0, 0.0]`.

Gripper. The two fingers mirror each other: `gripper_joint_1` goes from 0.01 (closed) to 0.05 (open), and `gripper_joint_2` goes from -0.01 (closed) to -0.05 (open).

```bash
# open
ros2 topic pub --once /gripper_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [gripper_joint_1, gripper_joint_2], points: [{positions: [0.05, -0.05], time_from_start: {sec: 1}}]}"

# close
ros2 topic pub --once /gripper_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
"{joint_names: [gripper_joint_1, gripper_joint_2], points: [{positions: [0.01, -0.01], time_from_start: {sec: 1}}]}"
```

See where the joints are right now:

```bash
ros2 topic echo /joint_states
```

---

## 4. Workspace and collision tools

With the sim or RViz running, in another terminal:

```bash
ros2 run workspace_visualizer monte_carlo_node      # reachable-space point cloud
ros2 run workspace_visualizer collision_box_node    # red collision box marker
```

In RViz, add PointCloud2 displays on `/workspace_cloud`, `/workspace_outer` and `/workspace_inner`, and a Marker display on `/collision_markers`.

---

## 5. Change the sim

| I want to change... | Edit this | Then |
|---|---|---|
| The arm (links, joints, limits) | `src/rrr-arm/urdf/rrr_arm.xacro` | rebuild, relaunch |
| Controller settings | `src/rrr-arm/config/controllers.yaml` | rebuild, relaunch |
| The world (floor, objects, gravity) | `src/rrr-arm/worlds/pick_place.world` | rebuild, relaunch |
| What starts at launch | `src/rrr-arm/launch/gazebo.launch.py` | rebuild, relaunch |

Rebuild one package after changing it:

```bash
cd ~/ros2_ws
colcon build --packages-select rrr_arm
source install/setup.bash
```

If a change doesn't seem to apply, do a clean rebuild:

```bash
rm -rf build/rrr_arm install/rrr_arm
colcon build --packages-select rrr_arm
```

---

## 6. Add new files

The build only copies the folders listed in `src/rrr-arm/CMakeLists.txt` into the install folder, and the launch files read from the installed copy. Currently that is `urdf`, `launch`, `config` and `worlds`.

- A new file in one of those folders: put it there and rebuild.
- A new folder (for example `models` or `meshes`): add its name to the `install(DIRECTORY ...)` list in `CMakeLists.txt`, then rebuild.

Never put a full path like `/home/yourname/...` into a launch file or xacro. Use `get_package_share_directory('rrr_arm')` in Python launch files and `$(find rrr_arm)` in xacro.

---

## 7. Save your changes with git

```bash
cd ~/ros2_ws
git status
git checkout -b my-change          # work on a branch, not main
git add src/<package>/<file>
git commit -m "short message"
git push -u origin my-change
```

Then open a pull request on GitHub.

---

## 8. If something goes wrong

| Problem | Try |
|---|---|
| Gazebo shows "Ogre Framebuffer incomplete" | `export LIBGL_ALWAYS_SOFTWARE=1` |
| Gazebo opens but the arm never appears, and the log says `Service /spawn_entity unavailable` | Gazebo started too slowly (often the sound-card probe on WSL). Close everything, run `export ALSOFT_DRIVERS=null`, and relaunch |
| Gazebo seems stuck from an earlier run | `pkill -f gzserver; pkill -f gzclient`, then relaunch. Don't use `pkill -f gazebo`, it also kills your launch command |
| `ros2 control list_controllers` says "waiting for service" | The sim isn't running. Start the launch in another terminal first and wait for the arm to appear |
| `Package 'rrr_arm' not found` | `source ~/ros2_ws/install/setup.bash` |
| A controller isn't `active` | Wait about 10 seconds after launch, then run `ros2 control list_controllers` again |
| Arm doesn't move | `ros2 control list_controllers`, then `ros2 topic echo /arm_controller/joint_trajectory` in another terminal while publishing |
| Edits don't show up | Rebuild, `source install/setup.bash`, and relaunch |

---

## Old ROS1 launch files (removed)

These eight `.launch` files came with the original ROS1 arm and were deleted because ROS2 can't run them. This table is kept so you can see what they did and where that job lives now. The originals are in this repo's git history before the cleanup, and in Robotawi/rrr-arm.

| Old file | What it did | Now |
|---|---|---|
| `view_arm.launch` | Opened the arm in RViz | `rviz.launch.py` |
| `view_arm_gazebo_empty_world.launch` | Arm in an empty Gazebo world | `gazebo.launch.py` |
| `view_arm_gazebo_world.launch` | Arm in the Willow Garage world | `gazebo.launch.py` |
| `view_arm_gazebo_control_empty_world.launch` | Empty world plus position controllers | `gazebo.launch.py` (ros2_control) |
| `view_arm_gazebo_control_world.launch` | Willow Garage world plus controllers | `gazebo.launch.py` |
| `rrr_arm_gazebo_states.launch` | Joint state controller and state publisher | `joint_state_broadcaster` |
| `rrr_arm_trajectory_controller.launch` | Trajectory controllers | `arm_controller`, `gripper_controller` |
| `rrr_arm_bringup_moveit.launch` | MoveIt bringup (needed a package we don't have) | Not replaced yet |

## Credit

The arm model comes from [Robotawi/rrr-arm](https://github.com/Robotawi/rrr-arm) (MIT license), adapted to ROS2. The license file is in `src/rrr-arm/LICENSE`.
