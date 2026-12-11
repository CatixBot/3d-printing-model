# CatixBot mechanical design

CAD sources and robot description for CatixBot, a four-legged robot with eight
servo actuators.

![CatixBot assembly](docs/images/fusion-assembly-preview.png)

## Status

Early prototype. CAD sources use Autodesk Fusion 360. The ROS 2 Jazzy package
lets you view the model in RViz, a 3D viewer, and move its eight joints with sliders.
The RViz preview does not simulate motors or forces. Gazebo also runs the free
robot on a flat surface and accepts joint angle commands.

## Files

| Path | Purpose |
| --- | --- |
| [cad/catixbot-assembly.f3z](cad/catixbot-assembly.f3z) | Mechanical assembly with linked part designs |
| [cad/catixbot-gazebo-reference.f3d](cad/catixbot-gazebo-reference.f3d) | Separate CAD project for Gazebo |
| [simulation/](simulation/) | Robot model, RViz viewer and Gazebo simulation |
| [Leg assembly illustration](docs/images/leg_assembly.png) | Exploded assembly view |

## Usage

- **Mechanical design:** upload/open `cad/catixbot-assembly.f3z` in Fusion,
  retaining its linked designs.
- **Simulation CAD:** upload/open `cad/catixbot-gazebo-reference.f3d` in Fusion.
- **Meshes:** open STL files from `simulation/meshes/` in
  a mesh viewer to inspect the shapes of individual parts.
- **ROS assets:** `simulation/` is the `catixbot_description` ROS 2 package.
  Its `urdf/` directory describes the parts and joints, `meshes/` stores their
  3D shapes, `launch/` starts the viewer or simulator, `rviz/` stores the viewing
  settings, and `worlds/` defines the ground and lighting in Gazebo.
  Commands and their checks are provided by [node-servo-control](https://github.com/CatixBot/node-servo-control).

### ROS 2 model preview

Prepare the [development container](https://github.com/CatixBot/docker-compose#on-your-workstation)
on your Linux desktop. Open a terminal in the `docker-compose` directory and
build the model so that ROS 2 can find its files:

```bash
./run.sh dev colcon build --packages-up-to catixbot_description
```

Open the preview:

```bash
./run.sh dev ros2 launch catixbot_description display.launch.py
```

Two windows open: RViz shows the robot, and Joint State Publisher contains
sliders for moving its joints. Names identify the leg (`front_left`,
`front_right`, `rear_right`, `rear_left`). `hip_joint` moves the upper segment
and `knee_joint` the lower segment. All sliders start at zero, showing the
original assembly pose.

Movement is currently limited to **±0.05 radians (about ±2.9°)** for initial
checks without parts intersecting. The real servos' range has not been measured.
Press `Ctrl+C` in the launching terminal to close the preview.

### Physics simulation

Gazebo simulates gravity and contact with the ground. The robot's body is free
to move and tilt. After building the model above, run from `docker-compose`:

```bash
./run.sh dev ros2 launch catixbot_description gazebo.launch.py
```

The robot appears just above the ground and settles onto it, holding its joints
at zero. Control starts automatically. In a second terminal in `docker-compose`,
send a command to move `front_left_hip_joint` to 0.03 radians (about 1.7°) over one second:

```bash
./run.sh dev ros2 topic pub --once /servo_control/joint_trajectory \
  trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [front_left_hip_joint], points: [{positions: [0.03], time_from_start: {sec: 1}}]}"
```

Watch the leg move in Gazebo. Replace `0.03` with `0.0` to return it to zero.
Commands contain joint angles and movement times. Use angles within
**±0.05 radians** and allow enough time: requested speed is limited to **0.1 radians
per second**.

```bash
./run.sh dev ros2 topic echo --once /joint_states
```

Press `Ctrl+C` in the launching terminal to stop the simulation.

## License

[MIT](LICENSE).
