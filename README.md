# CatixBot mechanical design

CAD sources and robot description for CatixBot, a four-legged robot with eight
servo actuators.

![CatixBot assembly](docs/images/fusion-assembly-preview.png)

## Status

Early prototype. CAD sources use Autodesk Fusion 360. The ROS 2 Jazzy package
provides an RViz preview with sliders for eight joints.

## Files

| Path | Purpose |
| --- | --- |
| [cad/catixbot-assembly.f3z](cad/catixbot-assembly.f3z) | Mechanical assembly with linked part designs |
| [cad/catixbot-gazebo-reference.f3d](cad/catixbot-gazebo-reference.f3d) | Separate CAD project for Gazebo |
| [simulation/](simulation/) | ROS 2 package: Xacro geometry, STL meshes and RViz preview |
| [Leg assembly illustration](docs/images/leg_assembly.png) | Exploded assembly view |

## Usage

- **Mechanical design:** upload/open `cad/catixbot-assembly.f3z` in Fusion,
  retaining its linked designs.
- **Simulation CAD:** upload/open `cad/catixbot-gazebo-reference.f3d` in Fusion.
- **Meshes:** open STL files from `simulation/meshes/` in
  a mesh viewer. The Xacro applies a scale of `0.001` to obtain metres.
- **ROS assets:** `simulation/` is the `catixbot_description` ROS 2 package.
  `urdf/` describes the robot, `meshes/` contains its shapes, `launch/` starts
  the preview, and `rviz/` contains the viewing configuration.

### ROS 2 model preview

Use the [development container](https://github.com/CatixBot/docker-compose#on-your-workstation)
from a terminal on a Linux desktop with X11 or XWayland. In the `docker-compose`
directory on your workstation, build the model:

```bash
./run.sh dev colcon build --packages-select catixbot_description
```

Then start the preview in a new container, which loads the built package automatically:

```bash
./run.sh dev ros2 launch catixbot_description display.launch.py
```

RViz displays the robot. Move a slider to inspect a joint. This preview generates joint
states without simulating motors, forces or physical limits. Press `Ctrl+C`
in the launching terminal to stop it.

To publish the zero pose without opening windows, use
`./run.sh dev ros2 launch catixbot_description display.launch.py gui:=false rviz:=false`.

## License

[MIT](LICENSE).
