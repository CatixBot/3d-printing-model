# CatixBot mechanical design

CAD sources and robot description for CatixBot, a four-legged robot with eight
servo actuators.

![CatixBot assembly](docs/images/fusion-assembly-preview.png)

## Status

Early prototype. CAD sources use Autodesk Fusion 360. The simulation package
targets ROS 1 and Gazebo Classic; launch and walking have not been validated in
the current development environment.

## Files

| Path | Purpose |
| --- | --- |
| [cad/catixbot-assembly.f3z](cad/catixbot-assembly.f3z) | Mechanical assembly with linked part designs |
| [cad/catixbot-gazebo-reference.f3d](cad/catixbot-gazebo-reference.f3d) | Separate CAD project for Gazebo |
| [simulation/catixbot_description/](simulation/catixbot_description/) | ROS package with Xacro, STL meshes, controllers and launch files |
| [Leg assembly illustration](docs/images/leg_assembly.png) | Exploded assembly view |

The transformation between the two CAD models is not documented.

## Usage

- **Mechanical design:** upload/open `cad/catixbot-assembly.f3z` in Fusion,
  retaining its linked designs.
- **Simulation CAD:** upload/open `cad/catixbot-gazebo-reference.f3d` in Fusion.
- **Meshes:** open STL files from `simulation/catixbot_description/meshes/` in
  a mesh viewer. The Xacro applies a scale of `0.001` to obtain metres.
- **ROS assets:** use `simulation/catixbot_description/` as a package in a ROS 1
  catkin workspace with the dependencies referenced by its launch files.

| Launch file | Purpose |
| --- | --- |
| `display.launch` | Load the model and RViz |
| `gazebo.launch` | Spawn the model in an initially paused Gazebo world |
| `controllers.launch` | Load controller parameters and start controllers |

Launch files are in `simulation/catixbot_description/launch/`. The package name
is `catixbot_description`; the runtime model name and controller namespace remain
`forGazebo`.

## License

[MIT](LICENSE).
