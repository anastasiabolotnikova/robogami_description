Robogami description package
================

This package contains the robot description for the Robogami: origami-inspired closed-chain modular robot.

It is an essential software component to use Robogami with [mc_rtc](https://jrl-umi3218.github.io/mc_rtc/) control framework.

## Instructions

First follow the [mc_rtc instalation instructions](https://jrl.cnrs.fr/mc_rtc/tutorials/introduction/installation-guide.html).

Also install `qhull` for generating convex collision shapes:

```sudo apt install qhull-bin```

The [URDF generating script](src/generate_robot_description.py) needs a few Python packages, only required if you intend to (re)generate the URDF (e.g. for a [custom Robogami description](src/README.md#generate-custom-robogami-description)):

```pip install -r src/requirements.txt```

### Clone

Once mc_rtc is installed, clone this repository into a folder called `catkin_data_ws/src/mc_rtc_data/`

```
git clone https://github.com/anastasiabolotnikova/robogami_description
```

### Build

Go to the root of the ROS2 worksapce `catkin_data_ws` and run

```
colcon build
```

if you get `ERROR:colcon:colcon build: The install directory 'install' was created with the layout 'merged'` run

```
colcon build --merge-install
```

### Visualize

Install `joint-state-publisher-gui`

```
sudo apt update
sudo apt install ros-jazzy-joint-state-publisher-gui
```

```
ros2 launch robogami_description show_urdf.py
```

To view one of the [three motor variants](src/README.md#three-motor-variants) instead of the default baseline
URDF, pass `variant:=B` (big), `variant:=M` (medium) or `variant:=S` (small) -- this overrides
`urdf_file`:

```
ros2 launch robogami_description show_urdf.py variant:=S
```

The joint sliders start in the same closed-chain stance `mc_robogami` uses for that model. Pass
`leg_angle:=<degrees>` to start with `l1`/`l2`/`l3` at that angle instead; the rest of the chain is
solved so it stays closed, with the top hexagon level and centered (its height follows from the
angle). Angles that would push a joint past its URDF limit are rejected:

```
ros2 launch robogami_description show_urdf.py variant:=S leg_angle:=45
```

In RViz `Displays` panel make sure that `Fixed Frame` is set to `base`. Add `RobotModel` to the list of RViz `Displays` and set its `Description Topic` to `/robot_description`.

![rviz](doc/rviz.png)

### Use

Install a robot module [mc_robogami](https://github.com/anastasiabolotnikova/mc_robogami)

This will allow to use this robot description within an mc_rtc controller, such as [robogami_controller](https://github.com/anastasiabolotnikova/robogami_controller)