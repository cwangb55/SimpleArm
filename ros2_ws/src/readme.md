# Create Package

```
cd ~/Learn/SimpleArm
mkdir -p ros2_ws/src
cd ros2_ws/src
ros2 pkg create --build-type ament_cmake simple_arm
```

Copy and merge scara_description and scara_control. Using VS Code to search and rename scara to simple_arm, SCARA to SIMPLE_ARM in files. Rename file names. 
```
find . -depth -name "*scara*" | while IFS= read -r file; do
  new_name=$(echo "$file" | sed "s/scara/simple_arm/g")
  if [ "$file" != "$new_name" ]; then
    mv -v -- "$file" "$new_name"
  fi
done
```

My computer is very old, crash if using too many CPU cores. I added to .bashrc `MAKEFLAGS="-j2"`, and use `colcon build --parallel-workers 2 --symlink-install --packages-select simple_arm`.

# Update URDF 
Use STL for the shape; use bounding box STL for collision. For inertia, approximate with one or two boxes (motor as a separate box when it is not at the center).

To check URDF syntax:
```
ros2 run xacro xacro src/simple_arm/urdf/simple_arm.urdf.xacro > simple_arm.urdf
less /var/crash/_opt_ros_jazzy_bin_xacro.1000.crash 
xacro simple_arm/urdf/simple_arm.urdf.xacro 
```

Note: mimic joint also need specification of `limit`.

Verify with 
```
colcon build --parallel-workers 2 --symlink-install --packages-select simple_arm
source install/setup.bash 
ros2 launch simple_arm view_simple_arm.launch.py
```

Make sure robot home position is correct (0 for all joints), joint range is correct, and motion direction is aligned and expected.


# Test
To run test/test_arduino (added as gtest in CMakeLists.txt)
```
colcon build --parallel-workers 2 --symlink-install --packages-select simple_arm --cmake-args -DCMAKE_BUILD_TYPE=Debug
colcon test --packages-select  simple_arm
```

## Send trajectory
Update code and run `ros2 launch simple_arm send_trajectory.launch.py `. Use `ros2 topic echo /simple_arm_controller/joint_trajectory` to double check.

To get the initial pose of hand_link in the frame of the base link, use `ros2 run tf2_ros tf2_echo base_link hand_link` (after `ros2 launch simple_arm view_simple_arm.launch.py`). Current value xyz="-0.007 0.011 0.376", rpy="-1.571 0 1.571". Verify using Rviz. However, KDL::ChainIkSolverPos_LMA CartToJnt retunr status -100 on these initial values!

Used KDL::ChainFkSolverPos_recursive JntToCart shows the actual values for xyz="0.0065 0.0113 0.376"! In RViz2 Display panel, TF2/Frames/hand_link/Position showed '-0.00664876 0.0113019 0.375996'. However, that seems to be artificial. In c++ code, I increased log output precision (`%.9lf`), which is still `x=-0.006500000, y=0.011300000, z=0.376000000`. Hence, this is the most reliable way to do it!

The IK solver fails when the movement is small since my home position has joint singulairty (shoulder, elbow and wrist aligned in line). Perturbing the initial joint positions or solver max iteration / tolerance (to 1E-4, 1000, 1E-4) did not help.

Run `ros2 launch simple_arm simple_arm_controller.launch.py`. Pay attention to the FIRST error. 


# Debug

Create entry in .vscode/launch.json. Use Native Debug (VSCode extension), with debugger_args to support C++ object printing.
Unlike test_arudio.cpp which has a main function, cannot directly start debugging using menu Run: Start Debugging. Instead, update simple_arm_controller.launch.py to add `prefix='gdbserver localhost:3000',` to the control_node, which contains the code that I want to debug. Run the launch.py, and the console says `[gdbserver-1] Listening on port 3000`. In VSCode, Run: Start Debugging. 


# Notes from Scara 
## Scara with ros2 control

Summary:
- URDF (scara_control.urdf.xacro)
  - Use .stl file so that origin/axis are aligned. 
  - ros2_control element: name and type attibutes
    - hardware element: plugin element (namespace/class)
    - joint element: command and state interface element
  - scara.ros2_control.xacro
    - Feed speed: current default max is F250 (mm/min). This works well for all axis.
    - However, feed speed translate to actual linear/angular speed is different
      - Z axis: measured distance 50mm for 10 units; hence 5mm/unit
      - X axis: measured angle about 180 degree for 1.4 units; hence 128.5 degree/unit
      - Y axis: measured angle about 130 degree for 1.35 units; hence 96.25 degree/unit
    - MG90S (via QGP Arduino) only rotates from 0 to 170 degree, does not respond to 175 or 180. 
      - Wrist: set Home to 85, and rotate both direction.
      - Gripper: close at 80, open at 170, set Home to 170 (full open)
  - Verify with `ros2 launch scara_control view_scara.launch.py`
- XML (scara_control.xml)
  - Define libraries for the hardware and controller. In CMakeLists.txt, pluginlib_export_plugin_description_file use this file.
  - Refer to the implementation for class type and base_class_type 
- YAML to config controller
  - Config controller manager and controllers, used by scara_controllers.launch.py as a parameter for control_node.
  - controller_manager
    - ros__parameters
    - joint_state_broadcaster
  - scara_controller/ros__parameters
    - type
    - joints
    - command_interfaces
    - state_interfaces
- Serial Communication (arduino.cpp):
  - Communicate with Arduino microcontroller using ASCII protocol: each commands ends with new line, each response ends with 'ok' and new line.
- Hardware (hardware/scara_hardware.cpp)
  - Hardware plugins in URDF are dynamically loaded during initialization using the pluginlib interface.
  - To run the ros2_control_node, a parameter named robot_description must be set, normally in ros2_control launch file.
  - RobotSystem (:SystemInterface) implements lifecycle methods + read/write method, which uses arduino.cpp to communicate with MCU
    - Read: read status from Arduino via serial ports, decode
    - Write: write encoded position command to Arduino via serial ports 
  - At end: PLUGINLIB_EXPORT_CLASS
- Controller (controller/scara_controller.cpp)
  - RobotController (:ControllerInterface), implements lifecycle methods + command/state interface configuration + update.
- CMake
  - add_library
- Launch file:
  - View robot
  - Control robot
  - Send trojectory

## Build and Test

My computer is very old, crash if using too many CPU cores. I added to .bashrc `MAKEFLAGS="-j2"`, and run 

```
colcon build --parallel-workers 2 --symlink-install --packages-select scara_control
colcon build --parallel-workers 2 --symlink-install --packages-select scara_control --cmake-args -DCMAKE_BUILD_TYPE=Debug
ros2 launch scara_control scara_controller.launch.py
```
## Debug

In launch.py, add `prefix='gdbserver localhost:3000',` to the node launch spec. Use Native Debug VSCode extension. Use gdb-multiarch in order to print C++ objects during debugging. 
 

