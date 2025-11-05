# 3DOF Robot Arm - Python Control Software

This directory contains the Python source code for controlling the 3DOF robotic arm. The main application provides a graphical user interface (GUI) for interacting with the robot's functions.

## Main Application: `robot_interface.py`

This is the main script that runs the robot control application. It is built using `tkinter` and `customtkinter` for the GUI.

### Features:

*   **GUI:** The application provides a user-friendly interface with different modules for controlling the robot.
*   **Forward Kinematics:** Calculates the end-effector's position and orientation from the joint angles.
*   **Inverse Kinematics:** Calculates the required joint angles to reach a desired end-effector position.
*   **Forward/Inverse Velocities:** Calculates the end-effector or joint velocities.
*   **Geometric Trajectories:** Moves the robot arm in predefined shapes like circles, rectangles, and triangles.
*   **Serial Communication:** Communicates with the Arduino to send movement commands to the motors.

### Dependencies:

The main application relies on several other Python modules in this directory:

*   `dh_matrix.py`: For Denavit-Hartenberg matrix calculations.
*   `XYZ_E.py`: To convert rotation matrices to Euler angles.
*   `GetJacobian3.py`: To compute the Jacobian matrix.
*   `JacobianConfig.py`: For Jacobian matrix configurations.
*   `RobotPlot.py`: For plotting the robot's configuration.
*   `Trajectories.py`: For generating geometric trajectories.
*   `IK_ARM.py`: For Inverse Kinematics calculations.
*   `FK_3DOF.py`: For Forward Kinematics calculations.
*   `testSerial.py`: For handling serial communication with the Arduino.
