# 3DOF Robotic Arm Project

This repository contains the source code for the control and simulation of a 3-Degrees-of-Freedom (3DOF) robotic arm. This project was developed as the final assignment for the "Industrial Robotics" course in the Anahuac Mayab University located in Merida, Mexico.

## Overview

The objective of this project was to design, build, and control a 3DOF robotic arm capable of grasping and manipulating objects. The project encompasses hardware assembly, motor control, and a graphical user interface (GUI) for high-level command and simulation.

The control software is written in Python and provides a user-friendly interface for operating the robotic arm. It includes modules for forward and inverse kinematics, velocity control, and trajectory generation. The software communicates with an Arduino board, which is responsible for the low-level control of the DC motors.

## Features

*   **Forward Kinematics:** Calculate the end-effector's position and orientation from the joint angles.
*   **Inverse Kinematics:** Calculate the required joint angles to reach a desired end-effector position.
*   **Forward/Inverse Velocities:** Calculate the end-effector or joint velocities.
*   **Geometric Trajectories:** Move the robot arm in predefined shapes like circles, rectangles, and triangles.
*   **Hardware Control:** Send movement commands to the motors via serial communication with an Arduino.

## How it Works

The project is split into two main parts:

1.  **Python Control Application (`/src`):** A graphical user interface (GUI) built with `customtkinter` that allows a user to control the robot. It handles high-level calculations like forward/inverse kinematics and trajectory generation. It sends joint angle commands to the Arduino via a USB serial connection.
2.  **Arduino Motor Control (`/arduino-firmware`):** An Arduino sketch that runs on the robot's microcontroller. It receives angle commands from the Python application, and then uses PID controllers and encoder feedback to drive the three motors to the desired positions.

## Repository Structure

```
.
├── arduino-firmware
│   ├── manipulator_firmware
│   │   └── manipulator_firmware.ino
│   └── README.md
├── images
│   ├── robot-electronics.jpeg
│   └── 3dof-manipulator.jpg
├── pdfs
│   ├── cad-assembly-drawing.pdf
│   └── project-instructions.pdf
├── src
│   ├── dh_matrix.py
│   ├── FK_3DOF.py
│   ├── GetJacobian3.py
│   ├── IK_3DOF.py
│   ├── IK_ARM.py
│   ├── JacobianConfig.py
│   ├── README.md
│   ├── RobotPlot.py
│   ├── robot_interface.py
│   ├── testSerial.py
│   ├── Trajectories.py
│   └── XYZ_E.py
├── .gitignore
└── README.md
```

## How to Run the Application

1.  **Install Dependencies:** Make sure you have Python installed, as well as the following libraries: `customtkinter`, `numpy`, and `pyserial`. You can install them using pip:
    ```bash
    pip install customtkinter numpy pyserial
    ```
2.  **Connect the Hardware:** Connect the Arduino to your computer's USB port. The application is currently configured to use the `COM3` port. If your Arduino is on a different port, you will need to update the `serial_port` variable in `src/robot_interface.py`.

3.  **Run the script:** Navigate to the `src` directory and run the `robot_interface.py` script:
    ```bash
    cd src
    python robot_interface.py
    ```

## Contributors

This project was developed as part of the *Industrial Robotics* course by:

- [Andrés Alemán](https://www.linkedin.com/in/andresalemn)  
- [Héctor Moore](https://www.linkedin.com/in/hectormoore)  
- [Ricardo Villanueva](https://www.linkedin.com/in/ricardo-villanueva-canto-86282929a)

