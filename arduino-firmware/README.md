# 3DOF Robot Arm - Arduino Control Software

This directory contains the Arduino code for controlling the motors of the 3DOF robotic arm.

## Main Sketch: `manipulator_firmware.ino`

This is the main Arduino sketch that runs on the microcontroller. It is responsible for controlling the three motors of the robot arm using PID controllers.

### Features:

*   **PID Control:** Uses the `PID_v1` library to control the position of the three motors based on feedback from encoders.
*   **Encoder Reading:** Reads the quadrature encoders to get the position of each motor.
*   **Serial Communication:** Receives commands from the Python application via serial communication to set the desired position for each motor.
*   **Motor Control:** Controls the speed and direction of the motors using H-bridges.

### Serial Protocol:

The Arduino sketch expects serial commands in the following format:

`A<angle1>B<angle2>C<angle3>\n`

Where `<angle1>`, `<angle2>`, and `<angle3>` are the desired angles for each motor, and `\n` is the newline character that terminates the command.

### Pinout:

The sketch defines the pin connections for the motors, encoders, and H-bridges. Refer to the sketch for the specific pin numbers.
