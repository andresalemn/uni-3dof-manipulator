# 3-DOF Robotic Manipulator: Kinematic Modeling & Real-Time Control

[![Python](https://img.shields.io/badge/Python-3.8+-blue.svg)](https://www.python.org/)
[![Arduino](https://img.shields.io/badge/Arduino-Firmware-00979D.svg)](https://www.arduino.cc/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

An end-to-end robotics project featuring a 3-Degree-of-Freedom (3-DOF) manipulator. This repository showcases the integration of **mathematical modeling**, **firmware development**, and **GUI design** to achieve precise spatial positioning and trajectory execution.

> **Note:** This project gained significant recognition in the engineering community, reaching over **4 million views** on [TikTok](https://www.tiktok.com/@hec_moore/video/7308124947786829062?is_from_webapp=1&sender_device=pc&web_id=7610522802559845909) for its smooth execution and precise control.
> 
> 📖 **Detailed Overview & Write-up:** For full mathematical derivations, system architecture diagrams, and hardware trade-off breakdowns, visit the [project page on my website](https://andresalemn.github.io/projects/uni-manipulator.html).

---

## 🚀 Key Highlights

*   **High Precision Control:** Achieved an end-effector accuracy of **$\pm 1mm$** through custom-tuned PID loops and encoder feedback.
*   **Mathematical Rigor:** Full implementation of **Denavit-Hartenberg (DH)** parameters for forward and inverse kinematics.
*   **Real-Time Trajectories:** Capable of generating and executing complex geometric paths (circles, rectangles, triangles) in real-time.
*   **Hybrid Architecture:** Decoupled system with Python handling high-level math and Arduino managing low-level hardware interrupts.

---

## 🛠 Technical Stack

| Component | Technology |
| :--- | :--- |
| **High-Level Control** | Python 3.x (NumPy, PySerial) |
| **Low-Level Firmware** | C++/Arduino (PID Control, Encoder Interrupts) |
| **User Interface** | CustomTkinter (Modern UI) |
| **Mechanical Design** | CAD Assembly (included in PDFs) |
| **Communication** | Serial Protocol @ 115200 bps |

---

## 🧠 System Architecture

### 1. Kinematics & Modeling (`/src`)
The system utilizes a mathematical engine to translate Cartesian coordinates into joint angles:
*   **Forward Kinematics:** Computation of the transformation matrix using DH parameters.
*   **Inverse Kinematics:** Analytical solution for joint angles to reach specific target points $(x, y, z)$.
*   **Differential Kinematics:** Jacobian matrix calculation for velocity control and singularity analysis.

### 2. Firmware & Control (`/arduino-firmware`)
The Arduino Mega manages the hardware layer:
*   **Closed-Loop Control:** Independent PID controllers for each DC motor.
*   **State Machine:** Handles serial commands, parses target angles, and monitors encoder ticks for real-time error correction.

### 3. Trajectory Planning
Implemented geometric algorithms to generate a sequence of waypoints, allowing the robot to draw shapes with constant velocity profiles.

---

## 📂 Repository Structure

### Directory Overview

- **arduino-firmware/** – Arduino firmware for the 3-DOF manipulator and serial communication.
- **images/** – Project photos, hardware images, and screenshots.
- **pdfs/** – CAD drawings and project documentation.
- **src/** – Python source code for kinematics, Jacobian calculations, trajectory generation, visualization, and the GUI.

```bash
.
├── arduino-firmware/
│   ├── manipulator_firmware/
│   │   └── manipulator_firmware.ino
│   └── README.md
├── images/
│   ├── robot-electronics.jpeg
│   └── 3dof-manipulator.jpg
├── pdfs/
│   ├── cad-assembly-drawing.pdf
│   └── project-instructions.pdf
├── src/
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

---

## 🔧 Installation & Setup

1. **Hardware Setup:**
   *   Connect the Arduino Mega.
   *   Ensure the power supply is set to 12V/2A for the motors.
   *   Update `serial_port` in `src/robot_interface.py` (Default: `COM3`).

2. **Software Environment:**
   ```bash
   pip install customtkinter numpy pyserial
   ```

3. **Execution:**
   ```bash
   cd src
   python robot_interface.py
   ```

---

## 📈 Challenges Overcome

*   **PID Tuning:** Developed a custom tuning methodology to handle different gear ratios and inertia across the 3 joints, eliminating overshoot.
*   **Serial Latency:** Optimized the data packet structure to ensure smooth communication between the Python GUI and the microcontroller at high frequencies.
*   **Mechanical Calibration:** Designed a software-based homing routine to ensure the mathematical model aligns perfectly with the physical zero-position.

---

## 👥 Contributors

*   **Andrés Alemán** - *Control Systems & Lead Programming* - [@andresalemn](https://github.com/andresalemn)
*   **Héctor Moore** - *Mechanical Design & Assembly*
*   **Ricardo Villanueva** - *Electronics & Testing*