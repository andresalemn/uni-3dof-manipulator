import tkinter as tk
from tkinter import ttk
import tkinter
import tkinter.messagebox
import customtkinter
import numpy as np
import math
from dh_matrix import dh_matrix
from XYZ_E import XYZ_E
from GetJacobian3 import GetJacobian_3
from JacobianConfig import JacobianConfig
from RobotPlot import Angle_Plot
from Trajectories import plotcircle,plotrectangle,plottriangle
import numpy as np
from IK_ARM import IK3DOF
from FK_3DOF import FK
import serial
from testSerial import test_serial

# Define the serial port and baud rate
serial_port = 'COM3'  # Change this to your Arduino's serial port
baud_rate = 115200

# Open the serial port
arduino = serial.Serial(port=serial_port, baudrate=baud_rate, timeout=1)
# print which port is being used
print("Starting communication with: " + arduino.name + "\n")

customtkinter.set_appearance_mode("Dark")  # Modes: "System" (standard), "Dark", "Light"
customtkinter.set_default_color_theme("green")  # Themes: "blue" (standard), "green", "dark-blue"

class App(customtkinter.CTk):
    def __init__(self):
        super().__init__()
        
        
        # configure window
        self.title("3DOF ROBOT GUI.py")
        self.geometry(f"{790}x{150}")

        # configure grid layout (4x4)
        self.grid_columnconfigure(1, weight=1)
        self.grid_columnconfigure((2, 3), weight=0)
        self.grid_rowconfigure((0, 1, 2), weight=1)

        # Create buttons
        customtkinter.CTkLabel(self, text="Module 1:").grid(row=0, column=0, padx=10, pady=5)
        customtkinter.CTkLabel(self, text="Module 2:").grid(row=0, column=1, padx=10, pady=5)
        customtkinter.CTkLabel(self, text="Module 3:").grid(row=0, column=2, padx=10, pady=5)
        customtkinter.CTkLabel(self, text="Module 4:").grid(row=0, column=3, padx=10, pady=5)
        customtkinter.CTkLabel(self, text="Module 5:").grid(row=0, column=4, padx=10, pady=5)
        
        self.btn_forward_kinematics = customtkinter.CTkButton(self, text="Forward Kinematics", command=self.open_forward_kinematics)
        self.btn_inverse_kinematics = customtkinter.CTkButton(self, text="Inverse Kinematics", command=self.open_inverse_kinematics)
        self.btn_forward_velocities = customtkinter.CTkButton(self, text="Forward Velocities", command=self.open_forward_velocities)
        self.btn_inverse_velocities = customtkinter.CTkButton(self, text="Inverse Velocities", command=self.open_inverse_velocities)
        self.btn_trajectories = customtkinter.CTkButton(self, text="Geometric Forms", command=self.open_trajectories)
        self.appearance_mode_optionemenu = customtkinter.CTkOptionMenu(self, values=["Dark", "Light", "System"],command=self.change_appearance_mode_event)
        
        # Pack buttons
        self.btn_forward_kinematics.grid(row=1, column=0, padx=10,pady=10)
        self.btn_inverse_kinematics.grid(row=1, column=1, padx=10,pady=10)
        self.btn_forward_velocities.grid(row=1, column=2, padx=10,pady=10)
        self.btn_inverse_velocities.grid(row=1, column=3, padx=10,pady=10)
        self.btn_trajectories.grid(row=1, column=4, padx=10,pady=10)
        self.appearance_mode_optionemenu.grid(row=2, column=2, padx=10,pady=(10, 10))

        

    def open_forward_kinematics(self):
        self.withdraw()  # Close the main window
        ForwardKinematicsWindow(self)

    def open_inverse_kinematics(self):
        self.withdraw()  # Close the main window
        InverseKinematicsWindow(self)

    def open_forward_velocities(self):
        self.withdraw()  # Close the main window
        ForwardVelocitiesWindow(self)

    def open_inverse_velocities(self):
        self.withdraw()  # Close the main window
        InverseVelocitiesWindow(self)

    def open_trajectories(self):
        self.withdraw()  # Close the main window
        TrajectoriesWindow(self)
    
    def change_appearance_mode_event(self, new_appearance_mode: str):
        customtkinter.set_appearance_mode(new_appearance_mode)



class ForwardKinematicsWindow(customtkinter.CTkToplevel):
    def __init__(self,parent):
        super().__init__(parent)

        
        self.title("Forward Kinematics")
        self.angle1_var = customtkinter.DoubleVar()
        self.angle2_var = customtkinter.DoubleVar()
        self.angle3_var = customtkinter.DoubleVar()
        self.sum_var = customtkinter.StringVar()
        self.X = customtkinter.StringVar()
        self.Y = customtkinter.StringVar()
        self.Z = customtkinter.StringVar()
        self.Roll = customtkinter.StringVar()
        self.Pitch = customtkinter.StringVar()
        self.Yaw = customtkinter.StringVar()
        self.radio_var = tkinter.IntVar(value=0)

        # Create entry widget
        customtkinter.CTkLabel(self, text="Angle 1:").grid(row=0, column=0, padx=10, pady=5)
        customtkinter.CTkEntry(self, textvariable=self.angle1_var).grid(row=0, column=1, padx=10, pady=5)

        customtkinter.CTkLabel(self, text="Angle 2:").grid(row=1, column=0, padx=10, pady=5)
        customtkinter.CTkEntry(self, textvariable=self.angle2_var).grid(row=1, column=1, padx=10, pady=5)

        customtkinter.CTkLabel(self, text="Angle 3:").grid(row=2, column=0, padx=10, pady=5)
        customtkinter.CTkEntry(self, textvariable=self.angle3_var).grid(row=2, column=1, padx=10, pady=5)

        customtkinter.CTkLabel(self, text="X:").grid(row=0, column=2, padx=10, pady=5)
        customtkinter.CTkLabel(self, textvariable=self.X).grid(row=0, column=3, padx=10, pady=5)

        customtkinter.CTkLabel(self, text="Y:").grid(row=1, column=2, padx=10, pady=5)
        customtkinter.CTkLabel(self, textvariable=self.Y).grid(row=1, column=3, padx=10, pady=5)

        customtkinter.CTkLabel(self, text="Z:").grid(row=2, column=2, padx=10, pady=5)
        customtkinter.CTkLabel(self, textvariable=self.Z).grid(row=2, column=3, padx=10, pady=5)

        customtkinter.CTkLabel(self, text="Roll:").grid(row=0, column=4, padx=10, pady=5)
        customtkinter.CTkLabel(self, textvariable=self.Roll).grid(row=0, column=5, padx=10, pady=5)

        customtkinter.CTkLabel(self, text="Pitch:").grid(row=1, column=4, padx=10, pady=5)
        customtkinter.CTkLabel(self, textvariable=self.Pitch).grid(row=1, column=5, padx=10, pady=5)

        customtkinter.CTkLabel(self, text="Yaw:").grid(row=2, column=4, padx=10, pady=5)
        customtkinter.CTkLabel(self, textvariable=self.Yaw).grid(row=2, column=5, padx=10, pady=5)
        
        # Display the real-time sum
        customtkinter.CTkLabel(self, text="Rotational Matrix:").grid(row=0, column=6,columnspan=3, padx=10, pady=5)
        
   
        # Update the sum in real-time
        self.update_sum()
        
        customtkinter.CTkButton(self, text="Back to Main", command=self.back_to_main).grid(row=4, column=0, columnspan=2, pady=10)
        
        # Bind the <FocusOut> event to update the sum when focus is lost from any entry
        self.bind('<FocusOut>', lambda event: self.update_sum())

        customtkinter.CTkButton(self, text="Clear", command=self.clear).grid(row=3, column=2, columnspan=2, pady=8)
        customtkinter.CTkButton(self, text="Move", command=self.move).grid(row=4, column=2, columnspan=2, pady=8)

        
        self.label_radio_group = customtkinter.CTkLabel(master=self, text="Gripper Status:")
        self.label_radio_group.grid(row=3, column=4, columnspan=2, padx=10, pady=10, sticky="")
        self.radio_button_1 = customtkinter.CTkRadioButton(master=self,text="Close", variable=self.radio_var, value=0)
        self.radio_button_1.grid(row=4, column=4, pady=10, padx=20, sticky="n")
        self.radio_button_2 = customtkinter.CTkRadioButton(master=self,text="Open", variable=self.radio_var, value=1)
        self.radio_button_2.grid(row=4, column=5, pady=10, padx=20, sticky="n")
        
         # Bind the callback function to the variable
        self.radio_var.trace_add("write", self.radio_button_callback)

    def radio_button_callback(self, *args):
        # This function will be called whenever the radio button selection changes
        selected_value = self.radio_var.get()
        print("Selected Value:", selected_value)
        
    


    def update_sum(self):
        try:
            angle1 = self.angle1_var.get() 
            angle2 = self.angle2_var.get()
            angle3 = self.angle3_var.get()
            
            t1 =math.radians(angle1)
            t2 =math.radians(angle2)
            t3 =math.radians(angle3)
            pi =(math.radians(90))


            L1 = 15
            L2 = 22
            L3 = 6.5
            L4 = 18
            
            

            # Calculate the sum of angles
            #total_sum = float(angle1) + float(angle2) + float(angle3)
            A1 = dh_matrix(t1, L1, 0, -pi)
            A =  dh_matrix(0, L3,0,0)
            A2 = dh_matrix(t2,0,L2, 0)
            A3 = dh_matrix(t3,0,L4, 0)

            total_sum = A1@A@A2@A3
            print(total_sum)


            total_sum = A1@A2@A3
            print(total_sum)

            

            #rounded_matrix = np.where(np.abs(total_sum) < 1e-10, 0, total_sum)
            rounded_matrix = np.round(total_sum, 2)


            Euler = XYZ_E(rounded_matrix)
             # Extract all values from the matrix

            for i in range(3):
               for j in range(3):
                    value = rounded_matrix[i][j]
                    label = customtkinter.CTkLabel(self, text=f"{value}")
                    label.grid(row=i + 1, column=j + 6, padx=10, pady=5)
            # Assuming you have a list to store references to the labels
          
            
            
           # Extract the scalar value (1, 4) from the matrix
            X = total_sum[0, 3]
            Y = total_sum[1, 3]
            Z = total_sum[2, 3]
            Roll = Euler[0,0]
            Pitch = Euler[0,1]
            Yaw = Euler[0,2]

            # Update the sum label
            self.X.set(f"{X:.2f}")
            self.Y.set(f"{Y:.2f}")
            self.Z.set(f"{Z:.2f}")
            self.Roll.set(f"{Roll:.2f}")
            self.Pitch.set(f"{Pitch:.2f}")
            self.Yaw.set(f"{Yaw:.2f}")

        except ValueError:
            # Handle the case where the user enters non-numeric values
            self.sum_var.set("Invalid Input")
    
    def clear(self):
      # Clear the input of the angles
        self.angle1_var.set("0.0")
        self.angle2_var.set("0.0")
        self.angle3_var.set("0.0")
        self.X.set("0.0")
        self.Y.set("0.0")
        self.Z.set("0.0")
        self.Roll.set("0.0")
        self.Pitch.set("0.0")
        self.Yaw.set("0.0")

       
    
    def move(self):
      # Clear the input of the angles
        T1 = self.angle1_var.get() 
        T2 = self.angle2_var.get()
        T3 = self.angle3_var.get()
        

        
         # Check if input values are within valid ranges
        if 0 <= T1 <= 350 and 0 <= T2 <= 180 and 0 <= T3 <= 360:
            FK(T1, T2, T3)
            customtkinter.CTkLabel(self, text="Correct Workspace").grid(row=3, column=0,columnspan=2, padx=10, pady=5)
            test_serial(arduino, T1,T2,T3)
        else:
            customtkinter.CTkLabel(self, text="Out  of  Workspace").grid(row=3, column=0,columnspan=2, padx=10, pady=5)

   
       

    def back_to_main(self):
        # Destroy the current window to go back to the main window
        self.destroy()
        app.deiconify()

class InverseKinematicsWindow(customtkinter.CTkToplevel):
    def __init__(self,parent):
            super().__init__(parent)

            
            self.title("Inverse Kinematics")
            self.X_var = customtkinter.DoubleVar()
            self.Y_var = customtkinter.DoubleVar()
            self.Z_var = customtkinter.DoubleVar()
            self.sum_var = customtkinter.StringVar()
            self.t1l = customtkinter.StringVar()
            self.t2l = customtkinter.StringVar()
            self.t3l = customtkinter.StringVar()
            self.t1r = customtkinter.StringVar()
            self.t2r = customtkinter.StringVar()
            self.flag = int("0")
            self.t3r = customtkinter.StringVar()
            self.radio_var = tkinter.IntVar(value=0)

            # Create entry widget
            customtkinter.CTkLabel(self, text="Desired Position:").grid(row=0, column=0, columnspan=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, text="X:").grid(row=1, column=0, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.X_var).grid(row=1, column=1, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Y:").grid(row=2, column=0, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.Y_var).grid(row=2, column=1, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Z:").grid(row=3, column=0, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.Z_var).grid(row=3, column=1, padx=10, pady=5)
            
            customtkinter.CTkLabel(self, text="Solution 1").grid(row=0, column=2,columnspan=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, text="Angle 1:").grid(row=1, column=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.t1l).grid(row=1, column=3, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Angle 2:").grid(row=2, column=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.t2l).grid(row=2, column=3, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Angle 3:").grid(row=3, column=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.t3l).grid(row=3, column=3, padx=10, pady=5)
            
            customtkinter.CTkLabel(self, text="Solution 2").grid(row=0, column=4,columnspan=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, text="Angle 1:").grid(row=1, column=4, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.t1r).grid(row=1, column=5, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Angle 2:").grid(row=2, column=4, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.t2r).grid(row=2, column=5, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Angle 3:").grid(row=3, column=4, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.t3r).grid(row=3, column=5, padx=10, pady=5)
            
            
            
            

            # Update the sum in real-time
            self.update_sum()
            
            customtkinter.CTkButton(self, text="Back to Main", command=self.back_to_main).grid(row=4, column=0, columnspan=2, pady=10)
            
            # Bind the <FocusOut> event to update the sum when focus is lost from any entry
            self.bind('<FocusOut>', lambda event: self.update_sum())
            
            
            customtkinter.CTkButton(self, text="Clear", command=self.clear).grid(row=4, column=6, columnspan=4, pady=8)
            customtkinter.CTkButton(self, text="Move Solution 1", command=self.move1).grid(row=4, column=2, columnspan=2, pady=8)
            customtkinter.CTkButton(self, text="Move Solution 2", command=self.move2).grid(row=4, column=4, columnspan=2, pady=8)
            
            customtkinter.CTkLabel(self, text="Joystick:").grid(row=0, column=6,columnspan=4, padx=10, pady=5)
            customtkinter.CTkButton(self, text="X +", command=self.move1x).grid(row=1, column=6, columnspan=1, pady=8)
            customtkinter.CTkButton(self, text="X -", command=self.move2x).grid(row=1, column=8, columnspan=1, pady=8)

            customtkinter.CTkButton(self, text="Y +", command=self.move1y).grid(row=2, column=6, columnspan=1, pady=8)
            customtkinter.CTkButton(self, text="Y -", command=self.move2y).grid(row=2, column=8, columnspan=1, pady=8)

            customtkinter.CTkButton(self, text="Z +", command=self.move1z).grid(row=3, column=6, columnspan=1, pady=8)
            customtkinter.CTkButton(self, text="Z -", command=self.move2z).grid(row=3, column=8, columnspan=1, pady=8)


            
            self.label_radio_group = customtkinter.CTkLabel(master=self, text="Gripper Status:")
            self.label_radio_group.grid(row=0, column=10, columnspan=2, padx=10, pady=10, sticky="")
            self.radio_button_1 = customtkinter.CTkRadioButton(master=self,text="Closed", variable=self.radio_var, value=0)
            self.radio_button_1.grid(row=1, column=10, pady=10, padx=20, sticky="n")
            self.radio_button_2 = customtkinter.CTkRadioButton(master=self,text="Open", variable=self.radio_var, value=1)
            self.radio_button_2.grid(row=2, column=10, pady=10, padx=20, sticky="n")
            
            # Bind the callback function to the variable
            self.radio_var.trace_add("write", self.radio_button_callback)

    def radio_button_callback(self, *args):
            # This function will be called whenever the radio button selection changes
            selected_value = self.radio_var.get()
            print("Selected Value:", selected_value)
            
        


    def update_sum(self):
            try:
                X = self.X_var.get() 
                Y = self.Y_var.get()
                Z = self.Z_var.get()
                # Initialize these attributes
                self.t1_L = 0.0
                self.t2_L = 0.0
                self.t3_L = 0.0
                self.t1_R = 0.0
                self.t2_R = 0.0
                self.t3_R = 0.0
                self.flag = int('0')

                if X != 0 and Y != 0 and Z != 0:
                    xc = X
                    yc = Y
                    zc = Z

                    d = 6.5
                    L1 = 15
                    L2 = 22
                    L3 = 18

                    # Left 1 case
                    c3 = (xc**2 + yc**2 - d**2 + (zc - L1)**2 - L2**2 - L3**2) / (2 * L2 * L3)
                    s3 = np.sqrt(1 - c3**2)

                    s = -(zc - L1)
                    r = np.sqrt(xc**2 + yc**2 - d**2)

                    q1ax = np.arctan2(yc, xc)
                    q1ay = np.arctan2(d, r)
                    q1a_t = q1ax - q1ay

                    q2a_t = np.arctan2(s, r) - np.arctan2(L3 * s3, L2 + L3 * c3)
                    q3a_t = np.arctan2(s3, c3)

                    t1_L = np.degrees(q1a_t)
                    t2_L = np.degrees(q2a_t)
                    t3_L = np.degrees(q3a_t)

                    # Update the class attributes
                    self.t1_L = t1_L
                    self.t2_L = t2_L
                    self.t3_L = t3_L

                    if self.flag == int('1'):
                      Angle_Plot(t1_L,t2_L,t3_L)

                    # Right 1 case
                    q1_2ax = np.arctan2(yc, xc)
                    q1_2ay = np.arctan2(d, r)
                    q1a_2t = q1_2ax + q1_2ay

                    qa_2t = np.arctan2(zc - L1, r) - np.arctan2(L3 * s3, L2 + L3 * c3)
                    q2a_2t = qa_2t + np.radians(180)
                    q3a_2t = np.arctan2(s3, c3)

                    t1_R = np.degrees(q1a_2t)
                    t2_R = np.degrees(q2a_2t)
                    t3_R = np.degrees(q3a_2t)

                     # Update the class attributes
                    self.t1_R = t1_R
                    self.t2_R = t2_R
                    self.t3_R = t3_R

                    if self.flag == int('2'):
                      Angle_Plot(t1_L,t2_L,t3_L)
                    # Calculate the sum of angles

                    print(self.flag)
                    total_sum = float(X) + float(Y) + float(Z)

                    # Update the sum label
                    self.sum_var.set(f"{total_sum:.2f}")

                        # Update the sum label
                    self.t1l.set(f"{t1_L:.2f}")
                    self.t2l.set(f"{t2_L:.2f}")
                    self.t3l.set(f"{t3_L:.2f}")
                    self.t1r.set(f"{t1_R:.2f}")
                    self.t2r.set(f"{t2_R:.2f}")
                    self.t3r.set(f"{t3_R:.2f}")

                    



            except ValueError:
                # Handle the case where the user enters non-numeric values
                self.sum_var.set("Invalid Input")
            
    def clear(self):
        # Clear the input of the angles
            self.X_var.set("0.0")
            self.Y_var.set("0.0")
            self.Z_var.set("0.0")

            # Clear the sum label
            self.sum_var.set("0.0")
        
    def move1(self):
        # Clear the input of the angles
            t1 = self.t1_L
            t2 =self.t2_L
            t3 =self.t3_L
            self.flag = 1
            Angle_Plot(t1,t2,t3)
  
    
    def move2(self):
        # Clear the input of the angles
            t1 = self.t1_R
            t2 =self.t2_R
            t3 =self.t3_R
            self.flag = 2
            Angle_Plot(t1,t2,t3)
            
    def move1x(self):
        xplus = self.X_var.get() + 0.1
        xplus = np.round(xplus, 2)
        self.X_var.set(xplus)
        self.update_sum( )
        self.flag = 1
        
    def move2x(self):
        xminus = self.X_var.get() - 0.1
        xminus = np.round(xminus, 2)
        self.X_var.set(xminus)
        self.update_sum( )

    def move1y(self):
        yplus = self.Y_var.get() + 0.1
        yplus = np.round(yplus, 2)
        self.Y_var.set(yplus)
        self.update_sum( )

    def move2y(self):
        yminus = self.Y_var.get() - 0.1
        yminus = np.round(yminus, 2)
        self.Y_var.set(yminus)
        self.update_sum( )

    def move1z(self):
        zplus = self.Z_var.get() + 0.1
        zplus = np.round(zplus, 2)
        self.Z_var.set(zplus)
        self.update_sum( )
  
    def move2z(self):
        zminus = self.Z_var.get() - 0.1
        zminus = np.round(zminus, 2)
        self.Z_var.set(zminus)
        self.update_sum( )



    def back_to_main(self):
            # Destroy the current window to go back to the main window
            self.destroy()
            app.deiconify()

    def __init__(self,parent):
            super().__init__(parent)

            
            self.title("Inverse Kinematics")
            self.X_var = customtkinter.DoubleVar()
            self.Y_var = customtkinter.DoubleVar()
            self.Z_var = customtkinter.DoubleVar()
            self.sum_var = customtkinter.StringVar()
            self.t1l = customtkinter.StringVar()
            self.t2l = customtkinter.StringVar()
            self.t3l = customtkinter.StringVar()
            self.t1r = customtkinter.StringVar()
            self.t2r = customtkinter.StringVar()
            self.flag = int("0")
            self.t3r = customtkinter.StringVar()
            self.radio_var = tkinter.IntVar(value=0)

            # Create entry widget
            customtkinter.CTkLabel(self, text="Desired Position:").grid(row=0, column=0, columnspan=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, text="X:").grid(row=1, column=0, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.X_var).grid(row=1, column=1, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Y:").grid(row=2, column=0, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.Y_var).grid(row=2, column=1, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Z:").grid(row=3, column=0, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.Z_var).grid(row=3, column=1, padx=10, pady=5)
            
            customtkinter.CTkLabel(self, text="Solution 1").grid(row=0, column=2,columnspan=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, text="Angle 1:").grid(row=1, column=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.t1l).grid(row=1, column=3, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Angle 2:").grid(row=2, column=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.t2l).grid(row=2, column=3, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Angle 3:").grid(row=3, column=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.t3l).grid(row=3, column=3, padx=10, pady=5)
            
            customtkinter.CTkLabel(self, text="Solution 2").grid(row=0, column=4,columnspan=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, text="Angle 1:").grid(row=1, column=4, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.t1r).grid(row=1, column=5, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Angle 2:").grid(row=2, column=4, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.t2r).grid(row=2, column=5, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Angle 3:").grid(row=3, column=4, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.t3r).grid(row=3, column=5, padx=10, pady=5)
            
            
            
            

            # Update the sum in real-time
            self.update_sum()
            
            customtkinter.CTkButton(self, text="Back to Main", command=self.back_to_main).grid(row=4, column=0, columnspan=2, pady=10)
            
            # Bind the <FocusOut> event to update the sum when focus is lost from any entry
            self.bind('<FocusOut>', lambda event: self.update_sum())
            
            
            customtkinter.CTkButton(self, text="Clear", command=self.clear).grid(row=4, column=6, columnspan=4, pady=8)
            customtkinter.CTkButton(self, text="Move Solution 1", command=self.move1).grid(row=4, column=2, columnspan=2, pady=8)
            customtkinter.CTkButton(self, text="Move Solution 2", command=self.move2).grid(row=4, column=4, columnspan=2, pady=8)
            
            customtkinter.CTkLabel(self, text="Joystick:").grid(row=0, column=6,columnspan=4, padx=10, pady=5)
            customtkinter.CTkButton(self, text="X +", command=self.move1x).grid(row=1, column=6, columnspan=1, pady=8)
            customtkinter.CTkButton(self, text="X -", command=self.move2x).grid(row=1, column=8, columnspan=1, pady=8)

            customtkinter.CTkButton(self, text="Y +", command=self.move1y).grid(row=2, column=6, columnspan=1, pady=8)
            customtkinter.CTkButton(self, text="Y -", command=self.move2y).grid(row=2, column=8, columnspan=1, pady=8)

            customtkinter.CTkButton(self, text="Z +", command=self.move1z).grid(row=3, column=6, columnspan=1, pady=8)
            customtkinter.CTkButton(self, text="Z -", command=self.move2z).grid(row=3, column=8, columnspan=1, pady=8)


            
            self.label_radio_group = customtkinter.CTkLabel(master=self, text="Gripper Status:")
            self.label_radio_group.grid(row=0, column=10, columnspan=2, padx=10, pady=10, sticky="")
            self.radio_button_1 = customtkinter.CTkRadioButton(master=self,text="Closed", variable=self.radio_var, value=0)
            self.radio_button_1.grid(row=1, column=10, pady=10, padx=20, sticky="n")
            self.radio_button_2 = customtkinter.CTkRadioButton(master=self,text="Open", variable=self.radio_var, value=1)
            self.radio_button_2.grid(row=2, column=10, pady=10, padx=20, sticky="n")
            
            # Bind the callback function to the variable
            self.radio_var.trace_add("write", self.radio_button_callback)

    def radio_button_callback(self, *args):
            # This function will be called whenever the radio button selection changes
            selected_value = self.radio_var.get()
            print("Selected Value:", selected_value)
            
        


    def update_sum(self):
            try:
                X = self.X_var.get() 
                Y = self.Y_var.get()
                Z = self.Z_var.get()
                # Initialize these attributes
                self.t1_L = 0.0
                self.t2_L = 0.0
                self.t3_L = 0.0
                self.t1_R = 0.0
                self.t2_R = 0.0
                self.t3_R = 0.0
                self.flag = int('0')

                if X != 0 and Y != 0 and Z != 0:
                  
                    
                    q =IK3DOF([X,Y,Z])
                    t1_L = np.degrees(q[0])
                    t2_L = np.degrees(q[1])
                    t3_L = np.degrees(q[2])

                    # Update the class attributes
                    self.t1_L = t1_L
                    self.t2_L = t2_L
                    self.t3_L = t3_L                        

                    t1_R = np.degrees(q[3])
                    t2_R = np.degrees(q[4])
                    t3_R = np.degrees(q[5])

                     # Update the class attributes
                    self.t1_R = t1_R
                    self.t2_R = t2_R
                    self.t3_R = t3_R
                    

                        # Update the sum label
                    self.t1l.set(f"{t1_L:.2f}")
                    self.t2l.set(f"{t2_L:.2f}")
                    self.t3l.set(f"{t3_L:.2f}")
                    self.t1r.set(f"{t1_R:.2f}")
                    self.t2r.set(f"{t2_R:.2f}")
                    self.t3r.set(f"{t3_R:.2f}")

                    



            except ValueError:
                # Handle the case where the user enters non-numeric values
                self.sum_var.set("Invalid Input")
            
    def clear(self):
        # Clear the input of the angles
            self.X_var.set("0.0")
            self.Y_var.set("0.0")
            self.Z_var.set("0.0")

            # Clear the sum label
            self.sum_var.set("0.0")
        
    def move1(self):
        # Clear the input of the angles
            t1 = self.t1_L
            t2 =self.t2_L + math.radians(180)
            t3 =self.t3_L
            self.flag = 1
            # Check if input values are within valid ranges
            if -350 <= t1 <= 350 and 0 <= t2 <= 180 and 0 <= t3 <= 360:
                Angle_Plot(t1,t2,t3)
                customtkinter.CTkLabel(self, text="Correct Workspace").grid(row=4, column=9,columnspan=2, padx=10, pady=5)
                test_serial(arduino, t1,t2,t3)
            else:
                customtkinter.CTkLabel(self, text="Out  of  Workspace").grid(row=4, column=9,columnspan=2, padx=10, pady=5)  
 
  
    
    def move2(self):
        # Clear the input of the angles
            t1 = self.t1_R
            t2 =self.t2_R
            t3 =self.t3_R
            self.flag = 2
            # Check if input values are within valid ranges
            if -350 <= t1 <= 350 and 0 <= t2 <= 180 and 0 <= t3 <= 360:
                Angle_Plot(t1,t2,t3)
                customtkinter.CTkLabel(self, text="Correct Workspace").grid(row=4, column=9,columnspan=2, padx=10, pady=5)
                test_serial(arduino, t1,t2,t3)
            else:
                customtkinter.CTkLabel(self, text="Out  of  Workspace").grid(row=4, column=9,columnspan=2, padx=10, pady=5)  
             
    def move1x(self):
        xplus = self.X_var.get() + 0.1
        xplus = np.round(xplus, 2)
        self.X_var.set(xplus)
        self.update_sum( )
        self.flag = 1
        
    def move2x(self):
        xminus = self.X_var.get() - 0.1
        xminus = np.round(xminus, 2)
        self.X_var.set(xminus)
        self.update_sum( )

    def move1y(self):
        yplus = self.Y_var.get() + 0.1
        yplus = np.round(yplus, 2)
        self.Y_var.set(yplus)
        self.update_sum( )

    def move2y(self):
        yminus = self.Y_var.get() - 0.1
        yminus = np.round(yminus, 2)
        self.Y_var.set(yminus)
        self.update_sum( )

    def move1z(self):
        zplus = self.Z_var.get() + 0.1
        zplus = np.round(zplus, 2)
        self.Z_var.set(zplus)
        self.update_sum( )
  
    def move2z(self):
        zminus = self.Z_var.get() - 0.1
        zminus = np.round(zminus, 2)
        self.Z_var.set(zminus)
        self.update_sum( )



    def back_to_main(self):
            # Destroy the current window to go back to the main window
            self.destroy()
            app.deiconify()

class ForwardVelocitiesWindow(customtkinter.CTkToplevel):
    def __init__(self,parent):
            super().__init__(parent)

            
            self.title("Forward  Velocities")
            self.q1_var = customtkinter.DoubleVar()
            self.q2_var = customtkinter.DoubleVar()
            self.q3_var = customtkinter.DoubleVar()
            self.q1dot_var = customtkinter.DoubleVar()
            self.q2dot_var = customtkinter.DoubleVar()
            self.q3dot_var = customtkinter.DoubleVar()
            self.Vx = customtkinter.StringVar()
            self.Vy = customtkinter.StringVar()
            self.Vz = customtkinter.StringVar()
            self.Wx = customtkinter.StringVar()
            self.Wy = customtkinter.StringVar()
            self.Wz = customtkinter.StringVar()
            
            
            self.sum_var = customtkinter.DoubleVar()
            self.frame2 = customtkinter.StringVar()
            self.radio_var = tkinter.IntVar(value=0)

            # Create entry widget
            customtkinter.CTkLabel(self, text="Input").grid(row=0, column=0,columnspan = 2, padx=10, pady=5)
            customtkinter.CTkLabel(self, text="q1:").grid(row=1, column=0, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.q1_var).grid(row=1, column=1, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="q2:").grid(row=2, column=0, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.q2_var).grid(row=2, column=1, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="q3:").grid(row=3, column=0, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.q3_var).grid(row=3, column=1, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="q1_dot:").grid(row=4, column=0, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.q1dot_var).grid(row=4, column=1, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="q2_dot:").grid(row=5, column=0, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.q2dot_var).grid(row=5, column=1, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="q3_dot:").grid(row=6, column=0, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.q3dot_var).grid(row=6, column=1, padx=10, pady=5)
            
            customtkinter.CTkLabel(self, text="Velocities").grid(row=0, column=2,columnspan = 2, padx=10, pady=5)
            customtkinter.CTkLabel(self, text="Vx:").grid(row=1, column=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.Vx).grid(row=1, column=3, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Vy:").grid(row=2, column=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.Vy).grid(row=2, column=3, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Vz:").grid(row=3, column=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.Vz).grid(row=3, column=3, padx=10, pady=5)
            
            customtkinter.CTkLabel(self, text="Wx:").grid(row=4, column=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.Wx).grid(row=4, column=3, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Wy:").grid(row=5, column=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.Wy).grid(row=5, column=3, padx=10, pady=5)

            customtkinter.CTkLabel(self, text="Wz:").grid(row=6, column=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, textvariable=self.Wz).grid(row=6, column=3, padx=10, pady=5)
            
            # Display the real-time sum
            customtkinter.CTkLabel(self, text="Jacobian:").grid(row=0, column=5,columnspan=3, padx=10, pady=5)
            #customtkinter.CTkLabel(self, textvariable=self.sum_var).grid(row=1, column=4, padx=10, pady=5)
            
            # Update the sum in real-time
            self.update_sum()

            
            
            customtkinter.CTkButton(self, text="Back to Main", command=self.back_to_main).grid(row=7, column=0, columnspan=2, pady=10)
            
            # Bind the <FocusOut> event to update the sum when focus is lost from any entry
            self.bind('<FocusOut>', lambda event: self.update_sum())

            customtkinter.CTkButton(self, text="Clear", command=self.clear).grid(row=7, column=3, columnspan=3, pady=8)
            

    def update_sum(self):
        try:
                q1 = self.q1_var.get() 
                q2 = self.q2_var.get()
                q3 = self.q3_var.get()
                q1_dot = self.q1dot_var.get() 
                q2_dot = self.q2dot_var.get()
                q3_dot = self.q3dot_var.get()
                

                t1 =math.radians(q1)
                t2 =math.radians(q2)
                t3 =math.radians(q3)
                
                pi =(math.radians(90))


                L1 = 15
                L2 = 22
                L3 = -6.5
                L4 = 18
                
            

                # Calculate the sum of angles
                #total_sum = float(angle1) + float(angle2) + float(angle3)

                A1 = dh_matrix(t1, L1, 0, pi)
                A2 = dh_matrix(t2, 0, L2, 0)
                A3 = dh_matrix(t3,L3,L4, 0)

                T02 = A1@A2
                T03 = A1@A2@A3
                
                Jsubs = GetJacobian_3('R','R','R',A1,T02,T03)
                
                             
                #rounded_matrix = np.where(np.abs(total_sum) < 1e-10, 0, total_sum)
                Jacobian = np.round(Jsubs, 2)
                
                q_dot = np.row_stack([q1_dot, q2_dot ,q3_dot])
                xi = Jacobian@q_dot
                
               
                
                
                print(Jacobian)

                
            
                    
               
            # Extract the scalar value (1, 4) from the matrix
                Vx = xi[0, 0]
                Vy = xi[1, 0]
                Vz = xi[2, 0]
                Wx = xi[3,0]
                Wy = xi[4,0]
                Wz= xi[5,0]
    

                # Update the sum label
                self.Vx.set(f"{Vx:.2f}")
                self.Vy.set(f"{Vy:.2f}")
                self.Vz.set(f"{Vz:.2f}")
                self.Wx.set(f"{Wx:.2f}")
                self.Wy.set(f"{Wy:.2f}")
                self.Wz.set(f"{Wz:.2f}")
            
            
                
                labels =[]
                      #Inside your function or method
                for i in range(6):
                    for j in range(3):
                            value = np.array([])
                            value = Jacobian[i][j]
                            label = customtkinter.CTkLabel(self, text=value)
                            label.grid(row=i + 1, column=j + 5, padx=14, pady=5)
                            labels.append(label)
                
        
        except ValueError:
                # Handle the case where the user enters non-numeric values
                self.sum_var.set("Invalid Input")
                
    
    def clear(self):
        # Clear the input of the angles
            self.q1_var.set("0.0")
            self.q2_var.set("0.0")
            self.q3_var.set("0.0")
            self.q1dot_var.set("0.0")
            self.q2dot_var.set("0.0")
            self.q3dot_var.set("0.0")
            self.Vx.set("0.0")
            self.Vy.set("0.0")
            self.Vz.set("0.0")
            self.Wx.set("0.0")
            self.Wy.set("0.0")
            self.Wz.set("0.0")

            
        
    def move(self):
        # Clear the input of the angles
            self.q1_var.set("90")
            self.q2_var.set("90")
            self.q3_var.set("90")
            self.q1dot_var.set("90")
            self.q2dot_var.set("90")
            self.q3dot_var.set("90")

            # Clear the sum label
            self.sum_var.set("540")



    def back_to_main(self):
            # Destroy the current window to go back to the main window
            self.destroy()
            app.deiconify()

class InverseVelocitiesWindow(customtkinter.CTkToplevel):
    def __init__(self,parent):
                super().__init__(parent)

                
                self.title("Inverse Velocities")
                self.q1_var = customtkinter.DoubleVar()
                self.q2_var = customtkinter.DoubleVar()
                self.q3_var = customtkinter.DoubleVar()
                self.Vx_var = customtkinter.DoubleVar()
                self.Vy_var = customtkinter.DoubleVar()
                self.Vz_var = customtkinter.DoubleVar()
                self.Wx_var = customtkinter.DoubleVar()
                self.Wy_var = customtkinter.DoubleVar()
                self.Wz_var = customtkinter.DoubleVar()
                self.sum_var = customtkinter.StringVar()
                self.radio_var = tkinter.IntVar(value=0)
                self.Q1DOT = customtkinter.StringVar()
                self.Q2DOT = customtkinter.StringVar()
                self.Q3DOT = customtkinter.StringVar()

                # Create entry widget
                customtkinter.CTkLabel(self, text="q1:").grid(row=0, column=0, padx=10, pady=5)
                customtkinter.CTkEntry(self, textvariable=self.q1_var).grid(row=0, column=1, padx=10, pady=5)

                customtkinter.CTkLabel(self, text="q2:").grid(row=1, column=0, padx=10, pady=5)
                customtkinter.CTkEntry(self, textvariable=self.q2_var).grid(row=1, column=1, padx=10, pady=5)

                customtkinter.CTkLabel(self, text="q3:").grid(row=2, column=0, padx=10, pady=5)
                customtkinter.CTkEntry(self, textvariable=self.q3_var).grid(row=2, column=1, padx=10, pady=5)

                customtkinter.CTkLabel(self, text="Vx:").grid(row=0, column=2, padx=10, pady=5)
                customtkinter.CTkEntry(self, textvariable=self.Vx_var).grid(row=0, column=3, padx=10, pady=5)

                customtkinter.CTkLabel(self, text="Vy:").grid(row=1, column=2, padx=10, pady=5)
                customtkinter.CTkEntry(self, textvariable=self.Vy_var).grid(row=1, column=3, padx=10, pady=5)

                customtkinter.CTkLabel(self, text="Vz:").grid(row=2, column=2, padx=10, pady=5)
                customtkinter.CTkEntry(self, textvariable=self.Vz_var).grid(row=2, column=3, padx=10, pady=5)

                customtkinter.CTkLabel(self, text="Wx:").grid(row=3, column=2, padx=10, pady=5)
                customtkinter.CTkEntry(self, textvariable=self.Wx_var).grid(row=3, column=3, padx=10, pady=5)

                customtkinter.CTkLabel(self, text="Wy:").grid(row=4, column=2, padx=10, pady=5)
                customtkinter.CTkEntry(self, textvariable=self.Wy_var).grid(row=4, column=3, padx=10, pady=5)

                customtkinter.CTkLabel(self, text="Wz:").grid(row=5, column=2, padx=10, pady=5)
                customtkinter.CTkEntry(self, textvariable=self.Wz_var).grid(row=5, column=3, padx=10, pady=5)
                
                customtkinter.CTkLabel(self, text="Vx:").grid(row=0, column=4, padx=10, pady=5)
                customtkinter.CTkLabel(self, textvariable=self.sum_var).grid(row=0, column=5, padx=10, pady=5)

                customtkinter.CTkLabel(self, text="q1_dot:").grid(row=0, column=4, padx=10, pady=5)
                customtkinter.CTkLabel(self, textvariable=self.Q1DOT).grid(row=0, column=5, padx=10, pady=5)

                customtkinter.CTkLabel(self, text="q2_dot:").grid(row=1, column=4, padx=10, pady=5)
                customtkinter.CTkLabel(self, textvariable=self.Q2DOT).grid(row=1, column=5, padx=10, pady=5)
                
                customtkinter.CTkLabel(self, text="q3_dot:").grid(row=2, column=4, padx=10, pady=5)
                customtkinter.CTkLabel(self, textvariable=self.Q3DOT).grid(row=2, column=5, padx=10, pady=5)

               
                
                # Update the sum in real-time
                self.update_sum()
                
                customtkinter.CTkButton(self, text="Back to Main", command=self.back_to_main).grid(row=4, column=0, columnspan=2, pady=10)
                
                # Bind the <FocusOut> event to update the sum when focus is lost from any entry
                self.bind('<FocusOut>', lambda event: self.update_sum())

                customtkinter.CTkButton(self, text="Clear", command=self.clear).grid(row=5, column=0, columnspan=2, pady=8)
                

    def update_sum(self):
            try:
                    q1 = self.q1_var.get() 
                    q2 = self.q2_var.get()
                    q3 = self.q3_var.get()
                    Vx= self.Vx_var.get() 
                    Vy= self.Vy_var.get()
                    Vz= self.Vz_var.get()
                    Wx= self.Wx_var.get() 
                    Wy= self.Wy_var.get()
                    Wz= self.Wz_var.get()
                    
                    
                    t1 =math.radians(q1)
                    t2 =math.radians(q2)
                    t3 =math.radians(q3)
                    
                    pi =(math.radians(90))


                    L1 = 15
                    L2 = 22
                    L3 = 6.5
                    L4 = 18
                    
                

                    # Calculate the sum of angles
                    #total_sum = float(angle1) + float(angle2) + float(angle3)

                    A1 = dh_matrix(t1, L1, 0, pi)                   
                    A2 = dh_matrix(t2, 0, L2, 0)
                    A3 = dh_matrix(t3,L3,L4, 0)

                    T02 = A1@A2
                    T03 = A1@A2@A3
                    
                    Jsubs = GetJacobian_3('R','R','R',A1,T02,T03)
            
                            
                    #rounded_matrix = np.where(np.abs(total_sum) < 1e-10, 0, total_sum)
                    Jacobian = np.round(Jsubs, 3)
                    Jinv = JacobianConfig(Jacobian)
                    xi = np.row_stack([Vx,Vy,Vz,Wx,Wy,Wz])
                    q_dot = Jinv@xi              

                    
                     # Extract the scalar value (1, 4) from the matrix
                    Q1DOT = q_dot[0, 0]
                    Q2DOT = q_dot[1, 0]
                    Q3DOT = q_dot[2, 0]
                           

                    # Update the sum label
                    self.Q1DOT.set(f"{Q1DOT:.2f}")
                    self.Q2DOT.set(f"{Q2DOT:.2f}")
                    self.Q3DOT.set(f"{Q3DOT:.2f}")
                    

            except ValueError:
                    # Handle the case where the user enters non-numeric values
                    self.sum_var.set("Invalid Input")
            
    def clear(self):
            # Clear the input of the angles
                self.q1_var.set("0.0")
                self.q2_var.set("0.0")
                self.q3_var.set("0.0")
                self.Vx_var.set("0.0")
                self.Vy_var.set("0.0")
                self.Vz_var.set("0.0")
                self.Wx_var.set("0.0")
                self.Wy_var.set("0.0")
                self.Wz_var.set("0.0")

                # Clear the sum label
                self.sum_var.set("0.0")
            
    def move(self):
            # Clear the input of the angles
                self.q1_var.set("90")
                self.q2_var.set("90")
                self.q3_var.set("90")
                self.Vx_var.set("90")
                self.Vy_var.set("90")
                self.Vz_var.set("90")
                self.Wx_var.set("90")
                self.Wy_var.set("90")
                self.Wz_var.set("90")

                # Clear the sum label
                self.sum_var.set("810")



    def back_to_main(self):
                # Destroy the current window to go back to the main window
                self.destroy()
                app.deiconify()

class TrajectoriesWindow(customtkinter.CTkToplevel):
    def __init__(self,parent):
            super().__init__(parent)

            
            self.title("Geometric Forms")
            self.Circle_var = customtkinter.DoubleVar()
            self.RectangleWidth_var = customtkinter.DoubleVar()
            self.RectangleHeight_var = customtkinter.DoubleVar()
            self.Triangle_var = customtkinter.DoubleVar()
            self.sum_var = customtkinter.StringVar()
            self.radio_var = tkinter.IntVar(value=0)

            # Create entry widget
            customtkinter.CTkLabel(self, text="Circle:").grid(row=0, column=0, columnspan=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, text="Radius:").grid(row=1, column=0, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.Circle_var).grid(row=1, column=1, padx=10, pady=5)
            
            customtkinter.CTkLabel(self, text="Rectangle:").grid(row=0, column=2,  columnspan=2,padx=10, pady=5)
            customtkinter.CTkLabel(self, text="Width:").grid(row=1, column=2, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.RectangleWidth_var).grid(row=1, column=3, padx=10, pady=5)
            customtkinter.CTkLabel(self, text="Height:").grid(row=2, column=2, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.RectangleHeight_var).grid(row=2, column=3, padx=10, pady=5)
            
            customtkinter.CTkLabel(self, text="Triangle:").grid(row=0, column=4, columnspan=2, padx=10, pady=5)
            customtkinter.CTkLabel(self, text="Large:").grid(row=1, column=4, padx=10, pady=5)
            customtkinter.CTkEntry(self, textvariable=self.Triangle_var).grid(row=1, column=5, padx=10, pady=5)

                        
        
            # Update the sum in real-time
            self.update_sum()
            
            customtkinter.CTkButton(self, text="Back to Main", command=self.back_to_main).grid(row=4, column=0, columnspan=2, pady=10)
            
            # Bind the <FocusOut> event to update the sum when focus is lost from any entry
            self.bind('<FocusOut>', lambda event: self.update_sum())

            customtkinter.CTkButton(self, text="Clear", command=self.clear).grid(row=4, column=2, columnspan=2, pady=8)
            customtkinter.CTkButton(self, text="Move Rectangle", command=self.moverectangle).grid(row=3, column=2, columnspan=2, pady=8)
            customtkinter.CTkButton(self, text="Move Circle", command=self.movecircle).grid(row=3, column=0, columnspan=2, pady=8)
            customtkinter.CTkButton(self, text="Move Triangle", command=self.movetriangle).grid(row=3, column=4, columnspan=2, pady=8)
            
            self.label_radio_group = customtkinter.CTkLabel(master=self, text="Gripper Status:")
            self.label_radio_group.grid(row=0, column=6, columnspan=2, padx=10, pady=10, sticky="")
            self.radio_button_1 = customtkinter.CTkRadioButton(master=self,text="Close", variable=self.radio_var, value=0)
            self.radio_button_1.grid(row=1, column=6, pady=10, padx=20, sticky="n")
            self.radio_button_2 = customtkinter.CTkRadioButton(master=self,text="Open", variable=self.radio_var, value=1)
            self.radio_button_2.grid(row=2, column=6, pady=10, padx=20, sticky="n")
            
            # Bind the callback function to the variable
            self.radio_var.trace_add("write", self.radio_button_callback)

    def radio_button_callback(self, *args):
            # This function will be called whenever the radio button selection changes
            selected_value = self.radio_var.get()
            print("Selected Value:", selected_value)
            
        


    def update_sum(self):
            try:
                Circle = self.Circle_var.get() 
                RectangleH = self.RectangleHeight_var.get()
                RectangleW = self.RectangleWidth_var.get()
                Triangle = self.Triangle_var.get()
                

                # Calculate the sum of angles
                total_sum = float(Circle) + float(RectangleH) + float(RectangleW)+ float(Triangle)

                # Update the sum label
                self.sum_var.set(f"{total_sum:.2f}")

            except ValueError:
                # Handle the case where the user enters non-numeric values
                self.sum_var.set("Invalid Input")
        
    def clear(self):
        # Clear the input of the angles
            self.Circle_var.set("0.0")
            self.RectangleHeight_var.set("0.0")
            self.RectangleWidth_var.set("0.0")
            self.Triangle_var.set("0.0")

            # Clear the sum label
            self.sum_var.set("0.0")
        
    def moverectangle(self):
        # Clear the input of the angles
            H = self.RectangleHeight_var.get()
            W = self.RectangleWidth_var.get()
            
            plotrectangle(W,H)
            

    def movecircle(self):
        # Clear the input of the angles
            Circle = self.Circle_var.get() 

            plotcircle(Circle, arduino)
    
    def movetriangle(self):
        # Clear the input of the angles
            
            L = self.Triangle_var.get()
            plottriangle(L)

            # Clear the sum label



    def back_to_main(self):
            # Destroy the current window to go back to the main window
            self.destroy()
            app.deiconify()
   
if __name__ == "__main__":
    app = App()
    
    app.mainloop()