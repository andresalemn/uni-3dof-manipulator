import numpy as np
import matplotlib.pyplot as plt
from roboticstoolbox import RevoluteDH,SerialLink
import roboticstoolbox as pck
import roboticstoolbox as rtb
from IK_3DOF import IK_3DOF
import math
from testSerial import test_serial
import time

def plotcircle(r, arduino):
    # Create robot model
    d = 6.5
    l1 = 15
    l2 = 22
    l3 = 18

    L1 = RevoluteDH(d=l1, a=0, alpha=-np.pi/2)
    L2 = RevoluteDH(d=0, a=l2, alpha=0)
    L3 = RevoluteDH(d=d, a=l3, alpha=0)

    robot = pck.SerialLink([L1, L2, L3])


    # Generate trajectory
    t = np.arange(0, 2 * np.pi, 0.25)
    r = 5
    x = 15 + np.sin(t) * r
    y = 15 + np.cos(t) * r


    # Plot the circle
    #plt.plot(x, y, np.zeros_like(x), 'b-', label='Circle')
    plt.plot(x, y,'b-', label='Circle')


    # Other settings for the plot
    plt.axis('equal')  # Equal aspect ratio
    plt.grid(True)
    plt.xlabel('X-axis')
    plt.ylabel('Y-axis')
    plt.title('Circle Plot')

    # Plot the robot and sphere at each point
    for i in range(len(t)):
        p = [x[i], y[i], 30]
        q = IK_3DOF(p)
        #print(q)
        angles_degrees = [math.degrees(angle) for angle in q]
        qAT, qBT, qCT = angles_degrees
        #print(qAT, qBT, qCT)
        test_serial(arduino, qAT, qBT, qCT)
        robot.plot(q, block=False)
        time.sleep(1)

    # Show the plot
    plt.show()

   
def plotrectangle(w,h):


    d = 6.5
    l1 = 15
    l2 = 22
    l3 = 18

    L1 = RevoluteDH(d=l1, a=0, alpha=-np.pi/2)
    L2 = RevoluteDH(d=0, a=l2, alpha=0)
    L3 = RevoluteDH(d=d, a=l3, alpha=0)

    robot = pck.SerialLink([L1, L2, L3])

    #Generate rectangle coordinates
    t = np.arange(0, 5, 0.15)
    length = h; #Length of the rectangle
    width = w;  #Width of the rectangle

    #Using a rectangle centered at (0,0)
    x_rect = np.array([-length/2, length/2, length/2, -length/2, -length/2])
    y_rect = np.array([-width/2, -width/2, width/2, width/2, -width/2])

    #Translate and rotate the rectangle
    theta = np.pi #Rotation angle in radians
    x_rect_rotated = x_rect * np.cos(theta) - y_rect * np.sin(theta);
    y_rect_rotated = x_rect * np.sin(theta) + y_rect * np.cos(theta);

    # Translate the rectangle to the desired position
    x_rect_translated = x_rect_rotated + 15; #Translate in x-direction
    y_rect_translated = y_rect_rotated + 15; #Translate in y-direction


    # Plot the rectangle
    plt.plot(x_rect_translated, y_rect_translated, 'b')

    # Other settings for the plot
    plt.axis('equal')  # Equal aspect ratio
    plt.grid(True)
    plt.xlabel('X-axis')
    plt.ylabel('Y-axis')
    plt.title('Rectangle Plot')



    # Plot the robot and sphere at each point
    for i in range(len(t)):
        p = [x_rect_translated[i], y_rect_translated[i], 0]
        q = IK_3DOF(p)
        robot.plot(q, block=False)
    plt.show()    

def plottriangle(large):
    d = 6.5
    l1 = 15
    l2 = 22
    l3 = 18

    L1 = RevoluteDH(d=l1, a=0, alpha=-np.pi/2)
    L2 = RevoluteDH(d=0, a=l2, alpha=0)
    L3 = RevoluteDH(d=d, a=l3, alpha=0)

    robot = pck.SerialLink([L1, L2, L3])

    #Generate triangle coordinates
    side_length = large # Length of each side of the equilateral triangle
    t = np.arange(0, 4, 0.15)
    #Using a rectangle centered at (0,0)
    x_triangle = np.array([0, side_length, side_length/2, 0])
    y_triangle = np.array([0, 0, np.sqrt(3)/2*side_length, 0])

    #Translate and rotate the rectangle
    theta = np.pi #Rotation angle in radians
    x_triangle_rotated= x_triangle * np.cos(theta) - y_triangle * np.sin(theta)
    y_triangle_rotated = x_triangle * np.sin(theta) + y_triangle * np.cos(theta)

    #Translate the triangle to the desired position
    x_triangle_translated = x_triangle_rotated + 15; # Translate in x-direction
    y_triangle_translated = y_triangle_rotated + 15; #Translate in y-direction

    # Plot the triangle
    #plt.plot(x, y, np.zeros_like(x), 'b-', label='Circle')
    plt.plot(x_triangle_translated,y_triangle_translated,'b-', label='Triangle')

    # Other settings for the plot
    plt.axis('equal')  # Equal aspect ratio
    plt.grid(True)
    plt.xlabel('X-axis')
    plt.ylabel('Y-axis')
    plt.title('Triangle Plot')



    # Plot the robot and sphere at each point
    for i in range(len(t)):
        p = [x_triangle_translated[i], y_triangle_translated[i], 0]
        q = IK_3DOF(p)
        robot.plot(q, block=False)
    plt.show()