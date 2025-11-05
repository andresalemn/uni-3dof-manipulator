import numpy as np
from roboticstoolbox import RevoluteDH, SerialLink,Link
import math

import roboticstoolbox as rp
#D-H Parameters [theta d a alpha offset]
import numpy as np
import roboticstoolbox as pck

    
def Angle_Plot(t1, t2, t3):
        # Robot parameters
        L1 = 15
        L2 = 22
        L3 = 6.5
        L4 = 18

        # DH parameters
        DH_params = [
            RevoluteDH( L1, 0, np.deg2rad(90)),
            RevoluteDH(0, L2, 0),
            RevoluteDH( -L3, L4, np.deg2rad(0))
        ]

        # Create the robot object
        robot = pck.SerialLink(DH_params)

        
       
        # Joint angles    
        joint_angles = np.array([np.deg2rad(t1), np.deg2rad(t2), np.deg2rad(t3)])

        # Plot the robot
        robot.plot(joint_angles)

 


