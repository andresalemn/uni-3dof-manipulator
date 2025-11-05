import numpy as np
import matplotlib.pyplot as plt
from roboticstoolbox import RevoluteDH,SerialLink
import roboticstoolbox as pck
import roboticstoolbox as rtb


def FK(T1,T2,T3):  
    d = -6.5
    l1 = 15
    l2 = 22
    l3 = 18

    L1 = RevoluteDH(d=l1, a=0, alpha=np.pi/2)
    L2 = RevoluteDH(d=0, a=l2, alpha=0)
    L3 = RevoluteDH(d=d, a=l3, alpha=0)

    robot = pck.SerialLink([L1, L2, L3])

    q = [np.deg2rad(T1), np.deg2rad(T2), np.deg2rad(T3)]
    robot.plot(q)