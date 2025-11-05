import numpy as np
import math



def IK3DOF(var):
    xc = var[0]
    yc = var[1]
    zc = var[2]
    
    d = 6.5
    L1 = 15
    L2 = 22
    L3 = 18

    # Left 1 case
    c3 = ((xc**2) + (yc**2) - (d**2) + ((zc-L1)**2) - (L2**2) - (L3**2))/(2*L2*L3)
    s3 = math.sqrt(1 - c3**2)

    s = -(zc - L1)
    r = math.sqrt(xc**2 + yc**2 - d**2)

    q1ax = math.atan2(yc, xc)
    q1ay = math.atan2(d, r)
    q1a_t = q1ax - q1ay

    q2a_t = (math.atan2(s, r)) - (math.atan2(L3*s3, L2 + (L3*c3))) #+ np.radians(180)
    q3a_t = math.atan2(s3, c3)

    t1_L = math.degrees(q1a_t)
    t2_L = math.degrees(q2a_t)
    t3_L = math.degrees(q3a_t)

     # Right 1 case
    q1_2ax = np.arctan2(yc, xc)
    q1_2ay = np.arctan2(-d, -r)
    q1a_2t = q1_2ax + q1_2ay

    qa_2t = np.arctan2((zc - L1), r) - np.arctan2(L3 * s3, L2 +(L3 * c3) )
    q2a_2t = qa_2t + np.radians(180)
    q3a_2t = np.arctan2(s3, c3)

    q = [q1a_t, q2a_t, q3a_t,q1a_2t,q2a_2t,q3a_2t]

    return q