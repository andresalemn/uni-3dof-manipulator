import numpy as np

def GetJacobian_3(M1, M2, M3, T01, T02, T03):
    Z0 = np.array([0, 0, 1])
    Z1 = T01[:3, 2]
    Z2 = T02[:3, 2]

    O0 = np.zeros(3)
    O1 = T01[:3, 3]
    O2 = T02[:3, 3]
    O3 = T03[:3, 3]

    if M1 == 'R':
        Jv1 = np.cross(Z0, (O3 - O0))
        Jw1 = Z0
    else:
        Jv1 = Z0
        Jw1 = np.zeros(3)

    if M2 == 'R':
        Jv2 = np.cross(Z1, (O3 - O1))
        Jw2 = Z1
    else:
        Jv2 = Z1
        Jw2 = np.zeros(3)

    if M3 == 'R':
        Jv3 = np.cross(Z2, (O3 - O2))
        Jw3 = Z2
    else:
        Jv3 = Z2
        Jw3 = np.zeros(3)

    J_p1 = np.column_stack([Jv1, Jv2, Jv3])
    J_p2 = np.column_stack([Jw1, Jw2, Jw3])
    J_p = np.row_stack([J_p1,J_p2])
    
    
   

    J = np.round(J_p, 3)



    return J

# Example usage:
# T01, T02, T03 are 4x4 transformation matrices
# M1, M2, M3 are either 'R' for rotational or 'P' for prismatic joints
# J = GetJacobian_3(M1, M2, M3, T01, T02, T03)
# The function will print each row separately

