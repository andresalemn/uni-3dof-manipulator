import numpy as np

def XYZ_E(T):
    r11, r12, r13 = T[0, 0], T[0, 1], T[0, 2]
    r21, r22, r23 = T[1, 0], T[1, 1], T[1, 2]
    r31, r32, r33 = T[2, 0], T[2, 1], T[2, 2]

    Matriz_Rotacion = np.array([[r11, r12, r13], [r21, r22, r23], [r31, r32, r33]])

        # Initialize Euler_angle
    Euler_angle  = np.array([[0, 0, 0]])

    # Caso 1 (2 soluciones)
    if (r13>=1.1 or r13<=.9) and (r13>=-1.1 or r13<=-.9):
        Phi_A = np.arctan2(-r23, r33)
        Theta_A = np.arctan2(r13, np.sqrt(1 - r13**2))
        Gamma_A = np.arctan2(-r12, r11)

        Phi_B = np.arctan2(r23, -r33)
        Theta_B = np.arctan2(r13, -np.sqrt(1 - r13**2))
        Gamma_B = np.arctan2(-r12, -r11)

        Phi_A = np.degrees(Phi_A)
        Theta_A = np.degrees(Theta_A)
        Gamma_A = np.degrees(Gamma_A)
        Phi_B = np.degrees(Phi_B)
        Theta_B = np.degrees(Theta_B)
        Gamma_B = np.degrees(Gamma_B)

        Euler_angle = np.array([[Phi_A, Theta_A, Gamma_A], [Phi_B, Theta_B, Gamma_B]])

    # Caso 2 (1 solucion)
    elif 1.1 > r13 > 0.9:
        Phi_A = 0
        Theta_A = np.pi/2
        Gamma_A = np.arctan2(r21, r22)

        Phi_A = np.degrees(Phi_A)
        Theta_A = np.degrees(Theta_A)
        Gamma_A = np.degrees(Gamma_A)

        Euler_angle = np.array([[Phi_A, Theta_A, Gamma_A]])

    # Caso 3 (1 solucion)
    elif -1.1 < r13 < -0.9:
        Phi_A = 0
        Theta_A = -np.pi/2
        Gamma_A = -np.arctan2(-r21, r22)

        Phi_A = np.degrees(Phi_A)
        Theta_A = np.degrees(Theta_A)
        Gamma_A = np.degrees(Gamma_A)

        Euler_angle = np.array([[Phi_A, Theta_A, Gamma_A]])

    return Euler_angle

# Example usage:
# total_sum = ...  # Replace with your 3x3 transformation matrix
# Euler_angle = XYZ_E(total_sum)
# print(Euler_angle)
