import numpy as np

def dh_matrix(theta, d, a, alpha):
    """
    Compute the Denavit-Hartenberg (DH) transformation matrix.

    Parameters:
    - theta: Joint angle in radians.
    - d: Link offset.
    - a: Link length.
    - alpha: Joint twist in radians.

    Returns:
    - F1: 4x4 DH transformation matrix.
    """
    F1 = np.array([
        [np.cos(theta), -np.sin(theta) * np.cos(alpha), np.sin(theta) * np.sin(alpha), a * np.cos(theta)],
        [np.sin(theta), np.cos(theta) * np.cos(alpha), -np.cos(theta) * np.sin(alpha), a * np.sin(theta)],
        [0, np.sin(alpha), np.cos(alpha), d],
        [0, 0, 0, 1]
    ])

    return F1

# Example usage:
# Provide values for theta, d, a, and alpha
# theta_val = ...
# d_val = ...
# a_val = ...
# alpha_val = ...

# Call the function
# result = dh_matrix(theta_val, d_val, a_val, alpha_val)
# print(result)
