import numpy as np

def JacobianConfig(J):
    r = np.linalg.matrix_rank(J)

    if r < 6:
        # q_dot = JL*xi
        f1 = np.linalg.inv(J.T @ J) @ J.T

    elif r > 6:
        # q_dot = JR*xi
        f1 = J.T @ np.linalg.inv(J @ J.T)

    elif r == 6:
        f1 = np.linalg.inv(J)

    elif r < min(J.shape):
        # in a singular configuration
        U, D, V = np.linalg.svd(J)
        f1 = np.round(V @ np.linalg.pinv(D) @ U.T, 2)

    return f1

# Example usage:
# J = your_Jacobian_matrix
# result = JacobianConfig(J)
