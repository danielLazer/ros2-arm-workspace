import numpy as np

def dh_transform(self, a, alpha, d, theta):
    # DH transform matrix 
    return np.array([
        [np.cos(theta), -np.sin(theta)*np.cos(alpha),  np.sin(theta)*np.sin(alpha), a*np.cos(theta)],
        [np.sin(theta),  np.cos(theta)*np.cos(alpha), -np.cos(theta)*np.sin(alpha), a*np.sin(theta)],
        [0,              np.sin(alpha),                 np.cos(alpha),               d              ],
        [0,              0,                             0,                            1              ]
    ])
def forward_kinematics(self, joint_angles):
    # Creates a 4*4 identity matrix     
    T = np.eye(4)
    
    # Multiply through each joint's transformation
    for i, (a, alpha, d, theta_offset) in enumerate(self.dh_params):
        theta = joint_angles[i] + theta_offset
        T = T @ self.dh_transform(a, alpha, d, theta)
    # @ is python's matrix multiplier 

    position = T[:3, 3]           # last column, first 3 rows = x, y, z
    rotation = T[:3, :3]          # top left 3x3 = orientation matrix
    
    return position, rotation, T

    def inverse_kinematics(self, target_pos, initial_angles=None, 
                           max_iterations=1000, tolerance=0.001):
        
        if initial_angles is None:
            # Start from home position if no guess given
            angles = np.zeros(6)
        else:
            angles = np.array(initial_angles, dtype=float)
        
        for iteration in range(max_iterations):
            # Get current end effector position
            current_pos, _, _ = self.forward_kinematics(angles)
            
            # Error = how far we are from target
            error = target_pos - current_pos
            error_magnitude = np.linalg.norm(error)
            
            # If close enough stop iterating
            if error_magnitude < tolerance:
                return angles, True, iteration
            
            # Compute Jacobian numerically
            J = self.compute_jacobian(angles)
            
            # Damped least squares step (avoids singularities)
            lambda_damp = 0.01
            delta_angles = J.T @ np.linalg.inv(
                J @ J.T + lambda_damp**2 * np.eye(3)
            ) @ error
            
            # Update angles with small step
            step_size = 0.5
            angles = angles + step_size * delta_angles
            
            # Enforce joint limits
            for i, (lower, upper) in enumerate(self.joint_limits):
                angles[i] = np.clip(angles[i], lower, upper)
        
        # Failed to converge
        return angles, False, max_iterations

    def compute_jacobian(self, angles, delta=0.001):
        # Numerical Jacobian — perturb each joint slightly
        # and see how much the end effector moves
        J = np.zeros((3, 6))
        current_pos, _, _ = self.forward_kinematics(angles)
        
        for i in range(6):
            angles_perturbed = angles.copy()
            angles_perturbed[i] += delta
            perturbed_pos, _, _ = self.forward_kinematics(angles_perturbed)
            J[:, i] = (perturbed_pos - current_pos) / delta
        
        return J