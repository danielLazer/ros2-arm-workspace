import numpy as np


class ArmKinematics:
    def __init__(self):
        self.dh_params = [
            [0.0,   np.pi/2,  0.15,  0.0],
            [0.35,  0.0,      0.0,   0.0],
            [0.30,  0.0,      0.0,   0.0],
            [0.0,   np.pi/2,  0.0,   0.0],
            [0.0,  -np.pi/2,  0.0,   0.0],
            [0.0,   0.0,      0.08,  0.0],
        ]
        self.joint_limits = [
            (-np.pi,    np.pi),
            (-np.pi/2,  np.pi/2),
            (-np.pi/2,  np.pi/2),
            (-np.pi,    np.pi),
            (-np.pi/2,  np.pi/2),
            (-np.pi,    np.pi),
        ]

    def dh_transform(self, a, alpha, d, theta):
        return np.array([
            [np.cos(theta), -np.sin(theta)*np.cos(alpha),  np.sin(theta)*np.sin(alpha), a*np.cos(theta)],
            [np.sin(theta),  np.cos(theta)*np.cos(alpha), -np.cos(theta)*np.sin(alpha), a*np.sin(theta)],
            [0,              np.sin(alpha),                 np.cos(alpha),               d],
            [0,              0,                             0,                            1]
        ])

    def forward_kinematics(self, joint_angles):
        T = np.eye(4)
        for i, (a, alpha, d, theta_offset) in enumerate(self.dh_params):
            theta = joint_angles[i] + theta_offset
            T = T @ self.dh_transform(a, alpha, d, theta)
        position = T[:3, 3]
        rotation = T[:3, :3]
        return position, rotation, T

    def compute_jacobian(self, angles, delta=0.001):
        J = np.zeros((3, 6))
        current_pos, _, _ = self.forward_kinematics(angles)
        for i in range(6):
            angles_perturbed = angles.copy()
            angles_perturbed[i] += delta
            perturbed_pos, _, _ = self.forward_kinematics(angles_perturbed)
            J[:, i] = (perturbed_pos - current_pos) / delta
        return J

    def inverse_kinematics(self, target_pos, initial_angles=None,
                           max_iterations=1000, tolerance=0.001):
        if initial_angles is None:
            angles = np.zeros(6)
        else:
            angles = np.array(initial_angles, dtype=float)
        for iteration in range(max_iterations):
            current_pos, _, _ = self.forward_kinematics(angles)
            error = target_pos - current_pos
            error_magnitude = np.linalg.norm(error)
            if error_magnitude < tolerance:
                return angles, True, iteration
            J = self.compute_jacobian(angles)
            lambda_damp = 0.01
            delta_angles = J.T @ np.linalg.inv(
                J @ J.T + lambda_damp**2 * np.eye(3)
            ) @ error
            angles = angles + 0.5 * delta_angles
            for i, (lower, upper) in enumerate(self.joint_limits):
                angles[i] = np.clip(angles[i], lower, upper)
        return angles, False, max_iterations

    def check_joint_limits(self, angles):
        for i, (lower, upper) in enumerate(self.joint_limits):
            if angles[i] < lower or angles[i] > upper:
                return False, i
        return True, -1

    def test_solver(self):
        print("Testing forward kinematics...")
        home = np.zeros(6)
        pos, rot, T = self.forward_kinematics(home)
        print(f"Home position: x={pos[0]:.3f}, y={pos[1]:.3f}, z={pos[2]:.3f}")
        print("\nTesting inverse kinematics...")
        target = np.array([0.3, 0.1, 0.4])
        angles, success, iterations = self.inverse_kinematics(target)
        if success:
            print(f"IK solved in {iterations} iterations!")
            print(f"Joint angles (deg): {np.degrees(angles).round(1)}")
            verify_pos, _, _ = self.forward_kinematics(angles)
            error = np.linalg.norm(target - verify_pos)
            print(f"Position error: {error*1000:.2f}mm")
        else:
            print("IK failed to converge — target may be unreachable")


if __name__ == '__main__':
    solver = ArmKinematics()
    solver.test_solver()
