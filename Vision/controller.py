import numpy as np

class VisualServoController:
    """
    Proportional (P) controller that translates 2D pixel offsets into clamped 
    velocity commands (vx, vy) for drone alignment.
    """
    def __init__(self, kp: float = 0.002, max_speed: float = 0.4):
        self.kp = kp                # Proportional gain scaling factor
        self.max_speed = max_speed  # Maximum speed clamp (m/s)

    def compute_velocity(self, offset_x: int, offset_y: int) -> tuple[float, float]:
        """
        Computes forward/backward (vx) and left/right (vy) velocity components 
        based on distance from the camera frame center.
        """
        vx = np.clip(-offset_y * self.kp, -self.max_speed, self.max_speed)
        vy = np.clip(offset_x * self.kp, -self.max_speed, self.max_speed)
        return float(vx), float(vy)