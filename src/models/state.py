from dataclasses import dataclass
import math

@dataclass(frozen=True)
class Vehicle_Spec:
    wheel_base: float = 2.7
    max_steering_rad: float = 0.55
    max_steering_rate: float = 1.2
    max_velocity: float = 30.0
    max_accel: float = 3.0
    max_decel: float = -6.0

@dataclass
class Vehicle_State:
    x : float
    y : float
    yaw : float
    velocity : float
    steering_rad : float
    timestamp : float = 0.0

@dataclass
class Vehicle:
    spec : Vehicle_Spec
    state : Vehicle_State

    def __post_init__(self):
            if not 0.0 <= self.state.velocity <= self.spec.max_velocity:
                raise ValueError("Velocity must be within the specified limits.")
            if not -self.spec.max_steering_rad <= self.state.steering_rad <= self.spec.max_steering_rad:
                raise ValueError("Steering rad must be within the specified limits.")
            if not self.state.timestamp >= 0.0:
                raise ValueError("Timestamp must be non-negative.")
            if not -math.pi <= self.state.yaw <= math.pi:
                raise ValueError("Yaw must be within the range [-pi, pi].")
            
car = Vehicle(spec=Vehicle_Spec(),
    state = Vehicle_State(x =0.0, y =0.0, yaw =0.0, velocity =0.0, steering_rad =0.0, timestamp =0.0))