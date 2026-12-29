from .state import Vehicle, Vehicle_Spec, Vehicle_State
import math

def normalize_angle(angle: float) -> float:
    # Normalize an angle to the range [-pi, pi)
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    # Handle the edge case where wrapped is exactly pi 
    if wrapped >= math.pi:
        wrapped -= 2.0 * math.pi
    return wrapped
    
def Vehicle_control(vehicle: Vehicle, acceleration: float, steering_rad: float, dt: float) -> Vehicle:
    
    #Ensure dt is positive
    if dt <= 0 or dt == math.inf or dt == -math.inf or math.isnan(dt):
        raise ValueError("Time step dt must be positive.")
      
    # Ensure acceleration is within limits
    if  acceleration <= vehicle.spec.max_decel:
        acceleration = vehicle.spec.max_decel
    elif acceleration > vehicle.spec.max_accel:
        acceleration = vehicle.spec.max_accel

    # Ensure steering rad is within limits
    delta= steering_rad - vehicle.state.steering_rad
    if delta > vehicle.spec.max_steering_rate *dt:
        delta = vehicle.spec.max_steering_rate * dt
    elif delta < -vehicle.spec.max_steering_rate * dt:
        delta = -vehicle.spec.max_steering_rate * dt
    
    new_steering_rad= vehicle.state.steering_rad + delta
    if new_steering_rad > vehicle.spec.max_steering_rad:
        new_steering_rad = vehicle.spec.max_steering_rad
    elif new_steering_rad < -vehicle.spec.max_steering_rad:
        new_steering_rad = -vehicle.spec.max_steering_rad   
    
    # Update position and yaw based on RK4 integration,
    def _derivatives(state,a):
        x, y, yaw, v, steering_rad = state
        dx = v * math.cos(yaw)
        dy = v * math.sin(yaw)
        dyaw = v * math.tan(steering_rad) / vehicle.spec.wheel_base
        dv = a
        return dx, dy, dyaw, dv
    k1_x, k1_y, k1_yaw, k1_v = _derivatives((vehicle.state.x, vehicle.state.y, vehicle.state.yaw, vehicle.state.velocity, new_steering_rad), acceleration)
    k2_x, k2_y, k2_yaw, k2_v = _derivatives((vehicle.state.x + 0.5 * dt * k1_x, vehicle.state.y + 0.5 * dt * k1_y, vehicle.state.yaw + 0.5 * dt * k1_yaw, vehicle.state.velocity + 0.5 * dt * k1_v, new_steering_rad), acceleration)
    k3_x, k3_y, k3_yaw, k3_v = _derivatives((vehicle.state.x + 0.5 * dt * k2_x, vehicle.state.y + 0.5 * dt * k2_y, vehicle.state.yaw + 0.5 * dt * k2_yaw, vehicle.state.velocity + 0.5 * dt * k2_v, new_steering_rad), acceleration)
    k4_x, k4_y, k4_yaw, k4_v = _derivatives((vehicle.state.x + dt * k3_x, vehicle.state.y + dt * k3_y, vehicle.state.yaw + dt * k3_yaw, vehicle.state.velocity + dt * k3_v, new_steering_rad), acceleration)
    # Update vehicle state
    vehicle.state.x = vehicle.state.x + (dt / 6.0) * (k1_x + 2 * k2_x + 2 * k3_x + k4_x)
    vehicle.state.y = vehicle.state.y + (dt / 6.0) * (k1_y + 2 * k2_y + 2 * k3_y + k4_y)
    vehicle.state.yaw = normalize_angle(vehicle.state.yaw + (dt / 6.0) * (k1_yaw + 2 * k2_yaw + 2 * k3_yaw + k4_yaw))
    new_velocity = vehicle.state.velocity + (dt / 6.0) * (k1_v + 2 * k2_v + 2 * k3_v + k4_v)
    if new_velocity < 0:
        new_velocity = 0.0
    elif new_velocity > vehicle.spec.max_velocity:
        new_velocity = vehicle.spec.max_velocity
    vehicle.state.velocity = new_velocity
    vehicle.state.steering_rad = new_steering_rad
    vehicle.state.timestamp += dt
    return vehicle

 