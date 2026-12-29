import math
from models.bicycle_model import Vehicle_control
from models.state import Vehicle, Vehicle_Spec, Vehicle_State


def test_straight_constant_velocity():
    car = Vehicle(
        spec=Vehicle_Spec(),
        state=Vehicle_State(
            x=0.0,
            y=0.0,
            yaw=0.0,
            velocity=10.0,
            steering_rad=0.0,
            timestamp=0.0,
        ),
    )
    dt = 0.01

    for _ in range(100):
        car = Vehicle_control(car, acceleration=0.0, steering_rad=0.0, dt=dt)

    assert math.isclose(car.state.x, 10.0, rel_tol=1e-4, abs_tol=1e-4)
    assert math.isclose(car.state.y, 0.0, abs_tol=1e-7)
    assert math.isclose(car.state.yaw, 0.0, abs_tol=1e-7)
    assert math.isclose(car.state.timestamp, 1.0, abs_tol=1e-7)


def test_circular_turn_yaw_stays_normalized():
    steer = 0.35
    car = Vehicle(
        spec=Vehicle_Spec(),
        state=Vehicle_State(
            x=0.0,
            y=0.0,
            yaw=0.0,
            velocity=12.0,
            steering_rad=steer,
            timestamp=0.0,
        ),
    )
    dt = 0.01

    for _ in range(600):
        car = Vehicle_control(car, acceleration=0.0, steering_rad=steer, dt=dt)
        assert -math.pi <= car.state.yaw < math.pi

    assert math.isclose(car.state.timestamp, 6.0, abs_tol=1e-7)
