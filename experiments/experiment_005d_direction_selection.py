
from vehicle import Driver
import math

driver = Driver()

timestep = int(driver.getBasicTimeStep())

lidar = driver.getDevice("Sick LMS 291")
lidar.enable(timestep)

AVOID_DISTANCE = 12.0
SAFE_DISTANCE = 5.0
SIDE_CLEARANCE = 5.0
STEERING_ANGLE = 0.2

# Keep the vehicle stationary during testing
driver.setCruisingSpeed(0.0)
driver.setBrakeIntensity(1.0)
driver.setSteeringAngle(0.0)

print("Experiment 005D - Autonomous direction selection")


def nearest_distance(readings):
    valid = [
        d for d in readings
        if math.isfinite(d) and d > 0
    ]

    return min(valid, default=float("inf"))


def choose_direction(left, front, right):

    if front <= SAFE_DISTANCE:
        return "EMERGENCY STOP", 0.0

    if front > AVOID_DISTANCE:
        return "STRAIGHT", 0.0

    if max(left, right) <= SIDE_CLEARANCE:
        return "STOP - BOTH SIDES BLOCKED", 0.0

    if left >= right:
        return "TURN LEFT", -STEERING_ANGLE

    return "TURN RIGHT", STEERING_ANGLE


last_print = -1.0

while driver.step() != -1:

    distances = lidar.getRangeImage()

    if len(distances) != 180 or any(
        math.isnan(d) or d <= 0 for d in distances
    ):
        continue

    left = nearest_distance(distances[:60])
    front = nearest_distance(distances[60:120])
    right = nearest_distance(distances[120:])

    decision, steering = choose_direction(
        left, front, right
    )

    current_time = driver.getTime()

    if current_time - last_print >= 1.0:

        print(
            f"Time: {current_time:.2f}s | "
            f"Left: {left:.2f} m | "
            f"Front: {front:.2f} m | "
            f"Right: {right:.2f} m | "
            f"Decision: {decision} | "
            f"Steering: {steering:.2f}"
        )

        last_print = current_time
