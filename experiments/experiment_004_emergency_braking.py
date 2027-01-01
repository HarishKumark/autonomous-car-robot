
from vehicle import Driver
import math

driver = Driver()

timestep = int(driver.getBasicTimeStep())

lidar = driver.getDevice("Sick LMS 291")
lidar.enable(timestep)

SAFE_DISTANCE = 5.0
TARGET_SPEED = 5.0
MAX_TEST_TIME = 60.0

emergency_stop = False
last_print = -1.0

driver.setSteeringAngle(0.0)
driver.setCruisingSpeed(0.0)
driver.setBrakeIntensity(1.0)

start_time = driver.getTime()

print("Experiment 004 - Automatic emergency braking")

while driver.step() != -1:

    elapsed = driver.getTime() - start_time

    distances = lidar.getRangeImage()

    # Read the central 60 LiDAR samples
    front_readings = distances[60:120]

    valid_distances = [
        d for d in front_readings
        if math.isfinite(d) and d > 0
    ]

    front_distance = min(
        valid_distances, default=float("inf")
    )

    invalid_data = (
        len(distances) != 180
        or any(
            math.isnan(d) or d <= 0
            for d in front_readings
        )
    )

    if not emergency_stop:

        if invalid_data:
            emergency_stop = True
            print("STOP: Invalid LiDAR data")

        elif front_distance <= SAFE_DISTANCE:
            emergency_stop = True
            print("EMERGENCY BRAKING!")
            print(f"Obstacle: {front_distance:.2f} m")
            print(f"Time: {elapsed:.2f}s")

        elif elapsed >= MAX_TEST_TIME:
            emergency_stop = True
            print("STOP: Test time limit reached")

    if emergency_stop:
        driver.setCruisingSpeed(0.0)
        driver.setBrakeIntensity(1.0)
        status = "BRAKING / STOPPED"

    else:
        driver.setBrakeIntensity(0.0)
        driver.setCruisingSpeed(TARGET_SPEED)
        status = "DRIVING"

    if elapsed - last_print >= 1.0:

        speed = driver.getCurrentSpeed()

        print(
            f"Time: {elapsed:.2f}s | "
            f"Speed: {speed:.2f} km/h | "
            f"Front: {front_distance:.2f} m | "
            f"{status}"
        )

        last_print = elapsed
