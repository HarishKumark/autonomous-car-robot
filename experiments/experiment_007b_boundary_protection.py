
from vehicle import Driver
import math

driver = Driver()
timestep = int(driver.getBasicTimeStep())

# Sensors
lidar = driver.getDevice("Sick LMS 291")
lidar.enable(timestep)

gps = driver.getDevice("gps")
gps.enable(timestep)

# Configuration
TARGET_SPEED = 3.0
SAFE_DISTANCE = 5.0
BOUNDARY_LIMIT = 2.5
BOUNDARY_TOLERANCE = 0.001
TRACK_END_LIMIT = 20.5
MAX_TEST_TIME = 60.0
STEERING_ANGLE = 0.3

# Controller state
emergency_stop = False
stop_reason = "NONE"

# Initial vehicle state
driver.setCruisingSpeed(0.0)
driver.setBrakeIntensity(1.0)
driver.setSteeringAngle(0.0)

start_time = driver.getTime()
last_print = -1.0

print("Experiment 007B - Moving boundary protection")


def nearest_distance(readings):
    valid = [
        d for d in readings
        if math.isfinite(d) and d > 0
    ]
    return min(valid, default=float("inf"))


while driver.step() != -1:

    elapsed = driver.getTime() - start_time

    # Read sensors
    distances = lidar.getRangeImage()
    x, y, z = gps.getValues()

    # Validate sensor data
    invalid_lidar = (
        len(distances) != 180
        or any(
            math.isnan(d) or d <= 0
            for d in distances
        )
    )

    invalid_gps = not all(
        math.isfinite(v) for v in (x, y, z)
    )

    # Analyse LiDAR sectors
    left = nearest_distance(distances[:60])
    front = nearest_distance(distances[60:120])
    right = nearest_distance(distances[120:])

    # Safety checks
    if not emergency_stop:

        if invalid_lidar or invalid_gps:
            emergency_stop = True
            stop_reason = "INVALID SENSOR DATA"

        elif abs(y) >= (
            BOUNDARY_LIMIT - BOUNDARY_TOLERANCE
        ):
            emergency_stop = True
            stop_reason = "ROAD BOUNDARY LIMIT"

        elif abs(x) >= TRACK_END_LIMIT:
            emergency_stop = True
            stop_reason = "TRACK END LIMIT"

        elif front <= SAFE_DISTANCE:
            emergency_stop = True
            stop_reason = "FRONT OBSTACLE"

        elif elapsed >= MAX_TEST_TIME:
            emergency_stop = True
            stop_reason = "TEST COMPLETED"

        if emergency_stop:
            print(
                f"STOP TRIGGERED | "
                f"Time: {elapsed:.2f}s | "
                f"Reason: {stop_reason}"
            )

    # Vehicle control
    if emergency_stop:

        driver.setCruisingSpeed(0.0)
        driver.setBrakeIntensity(1.0)
        driver.setSteeringAngle(0.0)

        status = "STOPPED"  # Stop commanded

    else:

        driver.setBrakeIntensity(0.0)
        driver.setSteeringAngle(STEERING_ANGLE)
        driver.setCruisingSpeed(TARGET_SPEED)

        status = "DRIVING"

    # Telemetry
    if elapsed - last_print >= 1.0:

        speed = driver.getCurrentSpeed()

        print(
            f"Time: {elapsed:.2f}s | "
            f"Speed: {speed:.2f} km/h | "
            f"X: {x:.2f} m | "
            f"Y: {y:.4f} m | "
            f"Left: {left:.2f} m | "
            f"Front: {front:.2f} m | "
            f"Right: {right:.2f} m | "
            f"Status: {status} | "
            f"Reason: {stop_reason}"
        )

        last_print = elapsed
