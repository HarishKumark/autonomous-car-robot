
from vehicle import Driver
import math
import csv
from pathlib import Path

driver = Driver()
timestep = int(driver.getBasicTimeStep())

# Sensors
lidar = driver.getDevice("Sick LMS 291")
lidar.enable(timestep)

gps = driver.getDevice("gps")
gps.enable(timestep)

gyro = driver.getDevice("gyro")
gyro.enable(timestep)

# Configuration
TARGET_SPEED = 2.0
AVOID_DISTANCE = 9.5
SAFE_DISTANCE = 1.5
SIDE_CLEARANCE = 0.6

MAX_STEERING = 0.4
STEERING_GAIN = 1.2

ROAD_LIMIT = 3.5
TRACK_END_LIMIT = 20.5
MAX_TEST_TIME = 120.0

WAYPOINT_TOLERANCE = 1.2

# Data collection configuration
DATA_INTERVAL = 0.1
last_record = -1.0
sample_count = 0

project_root = Path(__file__).resolve().parents[2]

dataset_directory = project_root / "datasets"
dataset_directory.mkdir(parents=True, exist_ok=True)

dataset_path = dataset_directory / "expert_009a.csv"

dataset_file = open(
    dataset_path,
    "w",
    newline="",
    encoding="utf-8"
)

writer = csv.writer(dataset_file)

writer.writerow([
    "time",
    "gps_x",
    "gps_y",
    "heading",
    "current_speed",
    "left_distance",
    "front_distance",
    "right_distance",
    "state",
    "target_steering",
    "target_speed",
    "brake",
    *[f"lidar_{i}" for i in range(180)]
])

dataset_file.flush()

# Initial heading: facing negative X
heading = math.pi

state = "NORMAL"
stop_reason = "NONE"

waypoints = []
waypoint_index = 0

driver.setCruisingSpeed(0.0)
driver.setBrakeIntensity(1.0)
driver.setSteeringAngle(0.0)

start_time = driver.getTime()
previous_time = start_time
last_print = -1.0

print("Experiment 009A - Expert data collection")
print(f"Dataset location: {dataset_path}")


def nearest_distance(readings):

    valid = [
        d for d in readings
        if math.isfinite(d) and d > 0
    ]

    return min(valid, default=float("inf"))


def clamp(value, minimum, maximum):

    return max(minimum, min(value, maximum))


def normalise_angle(angle):

    return math.atan2(
        math.sin(angle),
        math.cos(angle)
    )


def stop_vehicle(reason):

    global state, stop_reason

    state = "STOPPED"
    stop_reason = reason

    print(f"STOP TRIGGERED | Reason: {reason}")


def calculate_steering(x, y, target_x, target_y):

    wheelbase = 2.82

    dx = target_x - x
    dy = target_y - y

    distance = max(math.hypot(dx, dy), 0.1)

    target_heading = math.atan2(dy, dx)

    alpha = normalise_angle(
        target_heading - heading
    )

    steering = -math.atan2(
        2.0 * wheelbase * math.sin(alpha),
        distance
    )

    return clamp(
        steering,
        -MAX_STEERING,
        MAX_STEERING
    )


def clean_distance(distance):

    # Replace no-return LiDAR readings with maximum range
    if not math.isfinite(distance):
        return lidar.getMaxRange()

    return distance


try:

    while driver.step() != -1:

        current_time = driver.getTime()
        elapsed = current_time - start_time

        dt = current_time - previous_time
        previous_time = current_time

        # Read sensors
        distances = lidar.getRangeImage()
        x, y, z = gps.getValues()
        angular_velocity = gyro.getValues()

        current_speed = driver.getCurrentSpeed()

        invalid_data = (
            len(distances) != 180
            or any(
                math.isnan(d) or d <= 0
                for d in distances
            )
            or not all(
                math.isfinite(v)
                for v in (x, y, z, *angular_velocity)
            )
        )

        if not invalid_data:

            heading = normalise_angle(
                heading + angular_velocity[2] * dt
            )

        left = nearest_distance(distances[:60])
        front = nearest_distance(distances[60:120])
        right = nearest_distance(distances[120:])

        steering = 0.0

        # Independent safety protection
        if state != "STOPPED":

            if invalid_data:
                stop_vehicle("INVALID SENSOR DATA")

            elif abs(y) >= ROAD_LIMIT:
                stop_vehicle("ROAD BOUNDARY LIMIT")

            elif abs(x) >= TRACK_END_LIMIT:
                stop_vehicle("TRACK END LIMIT")

            elif front <= SAFE_DISTANCE:
                stop_vehicle("FRONT OBSTACLE")

            elif min(left, right) <= SIDE_CLEARANCE:
                stop_vehicle("SIDE OBSTACLE")

            elif elapsed >= MAX_TEST_TIME:
                stop_vehicle("TEST TIME LIMIT")

        # Detect obstacle and plan a route
        if state == "NORMAL":

            if front <= AVOID_DISTANCE:

                if left >= right:
                    offset = -3.0
                    direction = "LEFT"
                else:
                    offset = 3.0
                    direction = "RIGHT"

                waypoints = [
                    (15.0, offset * 0.35, "AVOIDING"),
                    (12.0, offset * 0.85, "AVOIDING"),
                    (9.0, offset, "PASSING"),
                    (0.0, offset, "PASSING"),
                    (-4.0, offset * 0.5, "RECOVERING"),
                    (-9.0, 0.0, "RECOVERING"),
                    (-14.0, 0.0, "CONTINUING")
                ]

                waypoint_index = 0
                state = "AVOIDING"

                print(
                    f"STATE CHANGE | NORMAL -> AVOIDING | "
                    f"Direction: {direction}"
                )

                print(f"Planned route: {waypoints}")

        # Follow planned route
        if state in (
            "AVOIDING",
            "PASSING",
            "RECOVERING",
            "CONTINUING"
        ):

            target_x, target_y, target_state = (
                waypoints[waypoint_index]
            )

            distance_to_target = math.hypot(
                target_x - x,
                target_y - y
            )

            if distance_to_target <= WAYPOINT_TOLERANCE:

                print(
                    f"WAYPOINT REACHED | "
                    f"X: {target_x} | Y: {target_y}"
                )

                waypoint_index += 1

                if waypoint_index >= len(waypoints):

                    stop_vehicle("DESTINATION REACHED")

                else:

                    previous_state = state

                    target_x, target_y, state = (
                        waypoints[waypoint_index]
                    )

                    print(
                        f"STATE CHANGE | "
                        f"{previous_state} -> {state}"
                    )

            if state != "STOPPED":

                steering = calculate_steering(
                    x, y, target_x, target_y
                )

        elif state == "NORMAL":

            steering = calculate_steering(
                x, y, x - 5.0, 0.0
            )

        # Apply vehicle controls
        if state == "STOPPED":

            steering = 0.0
            target_speed = 0.0
            brake = 1.0

        else:

            target_speed = TARGET_SPEED
            brake = 0.0

        driver.setBrakeIntensity(brake)
        driver.setSteeringAngle(steering)
        driver.setCruisingSpeed(target_speed)

        # Collect expert driving data
        if (
            not dataset_file.closed
            and not invalid_data
            and math.isfinite(current_speed)
            and (
                elapsed - last_record >= DATA_INTERVAL
                or state == "STOPPED"
            )
        ):

            clean_lidar = [
                clean_distance(d)
                for d in distances
            ]

            writer.writerow([
                elapsed,
                x,
                y,
                heading,
                current_speed,
                clean_distance(left),
                clean_distance(front),
                clean_distance(right),
                state,
                steering,
                target_speed,
                brake,
                *clean_lidar
            ])

            dataset_file.flush()

            sample_count += 1
            last_record = elapsed

        # Finish collection when vehicle stops
        if (
            state == "STOPPED"
            and math.isfinite(current_speed)
            and abs(current_speed) < 0.05
            and not dataset_file.closed
        ):

            dataset_file.close()

            print(
                f"DATASET COMPLETE | "
                f"Samples: {sample_count} | "
                f"Reason: {stop_reason}"
            )

            print(f"Saved to: {dataset_path}")

        # Telemetry
        if elapsed - last_print >= 1.0:

            print(
                f"Time: {elapsed:.2f}s | "
                f"Speed: {current_speed:.2f} km/h | "
                f"X: {x:.2f} | Y: {y:.3f} | "
                f"Heading: {math.degrees(heading):.1f} deg | "
                f"Left: {left:.2f} | "
                f"Front: {front:.2f} | "
                f"Right: {right:.2f} | "
                f"Steering: {steering:.3f} | "
                f"State: {state} | "
                f"Samples: {sample_count} | "
                f"Reason: {stop_reason}"
            )

            last_print = elapsed

finally:

    if not dataset_file.closed:
        dataset_file.close()
