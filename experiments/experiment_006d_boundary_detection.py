
from vehicle import Driver
import math

driver = Driver()

timestep = int(driver.getBasicTimeStep())

gps = driver.getDevice("gps")
gps.enable(timestep)

ROAD_HALF_WIDTH = 5.0
BOUNDARY_LIMIT = 2.5
BOUNDARY_TOLERANCE = 0.001

driver.setCruisingSpeed(0.0)
driver.setBrakeIntensity(1.0)
driver.setSteeringAngle(0.0)

last_print = -1.0

print("Experiment 006D - Road boundary detection")

while driver.step() != -1:

    x, y, z = gps.getValues()

    if not all(math.isfinite(v) for v in (x, y, z)):
        continue

    left_distance = ROAD_HALF_WIDTH + y
    right_distance = ROAD_HALF_WIDTH - y

    if abs(x) >= 25.0:
        status = "STOP - TRACK END"

    elif abs(y) >= BOUNDARY_LIMIT - BOUNDARY_TOLERANCE:
        status = "STOP - BOUNDARY LIMIT"

    else:
        status = "WITHIN LIMITS"

    current_time = driver.getTime()

    if current_time - last_print >= 1.0:

        print(
            f"Time: {current_time:.2f}s | "
            f"X: {x:.2f} m | "
            f"Y: {y:.12f} m | "
            f"Left edge: {left_distance:.2f} m | "
            f"Right edge: {right_distance:.2f} m | "
            f"Status: {status}"
        )

        last_print = current_time
