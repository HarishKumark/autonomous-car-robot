
from vehicle import Driver
import math

driver = Driver()

timestep = int(driver.getBasicTimeStep())

lidar = driver.getDevice("Sick LMS 291")
lidar.enable(timestep)

driver.setCruisingSpeed(0.0)
driver.setBrakeIntensity(1.0)
driver.setSteeringAngle(0.0)

print("Experiment 005A - LiDAR sector analysis")


def nearest_distance(readings):
    valid = [
        d for d in readings
        if math.isfinite(d) and d > 0
    ]

    return min(valid, default=float("inf"))


last_print = -1.0

while driver.step() != -1:

    distances = lidar.getRangeImage()

    if len(distances) != 180:
        continue

    sector_a = nearest_distance(distances[:60])
    front = nearest_distance(distances[60:120])
    sector_b = nearest_distance(distances[120:])

    current_time = driver.getTime()

    if current_time - last_print >= 1.0:

        print(
            f"Time: {current_time:.2f}s | "
            f"Sector A: {sector_a:.2f} m | "
            f"Front: {front:.2f} m | "
            f"Sector B: {sector_b:.2f} m"
        )

        last_print = current_time
