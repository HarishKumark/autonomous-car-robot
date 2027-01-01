
from vehicle import Driver
import math

driver = Driver()

timestep = int(driver.getBasicTimeStep())

# Get available sensors
lidar = driver.getDevice("Sick LMS 291")
camera = driver.getDevice("camera")
gps = driver.getDevice("gps")
gyro = driver.getDevice("gyro")

# Activate sensors
lidar.enable(timestep)
camera.enable(timestep)
gps.enable(timestep)
gyro.enable(timestep)

print("Experiment 003B - Live sensor readings")
print(f"Timestep: {timestep} ms")
print(f"LiDAR resolution: {lidar.getHorizontalResolution()}")
print(f"LiDAR layers: {lidar.getNumberOfLayers()}")
print(f"LiDAR maximum range: {lidar.getMaxRange()} m")
print(f"LiDAR field of view: {math.degrees(lidar.getFov()):.2f} degrees")
print(f"Camera: {camera.getWidth()} x {camera.getHeight()}")

driver.setSteeringAngle(0.0)
driver.setCruisingSpeed(5.0)

start_time = driver.getTime()
last_print = -1.0

while driver.step() != -1:

    elapsed = driver.getTime() - start_time

    # Read sensor data
    position = gps.getValues()
    rotation = gyro.getValues()
    distances = lidar.getRangeImage()
    speed = driver.getCurrentSpeed()

    # Remove invalid LiDAR readings
    valid_distances = [
        d for d in distances
        if math.isfinite(d) and d > 0
    ]

    nearest = min(valid_distances, default=float("inf"))

    # Print readings every second
    if elapsed - last_print >= 1.0:

        print(f"\nTime: {elapsed:.2f}s")
        print(f"Speed: {speed:.2f} km/h")
        print(f"GPS: {[round(v, 2) for v in position]}")
        print(f"Gyro: {[round(v, 3) for v in rotation]}")
        print(f"Nearest LiDAR object: {nearest:.2f} m")

        last_print = elapsed

    # Stop after 10 seconds
    if elapsed >= 10:
        driver.setCruisingSpeed(0.0)
        driver.setBrakeIntensity(1.0)
