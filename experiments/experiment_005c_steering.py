
from vehicle import Driver
import math

driver = Driver()

timestep = int(driver.getBasicTimeStep())

gps = driver.getDevice("gps")
gps.enable(timestep)

gyro = driver.getDevice("gyro")
gyro.enable(timestep)

TARGET_SPEED = 3.0
STEERING_ANGLE = 0.2
TEST_DURATION = 3.0

driver.setCruisingSpeed(TARGET_SPEED)
driver.setSteeringAngle(STEERING_ANGLE)

start_time = driver.getTime()
last_print = -1.0

print("Experiment 005C - Steering verification")

while driver.step() != -1:

    elapsed = driver.getTime() - start_time

    position = gps.getValues()
    rotation = gyro.getValues()

    if elapsed >= TEST_DURATION:
        driver.setCruisingSpeed(0.0)
        driver.setBrakeIntensity(1.0)

    if elapsed - last_print >= 1.0:

        speed = driver.getCurrentSpeed()

        print(
            f"Time: {elapsed:.2f}s | "
            f"Speed: {speed:.2f} km/h | "
            f"GPS: {[round(v, 3) for v in position]} | "
            f"Yaw rate: {rotation[2]:.4f} rad/s"
        )

        last_print = elapsed
