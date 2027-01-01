
from vehicle import Driver

driver = Driver()

start_time = driver.getTime()
previous_action = None

print("Experiment 002 started")

while driver.step() != -1:

    elapsed = driver.getTime() - start_time

    if elapsed < 3:
        action = "Driving straight"
        steering = 0.0
        speed = 10.0

    elif elapsed < 6:
        action = "Turning left"
        steering = -0.2
        speed = 5.0

    elif elapsed < 9:
        action = "Turning right"
        steering = 0.2
        speed = 5.0

    elif elapsed < 12:
        action = "Driving straight again"
        steering = 0.0
        speed = 10.0

    else:
        action = "Stopping"
        steering = 0.0
        speed = 0.0

    driver.setSteeringAngle(steering)
    driver.setCruisingSpeed(speed)

    if speed == 0:
        driver.setBrakeIntensity(1.0)
    else:
        driver.setBrakeIntensity(0.0)

    if action != previous_action:
        print(f"Time: {elapsed:.2f}s | {action}")
        previous_action = action
