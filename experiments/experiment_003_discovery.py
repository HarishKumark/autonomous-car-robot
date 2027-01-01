
from vehicle import Driver

driver = Driver()

print("Experiment 003 - Sensor discovery")
print("--------------------------------")

number_of_devices = driver.getNumberOfDevices()

print(f"Total devices: {number_of_devices}")

for i in range(number_of_devices):

    device = driver.getDeviceByIndex(i)

    print(
        f"Device {i}: "
        f"{device.getName()} | "
        f"Type: {type(device).__name__}"
    )

driver.setCruisingSpeed(0.0)
driver.setBrakeIntensity(1.0)

while driver.step() != -1:
    pass
