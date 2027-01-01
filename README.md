# Autonomous Car Robot

This Webots project uses a simulated BMW X5 to collect driving data. In **Experiment 009A**, a rule-based Python controller reads LiDAR, GPS and gyroscope data, plans waypoints around obstacles and records the steering, speed and braking commands it sends to the car.

## Run the training track

> **Save previous runs first.** Each controller launch overwrites `datasets/expert_009a.csv`. Copy or rename that file before restarting if you want to compare runs.

1. Install [Webots](https://cyberbotics.com/) and Python 3. The training world references Webots R2027a models and may need an internet connection on first load.
2. Clone the project.

   ```sh
   git clone https://github.com/HarishKumark/autonomous-car-robot.git
   cd autonomous-car-robot
   ```

3. In Webots, open [worlds/training_track.wbt](worlds/training_track.wbt) and start the simulation. The world already selects [ai_driver](controllers/ai_driver/ai_driver.py).
4. Check the Webots console for `Experiment 009A - Expert data collection` and the output path. When the car stops, check `STOP TRIGGERED` for the reason.

If Python reports that it cannot find `vehicle`, launch the world from Webots. Webots supplies the vehicle API and connects the controller to the simulated car. Selecting a Python interpreter in VS Code alone does not start that connection.

## Inspect the driving data

The controller creates the `datasets` directory automatically. It targets one sample every 0.1 seconds of simulation time and stops the test after 120 simulated seconds or earlier if a stop condition is met. Generated CSV files stay local.

| CSV columns | Contents |
| --- | --- |
| `time`, `gps_x`, `gps_y`, `heading`, `current_speed` | Simulation time and vehicle motion |
| `left_distance`, `front_distance`, `right_distance` | Obstacle distances by sector |
| `state`, `target_steering`, `target_speed`, `brake` | Controller state and driving commands |
| `lidar_0` through `lidar_179` | 180 LiDAR readings per sample |

## Explore the experiments

- [Controller settings](controllers/ai_driver/ai_driver.py) include target speed, avoidance distance, side clearance and waypoint tolerance. To compare avoidance behavior, change `AVOID_DISTANCE` and compare where the state first switches to `AVOIDING` across runs.
- [Earlier experiments](experiments/) cover sensor discovery, emergency braking, boundary detection and path tracking.
- [Other worlds](worlds/) include city, highway and village scenarios. The active controller and available sensors vary by world.
