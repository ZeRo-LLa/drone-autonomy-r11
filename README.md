# Autonomous UAV Navigation (Variant 39 — Route R11)

ROS 2 Humble package (`drone_autonomy`) for autonomous drone flight using **Weighted A\*** (`w = 1.5`, 8-connected grid) in **Gazebo Harmonic + ArduPilot SITL + MAVROS**.

## Key Parameters
- Route: `R11` (5 waypoints)
- Algorithm: Weighted A* (`w = 1.5`)
- Speed tests: `0.6`, `0.8` (base), `1.0` m/s
- Safety margin: `0.8` m (`goal_tolerance = 0.20` m)

## Results Summary
| max_speed (m/s) | total_dist (m) | duration (s) | replans |
| :---: | :---: | :---: | :---: |
| 0.6 | 13.093 | 32.5 | 0 |
| 0.8 | 13.160 | 27.6 | 0 |
| 1.0 | 13.314 | 25.2 | 0 |

![Mission Results](results/mission_results.png)
