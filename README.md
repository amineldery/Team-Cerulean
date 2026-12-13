# Autonomous Snowplow Robot

An autonomous robot that clears simulated snow (20 mm wooden cubes) from a taped indoor arena. It sweeps the arena in a back-and-forth lane pattern, pushes cubes over the boundary tape and avoids boxes and moving robots.

| Front: plow, ultrasonic and ToF sensors | Rear: Arduino Due, Nano Every and wiring |
|---|---|
| ![Front of the robot with its cardboard plow](docs/images/robot-front.jpg) | ![Rear of the robot showing the electronics](docs/images/robot-rear.jpg) |

Built by Team Cerulean (Section L3, Group 2) for SYSC 4805 at Carleton University, Fall 2026.

## Team

| Member | Subsystem |
|---|---|
| Amin Eldery | Plow, line follower and push-out routine; IT5 full-run firmware |
| Sahand Maaroof | Motors, IMU, heading and turn control |
| Abdullah Al-Rashid | Dual ToF, ultrasonic, obstacle fusion |
| Gregory Horvat | State machine, status LED link, IR and Sharp sensors, watchdog, battery monitor |

Full contributions are in Section 25 of the final report.

## Layout

- `firmware/SnowplowDue/IT5`: final Arduino Due firmware (sensing, control and state machine)
- `firmware/StatusNano/IT5_StatusNano`: Arduino Nano Every status LED firmware
- `tests/unit`: unit tests UT1 to UT12, grouped by owner
- `tests/integration`: integration tests IT1 to IT5
- `docs/reports`: progress report and final report

The VL53L1X driver in the `src` folders is adapted from Pololu's `vl53l1x-arduino` library. Its licence is in `src/LICENSE.txt`.
