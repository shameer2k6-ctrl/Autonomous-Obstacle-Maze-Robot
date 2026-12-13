# Autonomous Obstacle Avoidance & Maze Solving Robot
A dual-mode 4WD autonomous mobile robot built on an **Arduino Uno R3** capable of dynamic obstacle avoidance and maze navigation using Time-of-Flight (ToF) distance sensing, ultrasonic and IR proximity sensors, wheel encoders, an IMU, and dual-channel DC motor control.

## Recognition & Team

* **Achievement:** 1st Position & 17,000 PKR Prize — Air University Competition
* **Team Members:**
  * **Muhammad Anas** (`25-MCT-70`)
  * **Shahmeer Hassan Riar** (`25-MCT-32`)
  * **Misbah Kanwal** (`25-MCT-60`)

## Hardware Summary

* **Controller & Drive:** Arduino Uno R3 (ATmega328P), L298N Dual H-Bridge Motor Driver, 4× DC Geared Motors (4WD chassis)
* **Sensors & Navigation:** 2× VL53L0X ToF sensors (via TCA9548A I²C multiplexer), MPU6050 (GY-521) IMU, 2× HC-SR04 ultrasonic sensors (front/rear), 2× IR obstacle sensors (left/right), 2× wheel encoders
* **Power System:** 3S Li-ion battery pack (11.1V nominal / 12.6V full) with 2× LM2596 buck converters (planned 7.5V to Arduino barrel jack and 6V to motor supply)
* **Build Note:** No OLED display is fitted on the current competition robot hardware.

## Demo Video & Documentation

* **Competition Demo Video:** [Watch Competition Demo on Google Drive](https://drive.google.com/file/d/1yHtwWiww_Wjf1h8jyAie2C-Oj5R0W3rU/view?usp=sharing)
* **Technical Specification PDF:** [`Obstacle Avoidance & Maze Solving Robot — Technical Documentation new.pdf`](./Obstacle%20Avoidance%20%26%20Maze%20Solving%20Robot%20%E2%80%94%20Technical%20Documentation%20new.pdf)
