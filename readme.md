# AI-Augmented Robotics Fusion Kit (C99)

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)
[![Language: C99](https://img.shields.io/badge/Language-C99-blue.svg)](https://en.wikipedia.org/wiki/C99)
[![Platform: Embedded/Desktop](https://img.shields.io/badge/Platform-Embedded%2FDesktop-green.svg)]()

> **"Never lose your orientation again—even when the ride gets rough."**

Standard **Extended Kalman Filters (EKF)** fail when the "Gravity Assumption" is broken. If your robot hits a bump, vibrates, or accelerates, a typical EKF interprets that linear force as a tilt, causing massive orientation drift.

This kit solves that with an **AI Disturbance Guard**: a micro-neural network that identifies non-gravitational noise in real-time and "gates" the filter's trust.

---

## 🚀 Key Features

* **Production-Grade EKF**: Full 9-DOF (Accelerometer, Gyroscope, Magnetometer) fusion using quaternion math to avoid Gimbal Lock.
* **Edge-AI Guard**: A pre-trained neural network in pure C that distinguishes between "intentional movement" and "external impact."
* **Zero Dependencies**: Written in standard C99. No external libraries required. Runs on STM32, ESP32, Arduino, or Linux/Windows.
* **Digital Twin Simulation**: Includes a full physics simulator in C and a Python visualization suite to test your tuning before deploying to hardware.

---

## 📊 Performance Proof

![EKF Performance Graph](plot/AI_vs_ekf.png)

| Metric | Standard EKF | **AI-Augmented EKF** |
| :--- | :--- | :--- |
| **Peak Error (Impact)** | ~1.30 rad | **< 0.35 rad** |
| **Recovery Time** | Slow (Drift prone) | **Immediate** |
| **Reliability** | Binary (On/Off) | **Fuzzy (Adaptive Trust)** |

---

## 🔌 Integration Example (Hardware)

To use this in your own project, follow this 3-step pattern:

```c
#include "filters/ekf.h"
#include "filters/ai_guard.h"

// 1. Initialize once
EKF robot_filter;
ekf_init(&robot_filter, 0.5f, 0.01f);

// 2. Inside your 100Hz/400Hz Sensor Loop
float a_norm = vec3_norm(accel_data);
float trust = ai_guard_predict(a_norm, gyro_data.x);

// 3. Update State
// The filter uses the AI-calculated trust internally to reject shocks!
ekf_update(&robot_filter, gyro_data, accel_data, dt);

```

## 📂 Project Structure

./filters: Core IP. Contains ekf.c and the ai_guard.c neural engine
./sim: Physics engine for simulating robot motion and noisy sensor data
./ml: Python scripts for training the AI Guard on your own custom datasets
./utils: High-performance 3d math (Quaternions/Vectors) and logging.
./documentaton: Documentation for the project
./plot : Plots


## 🛠️ Installation & Build

1. Requirements

A C compiler (gcc or clang).
Python 3.x (for visualization).

2. Compile the Simulation

``` bash
gcc main.c sim/motion.c sim/sensors.c utils/logger.c utils/math3d.c filters/ekf.c filters/ai_guard.c -o fusion_sim -lm
```

3. Run and Visualize

```bash
./fusion_sim
```

python ml/plot.py


## 🧠 How the AI Guard Works

![AI Fusion Pipeline](documentation/diagram.png)

The "Brain" is a 2-layer Feed-Forward Neural Network.

It monitors the relationship between the Accelerometer Magnitude ($a_{norm}$) and Angular Velocity ($\omega$).

When the system detects a signature that doesn't match the physics of a rotating rigid body under gravity (like a sudden kick or impact), the ai_trust score drops.

This automatically scales down the EKF's measurement gain, effectively ignoring the "lie" told by the sensors during the impact.


## 💼 Commercial Use

This code is structured for easy integration into:

Drones/UAVs: Maintaining level flight during aggressive maneuvers.
Self-Balancing Robots: Preventing falls when hitting floor obstacles.
Wearable Tech: Accurate limb tracking during high-impact sports.


## 📄 License
This project is provided under the MIT License. Use it, sell it, build the future with it.
