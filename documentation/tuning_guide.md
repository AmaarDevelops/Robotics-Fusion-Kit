# 🛠️ EKF & AI Tuning Guide

This document explains how to calibrate the **AI-Augmented Robotics Fusion Kit** for your specific hardware platform.

---

## 1. The Core Gains (`ekf_init`)

When you initialize the filter, you provide two primary gains. These act as the "sensitivity" settings for the math engine.

### `gain_q` (Orientation Gain)

* **What it does:** Determines how much the filter trusts the Accelerometer/Magnetometer versus the Gyroscope.
* **How to tune:**
    * **Increase it** if the orientation is drifting too much over time.
    * **Decrease it** if the orientation is "jittery" or reacts too violently to small vibrations.
* **Typical Range:** `0.1` to `2.0`.

### `gain_bias` (Gyro Bias Gain)

* **What it does:** Controls how fast the filter learns the "offset" of your gyroscope (the small error that exists even when the robot is perfectly still).
* **How to tune:**
    * **Increase it** if your gyro drifts significantly after a few minutes.
    * **Decrease it** if your orientation "creeps" or moves slowly on its own when the robot is stationary.
* **Typical Range:** `0.001` to `0.05`.

---

## 2. Tuning the AI Guard

The AI Guard is pre-trained on a general dataset, but every robot has a different "vibration signature."

### When to Retrain the AI:
* If the filter is **too aggressive** (it ignores the accelerometer during normal, valid movements).

* If the filter is **too lazy** (it doesn't ignore the accelerometer when the robot hits a wall or lands).

### The Training Loop:
1.  **Collect Data:** Use the provided logger to record a `.csv` of your robot performing "normal" moves and "disturbed" moves (hits/shocks).
2.  **Run Python Trainer:** Use `ml/model.py`. It will generate new weights based on your specific vibration levels.
3.  **Update C Code:** Open `filters/ai_guard.c` and replace the weight arrays with the output from the Python script.

---

## 3. Physical Calibration

Before tuning software, ensure your hardware is ready:
1.  **Vibration Isolation:** Use foam or rubber mounts for your IMU. No AI can fix a sensor that is physically vibrating past its clipping limit.
2.  **Magnetometer Environment:** Keep the sensor away from large metal objects or high-current power wires (ESC/Motors), as these will warp the magnetic field.

---

## 4. Troubleshooting Table

| Symptom | Probable Cause | Fix |
| :--- | :--- | :--- |
| **Orientation flips 180°** | Wrong Axis Alignment | Ensure your sensor axes (X, Y, Z) match the EKF coordinate system. |
| **Drifts when spinning fast** | Gyro Saturation | Your robot is spinning faster than the sensor's °/s limit. |
| **Always trusts sensors** | AI Trust too high | Increase the deviation threshold
