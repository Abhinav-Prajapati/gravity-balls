# Gravity Balls - MPU6050 & OLED Physics Simulation

[![example vid](ssd1306-example.gif)]()

A real-time physics simulation that runs on a **Raspberry Pi Pico (RP2350)**.  
It reads orientation data from an **MPU6050 accelerometer/gyroscope module**, calculates tilt angles using a **complementary filter**, and uses these angles to control "gravity" in a 2D world.  
This world, containing several colliding balls, is displayed on an **SSD1306 I2C OLED screen**.

---

## ✨ Features

- **IMU Sensor Fusion**: Reads raw accelerometer and gyroscope data.  
- **Complementary Filter**: Combines sensor data to produce stable and responsive pitch and roll angles, eliminating gyro drift and accelerometer noise.  
- **Physics Simulation**:
  - Models multiple balls with position, velocity, and radius.  
  - Simulates gravity based on the real-world tilt of the sensor.  
  - Implements realistic collision physics for ball-to-wall and ball-to-ball interactions (conservation of momentum).  
- **Real-time Display**: Renders the simulation on a 128x64 SSD1306 OLED display over I2C.  
- **Auto-Calibration**: Automatically calibrates the sensor on startup to compensate for any initial bias.  

---

## 🛠️ Hardware Required

- Raspberry Pi Pico (RP2350) or compatible board  
- MPU6050 Accelerometer/Gyroscope Module  
- SSD1306 I2C OLED Display (128x64)  
- Breadboard and jumper wires  

---

## 🔌 Wiring

Both the MPU6050 and the SSD1306 are I2C devices and can be connected to the same I2C bus on the Pico.

| **RP2350 Pin** | **MPU6050 Pin** | **OLED (SSD1306) Pin** |
|----------------|-----------------|-------------------------|
| 3V3            | VCC             | VCC                     |
| GND            | GND             | GND                     |
| GP14 (I2C1 SDA)| SDA             | SDA                     |
| GP15 (I2C1 SCL)| SCL             | SCL                     |

> **Note:** The code uses **i2c1** on GPIO pins **14 (SDA)** and **15 (SCL)**. Ensure your wiring matches these pins.
