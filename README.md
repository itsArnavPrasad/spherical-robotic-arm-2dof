# Spherical Robotic Arm (2-DOF)

This project implements a 2-degree-of-freedom robotic arm that traces points on a sphere using spherical coordinates with a fixed radius.

## Overview

The system uses:
- A base stepper motor (azimuth, θ) to rotate a vertical shaft
- A top stepper motor (elevation, φ) to sweep a circular arc

By combining these two rotations, the end-effector moves across the surface of a sphere.

## Hardware

- Arduino Uno
- 2 × NEMA 17 Stepper Motors
- 2 × Stepper Motor Drivers (DRV8825 / A4988)
- 2 × Input controls (potentiometers or rotary encoders)
- 1.8" TFT Display (SPI)
- External 12V power supply

## Features

- Real-time control using dual input dials
- Spherical coordinate mapping (θ, φ)
- Fixed-radius constraint for mechanical simplicity
- Expandable for automation and path planning

## File Structure

- `main.ino` — Core control logic (motor control, input handling, display)

## Future Improvements

- Automated sphere scanning patterns
- Inverse kinematics optimization
- Smooth trajectory interpolation
- Wireless control (ESP32 upgrade)

## Concept

The system operates in spherical coordinates:

- Radius (r) = constant
- θ (theta) = base rotation
- φ (phi) = elevation angle

This reduces mechanical complexity while maintaining full surface coverage.
