# Safe Navigation of a Differential Mobile Robot Using Control Barrier Functions

---

## Table of Contents

- [Overview](#overview)
- [Motivation](#motivation)
- [Objectives](#objectives)
- [System Architecture](#system-architecture)
  - [Hardware Architecture](#hardware-architecture)
  - [Control Architecture](#control-architecture)
- [Project Organization](#project-organization)
- [Software Stack](#software-stack)
- [Execution Pipeline](#execution-pipeline)
- [Repository Structure](#repository-structure)
- [Future Work](#future-work)
- [Citation](#citation)
- [License](#license)

---

# Overview

This repository contains the complete implementation of a safe navigation framework for a differential mobile robot based on **Control Barrier Functions (CBFs)**.

The proposed architecture combines:

- Multimodal perception
- State estimation
- Optimization-based safe control
- Embedded current control
- Real-time communication through ROS 2 and micro-ROS

The framework was developed to enable safe autonomous navigation while guaranteeing collision avoidance through optimization-based control laws executed in real time.

---

# Motivation

Autonomous mobile robots operating in dynamic environments must simultaneously satisfy two fundamental requirements:

- Accurate trajectory tracking.
- Safe interaction with surrounding obstacles.

Although conventional controllers provide good tracking performance, they generally do not explicitly incorporate safety constraints into the control law.

This project proposes an integrated robotic architecture where **Control Barrier Functions (CBFs)** modify the nominal controller online to guarantee safe navigation while preserving the desired robot behavior.

---

# Objectives

The main objectives of this project are:

- Implement a safe controller based on Control Barrier Functions in real-time.
- Develop a multimodal perception framework using depth and inertial sensing.
- Integrate all hardware and software components through ROS 2 and micro-ROS.
- Experimentally validate the complete navigation architecture.

---

# System Architecture

The proposed robotic platform is divided into two computational levels:

- **High-level computing**, executed on the Jetson Orin AGX.
- **Low-level embedded control**, executed on the STM32 microcontroller.

These levels communicate using **ROS 2** and **micro-ROS**, enabling real-time exchange of sensor measurements and control commands.

---

## Hardware Architecture

<p align="center">
    <img src="Hardware.png" width="950">
</p>

The hardware platform consists of:

- NVIDIA Jetson Orin AGX
- STM32F446RE
- Intel RealSense D435i
- Differential drive motors with encoders
- Current sensing stage
- Motor driver (IHM04A1)

The Jetson executes the perception and navigation algorithms, while the STM32 performs the embedded motor control.

---

## Control Architecture

<p align="center">
    <img src="Architectura_completa.png" width="950">
</p>


---

# Software Stack

| Component | Description |
|------------|-------------|
| ROS 2 Jazzy | Middleware |
| micro-ROS | Embedded communication |
| C++ | Control algorithms |
| Python | Data processing |
| MATLAB | Experimental analysis |
| Eigen | Matrix computations |
| OSQP | Quadratic Programming solver |
| STM32CubeIDE | Embedded development |
| Intel RealSense SDK | Depth camera interface |


# Future Work

Future improvements include:

- Dynamic obstacle avoidance.
- Improve sensor fusion.
- Integrate vision node.
- Outdoor navigation experiments.


---

# License

This project is released under the MIT License.

---