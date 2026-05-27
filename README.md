# 🚗 Autonomous Line Following & Parking Robot (AVR Assembly)

## Overview

This repository contains the complete hardware implementation and firmware design for an autonomous robotic vehicle developed for the **Embedded Systems Design (IE3064)** module at **SLIIT**. The system is built using the **ATmega328P (Arduino Uno)** and programmed entirely in **AVR Assembly language**, enabling direct hardware-level interaction and efficient real-time control without using Arduino libraries.

---

## Key Features

- **Assembly-Level Programming**  
  Developed completely using AVR Assembly for direct access to registers, I/O ports, timers, and PWM modules.

- **Finite State Machine (FSM) Based Design**
  - **Line Following Mode** – Tracks the predefined path using front IR sensors.
  - **Parking Detection Mode** – Searches for the target parking bay.
  - **Parking Execution Mode** – Performs an automatic parking sequence.

- **Intelligent Navigation Logic**
  - Error-based movement correction
  - Perpendicular line detection
  - Marker counting and latch mechanism
  - Lost-line recovery using previous movement direction

- **PWM Motor Control**
  Smooth speed regulation and directional control using hardware Timer0 PWM outputs.

---

## Hardware Specifications

**Controller**
- Arduino Uno (ATmega328P)

**Sensors**
- 3 × IR Sensors (Line detection)
- 1 × IR Sensor (Parking/Bay detection)

**Motor Control**
- TB6612FNG Dual H-Bridge Driver
- 2 × DC Geared Motors

**Power System**
- Battery Pack

**Mechanical Components**
- Robot chassis
- Wheels
- Jumper wires and connections

---

## Parking Sequence

The robot performs the following parking routine:

1. Stop vehicle  
2. Move forward slightly  
3. Rotate toward parking bay  
4. Reverse into parking position  
5. Final stop  

---

## Course Information

**Module:** IE3064 – Embedded Systems Design  
**Degree:** Bachelor of Computer Systems Engineering  
**Institution:** Sri Lanka Institute of Information Technology (SLIIT)
