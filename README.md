# Rotor Rebels — Autonomous Parent–Child Drone Swarm for Search & Rescue

**Innovation Checkpoint 2 (Evaluation Round 2)** · **MVGR College of Engineering**  
Team: N.K. Srinivas Nachiketh · Kanigelupula Tharshith · Varadi Bhavitha · Mamidi Mounika

## Overview
Pairs a heavy **parent carrier** (`S500`, `sysid 1`) with a compact **one-way child scout** (`5-in FPV`, `sysid 2`) to bridge long-range transit endurance and confined-space entry.

- **Parent (`sysid 1`):** Long-range transit, elevated airborne relay, CoG-balanced release, autonomous RTL.
- **Child (`sysid 2`):** One-way confined debris scout; streams via parent relay, transmits last data and stops on link loss.

## Round 1 Mitigations
- **Risk Analysis:** 5-point matrix (prop strike, CoG shift, recoil, latch jam, comms dropout) across 3 staged gates.
- **CoG & Stability:** Symmetrical centerline under-belly mount, low-impulse release, pre-drop attitude tuning.
- **Comms Loss:** Parent hovers as line-of-sight relay; child sends last packet and stops on dropout.

## System Architecture

```mermaid
flowchart LR
    subgraph GCS["Ground Control Station (GCS)"]
        UI["Operator UI / Mission Planner"]
        ML["MAVLink Control (pymavlink)"]
        UI --> ML
    end

    subgraph PARENT["Parent Carrier — S500 (sysid 1)"]
        FC1["Pixhawk 2.4.8 (ArduPilot)"]
        RELAY["Airborne LoS Relay"]
        LATCH["CoG-Balanced Centerline Latch"]
        FC1 -->|PWM Trigger| LATCH
        FC1 --- RELAY
    end

    subgraph CHILD["Child Scout — 5-in FPV (sysid 2)"]
        FC2["Scout Controller & Payload"]
        FS["Link-Loss Failsafe (Send Last Data & Stop)"]
        FC2 --> FS
    end

    subgraph VAL["Validation & Simulation Layer"]
        SITL["Dual ArduPilot SITL (run_demo.sh)"]
        GZ["Gazebo Jetty (rotor_rebels_mission.sdf)"]
        ESP["ESP32 Bench Demo (MPU6050 I2C → cfclient UDP)"]
        SITL <--> GZ
    end

    ML <==>|MAVLink C2 & Telemetry| RELAY
    LATCH -.->|One-Way Deployment| FC2
    FC2 -->|Relayed Telemetry & Data| RELAY
    FC1 <-.->|SITL / Physics Sync| SITL
```


### FPV Child Scout — Block Diagram

<img width="1266" height="818" alt="WhatsApp Image 2026-12-25 at 10 59 15 PM" src="https://github.com/user-attachments/assets/fb44b0f6-ee6c-4506-960f-4c67471db332" />

## Circuit Diagram 
<img width="1266" height="971" alt="WhatsApp Image 2026-12-25 at 10 59 49 PM" src="https://github.com/user-attachments/assets/2e1890f6-cc7f-46f9-a629-458624528afa" />

## Hardware & Software
- **Target:** S500 + Pixhawk 2.4.8 (ArduPilot, `sysid 1`) & 5-in FPV scout (`sysid 2`)
- **Bench Prototype:** ESP32 + MPU6050 (I2C) + 4× N-MOSFET drivers (`100Ω`, `10kΩ`, `1N5819`) + `cfclient` (Wi-Fi UDP `192.168.43.42:2390`)
- **Simulation:** Gazebo Jetty · ArduPilot SITL · MAVLink (`pymavlink`)

## Quick Start
```bash
pip install -r requirements.txt
chmod +x run_demo.sh scripts/*.sh
pkill -f arducopter; pkill -f "gz sim"
./run_demo.sh
'''
