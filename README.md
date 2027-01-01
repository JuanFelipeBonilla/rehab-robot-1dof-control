# 1-DOF Upper-Limb Rehabilitation Robot — Digital Twin & 1 kHz Cascade Control

![ESP32-S3](https://img.shields.io/badge/MCU-ESP32--S3-00979D?style=for-the-badge&logo=espressif&logoColor=white)
![Rust](https://img.shields.io/badge/Firmware_%26_Monitor-Rust-000000?style=for-the-badge&logo=rust&logoColor=white)
![Control Loop](https://img.shields.io/badge/Control_Loop-1_kHz_Cascade-00B4D8?style=for-the-badge)
![Blender Cycles](https://img.shields.io/badge/Digital_Twin-Blender_5.3_Cycles-F5792A?style=for-the-badge&logo=blender&logoColor=white)
![FDM 3D Printing](https://img.shields.io/badge/Mechanics-FDM_Zero--Support-22C55E?style=for-the-badge)

> **From photorealistic Blender Digital Twin to real-time hardware running at 1,000 Hz.**  
> A low-cost, impedance-controlled 1-DOF robotic rehabilitation platform combining **discrete cascade control in Embedded Rust**, **real-time 24-bit force sensing**, an **interactive Serious Game**, and **photorealistic 3D visualization**.

---

## Visual Showcase

<p align="center">
  <img src="assets/01_digital_twin_hero.png" alt="Digital Twin Hero Render" width="49%" />
  <img src="assets/02_exploded_assembly.png" alt="Exploded CAD Assembly" width="49%" />
</p>

<p align="center">
  <img src="assets/04_holographic_telemetry.png" alt="Holographic Digital Twin with Live Telemetry" width="32%" />
  <img src="assets/05_holographic_carousel.png" alt="3D Holographic Architecture Carousel" width="32%" />
  <img src="assets/03_hardware_detail.png" alt="Load Cell, HX711 and Actuator Detail" width="32%" />
</p>

### Watch the Full Hardware + Digital Twin Demo
- **[Download / Watch Demo Reel (v1.0.0 Release — 1080×1920 MP4)](https://github.com/JuanFelipeBonilla/rehab-robot-1dof-control/releases/tag/v1.0.0)**

---

## System Architecture

```mermaid
flowchart LR
    subgraph Host["Desktop / Tablet Host (Rust)"]
        UI["Real-Time Monitor\n(Up to 10 Overlayed Signals)"]
        SG["Interactive Serious Game\n(Progressive Torque Levels)"]
    end

    subgraph MCU["ESP32-S3 Firmware (Rust / ESP-IDF)"]
        IMP["Virtual Impedance\nτr = Kv·(θr − θ) − Bv·ω"]
        TQ["Torque Loop (PI)\nωr = PIτ(τr − τ)"]
        VEL["Velocity Loop\nLead Filter + Anti-Windup PI"]
        DZ["Deadzone Pre-Compensator\n+ Clamped PWM Output"]
        HX["Dedicated HX711 Thread\nMedian-5 + Butterworth 36 Hz"]
    end

    subgraph HW["1-DOF Mechatronic Plant"]
        MOT["JGA25-370 DC Gearmotor\n(12 V, 103:1) + TB6612FNG"]
        ENC["Quadrature Magnetic\nEncoder (6-pin)"]
        LC["5 kg Load Cell +\nHX711 (24-bit ADC)"]
        ARM["3D-Printed Arm\n(6 Zero-Support FDM Parts)"]
    end

    UI <-->|"Serial Telemetry\n& Live Tuning"| IMP
    SG <-->|"θr Target &\nReal-Time Angle"| IMP
    IMP --> TQ --> VEL --> DZ --> MOT
    MOT --> ARM
    ARM --> ENC -->|"θ, ω"| IMP
    ENC -->|"ω"| VEL
    ARM --> LC --> HX -->|"Filtered Torque τ"| TQ
```

For the full control-loop breakdown, filtering rationale, and digital twin pipeline, see **[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md)**.

---

## Engineering Specifications

| Subsystem | Implementation Details |
| :--- | :--- |
| **Degrees of Freedom** | 1-DOF planar rotational joint (`±70°` physical safety stops, `±90°` software range) |
| **Control Frequency** | `1,000 Hz` (`Ts = 1 ms`), configurable `100 Hz – 10 kHz` via serial protocol |
| **Control Topology** | Discrete cascade (Tustin discretization): **Impedance → Torque PI → Lead Network + Velocity PI** with anti-windup and deadzone compensation |
| **Actuation** | JGA25-370 DC gearmotor (`12 V`, `N = 103:1`) driven by a **TB6612FNG** MOSFET H-bridge (`±12 V`, `20 kHz` PWM, minimal deadzone `+0.18 V / −0.22 V`) |
| **Position / Velocity Sensing** | Rear magnetic quadrature encoder with configurable EMA velocity filtering |
| **Force / Torque Sensing** | `5 kg` aluminum load cell (`d = 0.20 m` lever arm) + `24-bit` HX711 ADC on a dedicated non-blocking thread (~80 Hz) |
| **Outlier Rejection** | 5-sample median filter + 2nd-order Tustin Butterworth low-pass filter (`~36 Hz` effective cutoff) |
| **Mechanics** | 6 custom CAD parts engineered for flat-bed **FDM printing with zero supports** |
| **Telemetry & Serious Game** | Native multiplatform Rust desktop suite (macOS ARM64/Intel, Windows, Linux) supporting up to 10 live overlayed signals and 7 progressive torque levels (`0.50 – 3.50 N·m`) |
| **Digital Twin** | Blender 5.3 Cycles (`Metal GPU`) scene mapping live telemetry and Serious Game feeds directly onto 3D geometry |

---

## Verified Control & Experimental Results

- **Frequency-Domain Identification:** Second-order plant $G_v(s) = \dfrac{4415}{s^2 + 180.8s + 7774}$ with estimated physical parameters ($R_a$, $L_a$, $K_m$, $B_m$, $J_m$).
- **Inner Velocity Loop (PI + Lead):** Phase margin `PM = 67.38°`, overshoot `Mp < 1%`, settling time `ts ≈ 10 ms` at `1 kHz` (`Ts = 1 ms`).
- **Torque Loop (PI):** Nyquist stability `Z = 0`, minimum distance to critical point `d_min = 0.921` (`80 SPS`) / `0.665` (`10 SPS`); mixed-sensitivity noise attenuation **`-22.7 dB` (`>92%`)** against `HX711` `80/120 Hz` noise; bidirectional hardware tracking from **`-0.50` to `+0.72 N·m`** with clean `0.00 V` rest state.
- **Outer Impedance Loop:** **`63.8%`** RMS angular error reduction (`Kv = 0–10 N·m/rad`; human-in-the-loop validation `Kv,rms = 1.09` vs `1.00 N·m/rad` target). Virtual damping `Bv` yields **`46%`** velocity peak reduction, **`38%`** transient torque peak reduction, and **`0%`** overshoot.
- **Verification & Documentation:** **`80` passing unit tests** (`46 monitor + 34 protocol`, `0` failed), configurable torque safety limits, 4 clinical Serious Game therapy modes, and a **20-page IEEE LaTeX report**.

---

## Live Control Signals

<p align="center">
  <img src="assets/06_control_signals.png" alt="Live Multi-Channel Control Signals" width="90%" />
</p>

*Real-time capture from the custom Rust monitoring suite tracking reference, position, velocity, torque, error, and control effort.*

---

## Intellectual Property & Source Availability

> **Note:** To protect ongoing academic research and manufacturing IP, this public repository intentionally serves as a **technical portfolio showcase**.  
> The following artifacts remain **private**:
> - Production ESP32-S3 Rust firmware and desktop monitor source code
> - Manufacturing CAD assemblies (`.step`, `.stl`, Fusion 360 scripts)
> - Source Blender project files (`.blend`) and academic documentation

---

## Collaboration & Inquiries

Developed by **Juan Felipe Bonilla Albarracín** — Electronic & Control Engineering student focused on **embedded Rust, robotic control systems, PCB/CAD design, and photorealistic 3D product visualization**.

- Interested in a **technical walkthrough**, **collaboration**, or **custom control / hardware / 3D digital twin work**?
- Reach out via **GitHub** ([@JuanFelipeBonilla](https://github.com/JuanFelipeBonilla)) or **Email** ([jfbonilla94@gmail.com](mailto:jfbonilla94@gmail.com)).

---

*If you found this showcase interesting, consider starring the repository to support open engineering documentation.*
