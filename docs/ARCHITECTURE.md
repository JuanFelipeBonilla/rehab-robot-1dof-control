# System Architecture & Control Design

This document summarizes the engineering architecture of the **1-DOF Upper-Limb Rehabilitation Robot** without exposing proprietary source code, CAD manufacturing files, or academic reports.

---

## 1. Discrete Cascade Control Loop (`Ts = 1 ms` / `1 kHz`)

In robotic rehabilitation, moving a joint aggressively is unsafe. The controller prioritizes **smooth physical interaction (haptic transparency)** and **bounded actuation** by nesting three discrete loops discretized via the **bilinear (Tustin) transform**:

```text
  θ_ref ──►(+)──►[ Virtual Impedance ]──► τ_ref ──►(+)──►[ Torque PI ]──► ω_ref ──►(+)──►[ Lead Filter ]──►[ Velocity PI ]──►[ Opt. Light DZ Comp. ]──► Plant (JGA25 + TB6612FNG)
            ▲      Kv·e − Bv·ω                      ▲      Anti-windup             ▲         (Tustin)         Anti-windup         (+0.18 V / −0.22 V)            │   │
            │                                       │                              │                                                                 │   │
            └─────────────── θ (Encoder) ───────────┼──────────────────────────────┘◄────────────────────────── ω (Filtered EMA) ────────────────────┘   │
                                                    │                                                                                                    │
                                                    └──────────────────────────── τ (5 kg Load Cell + HX711, Median-5 + Butterworth 36 Hz) ──────────────┘
```

### Design Highlights
- **Modular cascade stages:** Each loop (`Velocity`, `Torque`, `Position`) supports 1–6 series stages (discrete Tustin PID, lead/lag network, pole-zero filter, or manual up-to-4th-order IIR difference equation).
- **Virtual impedance law:**
  $$\tau_{\text{ref}} = K_v \cdot (\theta_{\text{ref}} - \theta) - B_v \cdot \omega$$
  Allowing stiffness ($K_v$) and damping ($B_v$) to be tuned live for compliant human-robot interaction.
- **Driver & optional light deadzone pre-compensation:** Actuated by a **TB6612FNG** MOSFET H-bridge (`±12 V`, `20 kHz` PWM) with practically negligible deadzone (`+0.18 V / −0.22 V`, `<1.9%` of full scale), requiring only optional light asymmetric compensation for low-speed smoothness during patient-guided exercises.
- **Variable sampling period:** Firmware supports adjusting the timer period (`100 µs – 10 ms`) for experimental stability and phase-margin studies.

---

## 2. Non-Blocking Force Sensing Pipeline (`HX711` + `5 kg` Load Cell)

Raw 24-bit HX711 readings can introduce single-sample spikes (10×–400× nominal signal) that destabilize a cascaded torque loop.

To eliminate outliers **without blocking the 1 kHz control thread**:
1. **Dedicated HX711 thread:** Actively polls every conversion (~80 Hz / 12.5 ms) independently from the `1 kHz` control timer.
2. **5-sample median filter:** Rejects isolated spurious spikes with minimal phase delay.
3. **2nd-order Butterworth low-pass filter (Tustin):** Effective cutoff near `36 Hz` (bounded by Nyquist at `fs = 80 Hz`), aligned just above the control loop crossover bandwidth to preserve phase margin.
4. **Atomic zero-order hold handoff:** Publishes filtered torque atomically (`f32`) for lock-free consumption by the `1 kHz` loop.
5. **Instant tare reset:** Clears median and biquad states upon tare command for immediate convergence.

---

## 3. Velocity Filtering & Safety Limits

- **Configurable EMA velocity filter:** Adjustable smoothing coefficient ($\alpha \in [0, 1]$) on quadrature encoder velocity estimates (`α = 0.25` default, $\tau \approx 4\text{ ms}$ at `1 kHz`).
- **Dual-layer safety limits:**
  - **Mechanical:** Two physical safety stop pins limiting travel to `±70°`.
  - **Software:** Clamped actuator voltage (`±12 V`), clamped reference speed (`ω_max`), and bounded progressive torque levels (`0.50 – 3.50 N·m`).

---

## 4. Multiplatform Telemetry Suite & Serious Game

Built in **Rust** for native performance on macOS (Apple Silicon & Intel), Windows, and Linux:
- **Live Telemetry Monitor:** Plots 1 to 10 customizable panels simultaneously with 11 selectable signals (real voltage, ideal voltage, velocity, velocity reference, torque, torque reference, position in rad/deg, error, force in N).
- **Standalone Serious Game Window:** Designed for dual-display clinical/lab setups:
  1. **Free Test Mode:** Real-time visualization while tuning controllers/filters.
  2. **Mouse Target Mode:** Click/drag along the `-90°` to `+90°` arc to command live `θ_ref`.
  3. **Progressive Torque Mode:** Timed pseudo-random targets (`|Δθ| ∈ [25°, 75°]`) that automatically step up maximum torque and $K_v$ every 3 successful hits across 7 safe levels.

---

## 5. Mechanical Design & Digital Twin Pipeline

1. **Zero-Support FDM Mechanics:** 6 functional parts designed around flat print beds to minimize material waste, avoid support removal artifacts, and maintain tight tolerances around the `JGA25-370` gearbox, magnetic encoder, bronze hex coupler, and `5 kg` load cell.
2. **Photorealistic Blender 5.3 Cycles Digital Twin:**
   - Exact `1 BU = 1 mm` engineering scale scene.
   - Kinematic rig (`Control_Angulo_q1`) synchronizing joint rotation with real hardware trials.
   - Live video texture mapping (`MOVIE` UV nodes) projecting real telemetry graphs and Serious Game captures onto holographic studio displays and the virtual monitor.
   - Rendered with **Cycles + Apple Silicon Metal GPU** and `AgX` color management.
