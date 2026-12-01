# bilateral-haptic-surgical-asic
Closed-loop bilateral haptic feedback ASIC (IHP 130nm SG13G2) &amp; SiPh FBG interrogator for surgical robotics: 3.3V tip-force AFE + 10-bit SAR ADC, 1.2V haptic scaling/passivity DSP, closed-loop motor torque PWM pre-driver, and safety watchdog.

# Bilateral Haptic Feedback ASIC & Silicon Photonics Interrogator (`IHP 130nm SG13G2`)

**Author:** Uzair Mahmood Ishaq | BEng (Hons) Mechatronics & Robotic Engineering  
**Target Process:** IHP `SG13G2` 130nm SiGe BiCMOS Open PDK (`3.3 V` Thick-Oxide Analog / `1.2 V` Thin-Oxide Digital)

---

## 1. Engineering Scope & Motivation

Precision force-feedback actuators—used in teleoperated robotics, medical haptic interfaces, and industrial force-control systems—require tight coordination between low-level sensor conditioning, deterministic safety interlocks, and closed-loop motor current regulation. 

This repository serves as a complete, end-to-end mixed-signal IC design and verification study implemented on the **IHP `SG13G2` 130nm BiCMOS Open PDK**. Rather than relying on discrete off-the-shelf boards, the project integrates a `3.3 V` sensor analog front-end, a `10-bit` SAR ADC, a synthesized `1.2 V` fixed-point haptic scaling and PI current-control DSP, a dead-time half-bridge gate pre-driver, and a parametric silicon photonics FBG readout model—practicing full schematic-to-GDSII, PVT corner, and mixed-signal co-simulation workflows.


---

## 2. System Architecture

The chip integrates two physical domains—the **Patient-Side Surgical Instrument Tip** and the **Surgeon-Side Shoulder/Hand Haptic Actuator**—onto a single mixed-signal architecture:

```text
   PATIENT SIDE (Surgical Instrument Tip)                 SURGEON CONSOLE (Hand / Shoulder Exoskeleton)
┌──────────────────────────────────────────┐           ┌───────────────────────────────────────────────┐
│ [350 Ω Strain Gauge / SiPh FBG Sensor]   │           │ [Surgeon Shoulder / Hand Haptic Actuator]     │
│                  │                       │           │        ▲                            │         │
│                  ▼                       │           │        │ (Torque ∝ I_coil)          ▼         │
│  1. [3.3V In-Amp + 10-bit SAR ADC]       │           │  4. [3.3V Half-Bridge Pre-Driver & Current    │
│                  │                       │           │      Sense AFE (50 mΩ Shunt + Diff Amp)]     │
└──────────────────┼───────────────────────┘           └────────▲────────────────────────────┬─────────┘
                   │ (SPI: F_tip)                               │ (PWM_H / PWM_L)            │ (I_sense)
                   ▼                                            │                            ▼
┌──────────────────────────────────────────────────────────────────────────────────────────────────────┐
│  2. [1.2V Digital Haptic DSP Core]  ──►  3. [PI Torque Controller + Dead-Time PWM + Safety Clamp]    │
│     • Force Amplification (1x–32x)          • Inner current loop cancels back-drive friction so      │
│     • Passivity Damper (Stability)            free-air motion feels weightless                       │
│     • Sub-µs Hardware Safety Interlock      • Non-overlapping dead-time prevents shoot-through       │
└──────────────────────────────────────────────────────────────────────────────────────────────────────┘
