# bilateral-haptic-surgical-asic
Closed-loop bilateral haptic feedback ASIC (IHP 130nm SG13G2) &amp; SiPh FBG interrogator for surgical robotics: 3.3V tip-force AFE + 10-bit SAR ADC, 1.2V haptic scaling/passivity DSP, closed-loop motor torque PWM pre-driver, and safety watchdog.

# Bilateral Haptic Feedback ASIC & Silicon Photonics Interrogator (`IHP 130nm SG13G2`)

**Author:** Uzair Mahmood Ishaq | BEng (Hons) Mechatronics & Robotic Engineering  
**Target Process:** IHP `SG13G2` 130nm SiGe BiCMOS Open PDK (`3.3 V` Thick-Oxide Analog / `1.2 V` Thin-Oxide Digital)

---

## 1. Engineering Motivation & Problem Statement

During hands-on hardware integration and system fault-finding on surgical robotic platforms and wearable telerobotics controllers, a recurring limitation stands out: **the lack of true kinesthetic force reflection back to the surgeon.**

In most commercial surgical systems, surgeons rely almost entirely on visual cues (observing tissue deformation on a 3D monitor) to estimate grip and palpation forces. Microsurgical tissue interactions often involve forces below $0.1\text{ N}$—too small for human proprioception to register without amplification—while sending raw tip forces through standard software/OS communication stacks introduces milliseconds of latency and timing jitter. In bilateral teleoperation control, loop latency injects phase lag that causes haptic actuators on the surgeon's hand or shoulder exoskeleton to buzz, chatter, or become unstable at realistic force-amplification gains.

This repository documents the end-to-end architecture, transistor-level design, RTL verification, physical layout (DRC/LVS/PEX), and electro-optical co-simulation of a **dedicated mixed-signal bilateral haptic ASIC** designed to close the force-reflection loop with **sub-$10\ \mu\text{s}$ deterministic hardware latency**.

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
