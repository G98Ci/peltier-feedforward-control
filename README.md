# Feedforward Disturbance Control on a Peltier Cell

**Process Modeling and Control laboratory** – MSc in Automation and Control of Complex Systems, University of Catania (A.Y. 2026/2027)

A small thermal bench: a heater warms one side of a Peltier cell, a fan cools the other side, and the temperature difference produces a voltage (Seebeck effect). The goal is to keep that voltage **constant at a set-point**, even when the fan speed changes.

A PI controller alone reacts only *after* the output has moved. Since the fan voltage is **known**, a **feedforward** term can correct the heater *in advance*. This project identifies the models, designs the controllers in MATLAB, simulates them, and runs them on an Arduino Uno.

---

## The setup

![Wiring schematic](docs/wiring_schematic.png)

| Part | Role | Arduino pin |
|---|---|---|
| Heater (0–6 V, via MOSFET) | **Control input** V_e | D9 (PWM) |
| Fan (0–12 V, via MOSFET) | **Known disturbance** V_f | D10 (PWM) |
| Peltier cell | **Controlled output** V_out | A2 |
| NTC 100k + 12.2 kΩ divider (×2) | Hot / cold side temperatures (Steinhart–Hart) | A0, A1 |

## Control scheme

```
                     known disturbance d = ΔV_f
                        │                 │
                  ┌─────▼─────┐      ┌────▼───┐
                  │ Feedforward│      │  H(s)  │
                  │    M(s)    │      └────┬───┘
                  └─────┬──────┘           │
 V_ref  +   e   ┌────┐  │ u_FF  ┌──────┐   ▼
 ──────►○──────►│ PI ├──►○─────►│ G(s) ├──►○──────┬──► V_out
        ▲-      └────┘          └──────┘          │
        └─────────────────────────────────────────┘
```

- **G(s)**: heater voltage → Peltier voltage
- **H(s)**: fan voltage → Peltier voltage (the disturbance path)
- **M(s) = −H(s) / G(s)**: the feedforward cancels the effect of the fan before it reaches the output

## 1. System identification

Both models were identified with `tfest` (2 poles, 1 zero) from open-loop step tests sampled at 0.2 s, and validated on a second dataset:

$$
G(s) = \frac{-0.00936\,s + 0.003026}{s^2 + 1.799\,s + 0.0315}
\qquad
H(s) = \frac{0.0004164\,s + 9.994\cdot 10^{-7}}{s^2 + 0.05534\,s + 0.0005638}
$$

| Model | Experiment | Fit (identification / validation) | DC gain |
|---|---|---|---|
| **G(s)** | Heater step, fan off (`nofan_id`, `nofan_val`) | 94.5% / 94.1% | 0.0961 V/V |
| **H(s)** | Fan step 6 → 12 V, heater fixed at 6 V (`fan_id`, `fan_val`) | 85.0% / 63.7% | 0.00177 V/V |

![H(s) identification](matlab/export/01_models_H.png)

## 2. Controller design

| Controller | Design | Result |
|---|---|---|
| **PI** | `pidtune` on G(s) | K_p = 15.146, K_i = 0.620 |
| **Static feedforward** | DC gain only: μ = −H(0)/G(0) | μ = −0.0185 V/V |
| **Dynamic feedforward** | M(s) = −H(s)/G(s), discretised with Tustin | 3rd-order filter, implemented on the Arduino as 3 cascaded 1st-order stages |

G(s) has a right-half-plane zero, so it is mirrored to the left half-plane before inverting it: otherwise M(s) would be unstable. The PI output is saturated to [0, 6] V, with clamping anti-windup.

## 3. Simulation results

The three strategies were simulated on four fan profiles. The table shows the **peak deviation** from the set-point (0.16 V) and the **IAE** (integral of the absolute error) after the disturbances start:

| Fan profile | PI only | PI + static FF | PI + dynamic FF |
|---|---|---|---|
| Single step 6 → 12 V | 23.0 mV · 1.61 V·s | 20.7 mV · 1.53 V·s | **10.0 mV · 0.39 V·s** |
| Standard multi-step | 24.7 mV · 5.11 V·s | 22.4 mV · 4.83 V·s | **10.1 mV · 1.22 V·s** |
| Random multi-step | 25.5 mV · 5.04 V·s | 23.7 mV · 4.67 V·s | **14.0 mV · 1.69 V·s** |
| Random multi-ramp | 24.2 mV · 5.50 V·s | 23.4 mV · 5.10 V·s | **9.2 mV · 1.63 V·s** |

![Standard multi-step simulation](matlab/export/03_sim_multistep_std.png)

## 4. Experimental results

The controllers were then run on the real bench (Arduino Uno, standard multi-step profile):

| Real test – standard multi-step | PI only | PI + dynamic FF |
|---|---|---|
| Peak deviation | 30.6 mV | **16.0 mV** |
| IAE | 4.48 V·s | **2.44 V·s** |

![Experimental comparison](matlab/export/06_exp_multistep_std_exp_comparison.png)

The measured peaks include the ADC quantization noise (one ADC step ≈ 4.9 mV on the Peltier voltage).

## Conclusions

- **PI only** is purely reactive: it acts only after V_out has already moved, so it has the largest peaks and the slowest recovery.
- **Static feedforward** uses only the DC gain and ignores the thermal dynamics: the improvement over the PI is small (3–10% on the peak).
- **Dynamic feedforward** compensates both the gain and the transient: in simulation it reduces the peak by **45–62%** and the IAE by **66–76%** compared with the PI alone. On the real bench it roughly **halves both the peak and the IAE**.
- The real improvement is smaller than the simulated one. Likely causes: model errors (H(s) validates at 64%), ADC noise, the plant changing with the airflow, and the fact that the logged tests used the feedforward coefficients currently in the firmware, which come from an earlier identification (`main.m` prints the coefficients for the final models).

## Repository structure

```
peltier-feedforward-control/
├── README.md
├── docs/
│   └── wiring_schematic.png
├── matlab/
│   ├── main.m                ← run this: identification, design, simulations
│   ├── lab_tools.m           ← function library used by main.m
│   ├── data/                 ← identification datasets + real closed-loop tests (CSV)
│   └── export/               ← figures generated by main.m
└── firmware/
    ├── peltier_controller/   ← PI + static / dynamic feedforward (Arduino Uno)
    └── ntc_peltier_logger/   ← simple logger for temperatures and Peltier voltage
```

## How to run

**MATLAB** (needs the Control System and System Identification toolboxes):

1. Set `matlab/` as the current folder.
2. Run `main.m`. It identifies G(s) and H(s), prints the controller parameters and simulates the four profiles. The figures are saved in `matlab/export/`.

**Arduino**:

1. Open `firmware/peltier_controller/peltier_controller.ino`.
2. In the *TEST CONFIGURATION* section choose the fan profile (`INPUT_PROFILE`) and the controller (`CONTROL_MODE`).
3. Upload it to the Arduino Uno and log the CSV from the serial port (115200 baud).

> ⚠️ Check every connection with a multimeter before switching on the 6 V and 12 V supplies, and keep a common ground between the power supply and the Arduino. The firmware switches the heater off if the hot side reaches 85 °C.

## Possible improvements

- Account for the dependence of G(s) on the fan speed (the plant changes with the airflow)
- Gain-scheduled or adaptive feedforward for large fan variations
- Better filtering of the ADC noise on the Peltier voltage
