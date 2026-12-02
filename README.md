# Aeroelastic Flutter & Limit-Cycle Oscillations (LCO) Mitigation in High-Aspect-Ratio Structures

[![Collaborated with Google Gemini](https://img.shields.io/badge/AI%20Collaboration-Google%20Gemini-4285F4?style=for-the-badge&logo=googlegemini&logoColor=white)](https://gemini.google.com/)
[![ORCID](https://img.shields.io/badge/ORCID-0009--0004--6913--096X-A6CE39?style=for-the-badge&logo=orcid&logoColor=white)](https://orcid.org/0009-0004-6913-096X)
[![GitHub](https://img.shields.io/badge/GitHub-Abhishek1033ubuntu-181717?style=for-the-badge&logo=github&logoColor=white)](https://github.com/Abhishek1033ubuntu)
[![Sponsor](https://img.shields.io/badge/Support-PayPal-00457C?style=for-the-badge&logo=paypal&logoColor=white)](https://www.paypal.me/Abhishek1033ubuntu) 
[![DOI](https://img.shields.io/badge/DOI-10.5281%2Fzenodo.24741201-blue?style=for-the-badge&logo=zenodo&logoColor=white)](https://doi.org/10.5281/zenodo.24741201)  

**Author:** Abhishek Singh (Independent Researcher — No Organizational Affiliation)  
**GitHub:** [Abhishek1033ubuntu](https://github.com/Abhishek1033ubuntu) | **ORCID:** [0009-0004-6913-096X](https://orcid.org/0009-0004-6913-096X)  
**Sponsorship & Support:** [https://www.paypal.me/Abhishek1033ubuntu](https://www.paypal.me/Abhishek1033ubuntu)

---

## 1. Problem Statement & Physical Challenge

High-aspect-ratio lifting surfaces and slender aerospace structures experience non-linear coupling between unsteady compressible airflow and structural bending-torsion modes beyond a critical dynamic pressure (q_f). Because surrounding air, boundary-layer friction, and atmospheric turbulence are continuous non-linear systems that never provide a purely static input, airflow unsteadiness cannot be eliminated completely. Instead, engineering mitigation must prevent net positive aerodynamic energy transfer into coupled bending-torsion oscillations, suppress self-sustaining Limit-Cycle Oscillations (LCO), and avoid dangerous actuation traps (control-structure interaction/hinge stress) or heavy structural mass penalties that degrade speed and payload performance.

### Governing Coupled Dynamics (Standard Markdown Notation)

- Structural + nonlinear coupling + unsteady aerodynamic forcing:
  `[M] x'' + [C] x' + ([K_0] + [K_nl(x)]) x = F_aero(M_inf, q_inf, x, x', x'')`
- Transonic dynamic pressure:
  `q_inf = 0.5 * rho_inf * V_inf^2`
- Aspect ratio:
  `AR = b^2 / S`

---

## 2. Full Mitigation Pathway (From Problem Definition to Stress-Tested Solution)

1. **Regime & Envelope Calculation (No Guesswork):** Selected a high-aspect-ratio transonic benchmark (`M_inf = 0.82` cruise at `11,000 m` ISA altitude, `V_inf = 241.96 m/s`, `q_inf = 10.653 kPa`, span `b = 42.0 m`, area `S = 110.25 m^2`, `AR = 16.0`, `c_mac = 2.625 m`, target `C_L = 0.517`) with a `3.60 m` fuselage center-body (`y_fuselage = 1.80 m` half-width, `19.20 m` exposed semi-span per side).
2. **Step 1 — Curved Shape Optimum (Lowest Input Turbulence):** Parameterized Class-Shape Transformation (CST) airfoil sections and spanwise taper/sweep curves to minimize transonic shock excursion, C2 curvature roughness, and unsteady pitching-moment sensitivity. Converged to `t/c = 0.112`, taper ratio `0.380`, quarter-chord sweep `23.0 deg`, and aft-loaded camber centroid at `x/c = 0.538` (flattened upper rooftop + subtle aft camber to weaken shock oscillation and maintain attached flow).
3. **Step 2 — Passive Structural Suite (Measure 1 — Primary Winner):**
   - **Anisotropic Composite Box (`20%c` to `65%c`):** CNT-interleaved M55J ultra-high-modulus carbon/epoxy laminate (`[+20_4 / -45_3 / +45_3 / 0_2 / +20_2]_S`) with an impedance-graded viscoelastic mid-plane interleave, producing passive nose-down wash-out under upward bending and higher interlaminar shear margin.
   - **Bounded Non-Uniform Fibonacci Ribbing:** 22 non-uniform ribs across each `19.20 m` exposed semi-span with bay spacing bounded strictly between `0.427 m` and `1.707 m`, avoiding overly wide root bays while mistuning spanwise bay frequencies.
   - **High-Z Leading-Edge Inertial Balance:** Tapered Hafnium-Tungsten strip (`2.6 kg/m` at `8%c`) shifting the sectional center of gravity forward (`S_static` reduced from `11.50` to `1.40 kg*m/m`).
4. **Step 3 — Evaluation of Active / Shunted Add-Ons (Complication-to-Solution Audit):** Tested an energy-conserving RL-shunted PZT absorber (`Add-On #3A`) and a deadband `tanh`-capped 180-degree out-of-phase MFC strain canceller (`Add-On #3B`). While both remained stable once energy-conservation signs and coupling factors were corrected, **Measure 1 alone** already achieved `0.44 deg` steady-state torsion LCO (`2.74 deg` discrete gust peak) with zero power, zero actuators, and zero bondline shear fatigue—making Measure 1 superior on the complication-to-solution ratio.
5. **Step 4 — Full Dynamic Pressure & Multi-Atmospheric Stress Testing:** Swept `q_inf` from `5.0 kPa` to `22.0 kPa` and evaluated cold tropopause cruise (`11 km`), hot/moist low-altitude gust (`3 km`, `308.7 K`, `85% RH`), and extreme `18.0 kPa` + `18 m/s` gust conditions.

---

## 3. Summary of Simulation & Stress-Test Results

| Test / Metric | Unmitigated Baseline | Measure 1 (Passive Suite) | Engineering Outcome |
| :--- | :--- | :--- | :--- |
| **Critical Onset Dynamic Pressure (`q_f > 1.0 deg`)** | `6.00 kPa` | `21.00 kPa` | **+250.0% flutter/LCO boundary expansion** |
| **Cruise Steady-State Torsion (`11 km`, `M=0.82`)** | `13.17 deg` | `0.44 deg` (`1,286 uE`, `3.14 MPa`) | **PASS** (`< 0.50 deg` target met passively; `28.6%` of `4,500 uE` strain limit) |
| **Hot & Moist Low-Alt Gust (`3 km`, `308.7 K`, `85% RH`)** | — | `0.72 deg` SS (`6.19 deg` max, `2,380 uE`) | **Structurally Safe** (`52.9%` of strain allowable; forced buffeting under `15 m/s` gust) |
| **Extreme High-q Stress Corner (`18.0 kPa`, `18 m/s` gust)** | — | `0.85 deg` SS (`6.37 deg` max, `2,457 uE`) | **Structurally Safe** (`54.6%` of strain allowable; no divergence) |

---

## 4. Repository Contents

- `README.md` — Case study problem statement, mitigation pathway, results summary, badges, and sponsorship links.
- `References.md` — Intellectual property notice and verified literature/technical references with direct URLs.
- `aeroelastic_flutter_lco_mitigation.py` — Reproducible Python simulation script for CST shape optimization, bounded Fibonacci rib layout, Measure 1 passive response, dynamic pressure sweep, and multi-atmospheric stress tests.

---

## 5. AI Collaboration & Support

This investigation was developed with **Google Gemini** for iterative analytical structuring, numerical verification, and diagnostic debugging under independent researcher direction (`Abhishek Singh`, ORCID `0009-0004-6913-096X`). If you find this open technical case study useful, you can support ongoing independent research via PayPal: [https://www.paypal.me/Abhishek1033ubuntu](https://www.paypal.me/Abhishek1033ubuntu).
