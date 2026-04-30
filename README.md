# Pure Pursuit vs Stanley — Path Tracking Controllers Comparison

[![Python](https://img.shields.io/badge/Python-3.8%2B-blue.svg)](https://www.python.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](https://opensource.org/licenses/MIT)

A comparative study of two geometric path tracking controllers — **Pure Pursuit** and **Stanley** — implemented in Python with a kinematic bicycle model and 2D simulation environment.

> **Course:** Autonomous Vehicles — Semester Project
> **Institution:** Széchenyi István University, Győr
> **Programme:** BSc Whole Vehicle Engineering

---

## Overview

Path tracking is a fundamental capability of autonomous vehicles. This project implements and quantitatively compares the two most widely-used geometric controllers in the field, using identical experimental conditions to ensure a fair comparison.

| Controller | Best mean CTE | Optimal parameter |
|------------|--------------:|------------------:|
| Pure Pursuit | **0.039 m** | L_d = 1.5 m |
| Stanley | **0.170 m** | k = 2.0 |

---

## Demo

![Animation](results/animation/comparison.gif)

*Both controllers tracking a sinusoidal reference path simultaneously.*

---

## Key Findings

- **Pure Pursuit** error grows monotonically with lookahead distance on smooth paths
- **Stanley** exhibits classical under-damped → over-damped transition with increasing gain
- Larger lookahead values produce visible **corner-cutting** at curvature extrema
- Both controllers achieve sub-meter accuracy on the test path

### Sensitivity Analysis

![Sensitivity](results/plots/01_sensitivity.png)

---

## Repository Structure

```
.
├── src/
│   └── main.py                 # Full implementation
├── results/
│   ├── plots/                  # Publication-quality figures
│   ├── data/                   # CSV exports of experimental sweeps
│   └── animation/              # Animated GIF of trajectory comparison
├── docs/
│   └── Theme_Description.pdf   # Project theme description (1 page)
├── requirements.txt
└── README.md
```

---

## Installation

```bash
# Clone the repository
git clone https://github.com/YOUR_USERNAME/pure-pursuit-stanley-comparison.git
cd pure-pursuit-stanley-comparison

# Install dependencies
pip install -r requirements.txt
```

---

## Usage

Run the full simulation, parameter sweep, and plot generation:

```bash
python src/main.py
```

This produces:
- Console output with descriptive statistics for both controllers
- Static comparison plots
- Live animated visualisation
- CSV files with all experimental data
- PNG figures in `results/plots/`

---

## Methodology

### Vehicle model
A **kinematic bicycle model** with the following parameters:
- Wheelbase `L = 2.5 m`
- Velocity `v = 5.0 m/s`
- Time step `dt = 0.1 s`

### Reference path
Sinusoidal path of 50 m length and 5 m amplitude, sampled at 500 points.

### Metrics
A unified **cross-track error (CTE)** is computed independently of each controller's internal logic, ensuring a fair comparison. For each run, the following statistics are logged:
- Mean, RMS, and maximum |CTE|
- Mean and maximum heading error
- Steps to goal

### Parameter sweep
| Controller | Parameter | Values tested |
|------------|-----------|---------------|
| Pure Pursuit | Lookahead distance L_d [m] | 1.5, 2.5, 3.5, 5.0, 7.0 |
| Stanley | Gain k | 0.1, 0.5, 1.0, 2.0, 3.0 |

---

## Results Summary

### Pure Pursuit

| L_d [m] | Mean CTE [m] | Max CTE [m] | RMS CTE [m] |
|--------:|-------------:|------------:|------------:|
| 1.5 | 0.039 | 0.503 | 0.084 |
| 2.5 | 0.085 | 0.762 | 0.171 |
| 3.5 | 0.192 | 1.021 | 0.294 |
| 5.0 | 0.443 | 1.450 | 0.557 |
| 7.0 | 0.884 | 2.350 | 1.052 |

### Stanley

| k | Mean CTE [m] | Max CTE [m] | RMS CTE [m] |
|--:|-------------:|------------:|------------:|
| 0.1 | 0.928 | 1.785 | 1.005 |
| 0.5 | 0.341 | 1.144 | 0.501 |
| 1.0 | 0.247 | 0.802 | 0.342 |
| 2.0 | 0.170 | 0.350 | 0.205 |
| 3.0 | 0.181 | 0.358 | 0.234 |

Full data available in `results/data/`.

---

## References

1. Coulter, R. C. (1992). *Implementation of the Pure Pursuit Path Tracking Algorithm*. Carnegie Mellon University.
2. Hoffmann, G. M., Tomlin, C. J., Montemerlo, M., & Thrun, S. (2007). *Autonomous Automobile Trajectory Tracking for Off-Road Driving: Controller Design, Experimental Validation and Racing*. American Control Conference.
3. Snider, J. M. (2009). *Automatic Steering Methods for Autonomous Automobile Path Tracking*. Carnegie Mellon University, Tech. Rep. CMU-RI-TR-09-08.
4. Sakai, A. (2024). *PythonRobotics: a Python code collection of robotics algorithms*. https://atsushisakai.github.io/PythonRobotics/

---

## License

This project is licensed under the MIT License.

---

## Author

**Tony [Last Name]**
BSc Whole Vehicle Engineering
Széchenyi István University, Győr
