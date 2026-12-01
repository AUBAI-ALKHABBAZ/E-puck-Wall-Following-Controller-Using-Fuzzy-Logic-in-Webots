# E-puck Wall-Following Controller Using Fuzzy Logic in Webots

A Mamdani-type **Fuzzy Logic Controller (FLC)** implemented in Python (`scikit-fuzzy`) for autonomous wall-following navigation using the **e-puck** mobile robot inside the **Webots** simulator. The controller features real-time graphical visualization of membership functions and live inference indicators without freezing the simulation GUI.

📺 **Demo Video:** [Watch Simulation on YouTube](http://www.youtube.com/watch?v=ejg5qlFIPP8)

---

## 📋 Overview

Autonomous mobile robots operating in unstructured environments face sensor noise and nonlinear dynamics that make rigid binary thresholds ineffective. This project solves the right-wall-following problem by translating distance errors from the e-puck's infrared (IR) proximity sensors into smooth differential wheel speed corrections.

### Key Features
* **Mamdani Fuzzy Inference System:** Uses linguistic rules to map distance errors to angular/speed corrections.
* **Chattering Prevention:** Employs **Trapezoidal Membership Functions** with a flat plateau at the zero-error zone (`ZE`) to eliminate rapid oscillations when aligned with a wall.
* **Real-Time Dual Display Visualization:** Renders live membership function graphs and moving indicators (`V`) directly inside two Webots `Display` devices (`Display 1` for input error, `Display 2` for defuzzified output).
* **Differential Drive Control:** Dynamically adjusts left and right stepper motor velocities around a base cruising speed.

---

## 🧠 Fuzzy Controller Architecture

The control loop runs at a simulation timestep of `64 ms` and follows four core fuzzy inference stages:

### 1. Fuzzification (Input: `Distance_Error`)
* **Sensors Used:** Front-right and side IR proximity sensors (`ps0`, `ps1`, `ps2`).
* **Error Calculation:**
  $$\text{Error} = \text{SETPOINT\_IDEAL} - \text{Sensor\_Reading}$$
  *(where `SETPOINT_IDEAL = 130`)*
* **Universe of Discourse:** `[-200, 200]`
* **Membership Functions (Triangular - `trimf`):**

| Linguistic Term | Meaning | Parameters `[a, b, c]` |
| :--- | :--- | :--- |
| **`NB`** (Negative Big) | Robot is very close / touching the wall | `[-200, -200, -50]` |
| **`NS`** (Negative Small) | Robot is slightly too close to the wall | `[-80, -40, 0]` |
| **`ZE`** (Zero) | Robot is at the ideal distance | `[-40, 0, 40]` |
| **`PS`** (Positive Small) | Robot is slightly far from the wall | `[0, 40, 80]` |
| **`PB`** (Positive Big) | Robot is far from the wall / losing wall | `[50, 200, 200]` |

---

### 2. Knowledge Base & Inference (If-Then Rules)
Five expert rules govern the steering response (`Speed_Correction`):

1. **IF** `Distance_Error` is **`NB`** **THEN** `Speed_Correction` is **`RL`** *(Sharp Right Turn)*
2. **IF** `Distance_Error` is **`NS`** **THEN** `Speed_Correction` is **`RS`** *(Gentle Right Turn)*
3. **IF** `Distance_Error` is **`ZE`** **THEN** `Speed_Correction` is **`ZE`** *(Maintain Straight Path)*
4. **IF** `Distance_Error` is **`PS`** **THEN** `Speed_Correction` is **`LS`** *(Gentle Left Turn)*
5. **IF** `Distance_Error` is **`PB`** **THEN** `Speed_Correction` is **`LL`** *(Sharp Left Turn)*

---

### 3. Defuzzification (Output: `Speed_Correction`)
* **Method:** Centroid defuzzification via `skfuzzy.control.ControlSystemSimulation`.
* **Universe of Discourse:** `[-100, 100]`
* **Membership Functions (Trapezoidal - `trapmf`):**
  * **`RL` (Right Large):** `[-100, -100, -60, -20]`
  * **`RS` (Right Small):** *(Intermediate right correction)*
  * **`ZE` (Zero):** `[-15, 0, 0, 15]`
  * **`LS` (Left Small):** *(Intermediate left correction)*
  * **`LL` (Left Large):** `[20, 60, 100, 100]`

---

### 4. Motor Actuation
The crisp `Speed_Correction` output (`fuzzy_out`) is applied differentially to the base speed percentage (`Base Speed = 30%`, `MAX_SPEED = 6.28 rad/s`):

```python
left_speed_percentage  = normal_speed_percentage + fuzzy_out
right_speed_percentage = normal_speed_percentage - fuzzy_out
```

---

## 📊 Real-Time Webots Displays

To monitor controller behavior live during simulation:
* **Display 1 (`Distance Error`):** Plots the 5 triangular input membership functions (`NB`, `NS`, `ZE`, `PS`, `PB`) and tracks the live sensor error with a vertical cursor (`V`).
* **Display 2 (`Speed Correction`):** Plots the 5 trapezoidal output membership functions (`RL`, `RS`, `ZE`, `LS`, `LL`) and displays the resulting crisp `Fuzzy Out` value.

---

## 🛠️ Prerequisites & Setup

### Requirements
* **Webots** (R2023b or newer recommended)
* **Python 3.8+**
* **NumPy** & **SciKit-Fuzzy**

### Installation
1. Clone this repository:
   ```bash
   git clone [https://github.com/AUBAI-ALKHABBAZ/E-puck-Wall-Following-Controller-Using-Fuzzy-Logic-in-Webots.git]  (https://github.com/AUBAI-ALKHABBAZ/E-puck-Wall-Following-Controller-Using-Fuzzy-Logic-in-Webots.git)
    cd E-puck-Wall-Following-Controller-Using-Fuzzy-Logic-in-Webots
   ```
2. Install the required Python libraries:
   ```bash
   pip install numpy scikit-fuzzy
   ```
3. Open the world file (`.wbt`) inside **Webots**.
4. Ensure the `e-puck` robot node has two `Display` devices configured in its `extensionSlot` and its controller is set to `E-puck-Fuzzy-Logic`.
5. Run the simulation!

---

## 🎓 Academic Context
* **Institution:** Syrian Virtual University (SVU)
* **Course:** `BDM501` — Discrete Mathematics / Fuzzy Logic (Term `F25`)
