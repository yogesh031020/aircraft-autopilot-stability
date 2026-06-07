# ✈️ Aircraft Autopilot & Stability Analysis (MATLAB)

An industry-grade classical GNC (Guidance, Navigation, and Control) project modeling the longitudinal flight dynamics of a **Navion** general aviation aircraft. It evaluates open-loop stability modes, checks frequency-domain robustness margins (Bode and Root Locus), and designs a cascading multi-loop autopilot (Pitch-Hold & Altitude-Hold) with actuator saturation constraints and wind shear gust rejection.

---

## 📊 Performance & Telemetry Results

### 1. Open-Loop Pole-Zero Map
Identifies the natural stability modes of the airframe (Short-Period and Phugoid conjugate pole pairs) on the complex $s$-plane.
![Open Loop Poles](open_loop_poles.png)

### 2. Frequency-Domain Stability Margins (Bode Plot)
Ensures the closed-loop system is certified safe against atmospheric modeling errors.
*   **Gain Margin:** Tells us how much the control gains can be amplified before instability.
*   **Phase Margin:** Tells us how much phase lag (e.g., sensor delay) can be tolerated.
![Pitch Bode Margins](pitch_bode_margins.png)
![Pitch Root Locus](pitch_root_locus.png)

### 3. Scenario 1: Altitude Step Command (Climb 50m)
Demonstrates the cascading PI-D altitude controller commanding pitch ($\theta_{ref}$), which the inner PD pitch controller tracks using elevator deflections ($\delta_e$).
![Climb Telemetry](autopilot_climb_telemetry.png)

### 4. Scenario 2: Wind Shear Disturbance Rejection
Tests the autopilot's resilience when hit by a **+8 m/s vertical wind updraft gust** lasting for 4 seconds. The autopilot commands a pitch-down nose correction to dump lift and maintain cruise altitude.
![Gust Rejection Telemetry](autopilot_gust_rejection_telemetry.png)

---

## 📈 System Equations

### 1. State Vector (5-Dimensional Augmented)
$$\mathbf{x} = \begin{bmatrix} u & w & q & \theta & h \end{bmatrix}^T$$
*   $u$: Forward speed perturbation (m/s)
*   $w$: Downward speed perturbation (m/s) (related to Angle of Attack $\alpha \approx w/V_0$)
*   $q$: Pitch rate (rad/s)
*   $\theta$: Pitch angle (rad)
*   $h$: Altitude perturbation (meters)

### 2. Control System Design
*   **Inner Loop (Pitch Tracker):** Deflects the elevator ($\delta_e$) to track pitch commands:
    $$\delta_e = K_{p,\theta} (\theta - \theta_{ref}) - K_{d,\theta} q$$
*   **Outer Loop (Altitude Hold):** Commands pitch based on altitude errors:
    $$\theta_{ref} = K_{p,h} (h_{ref} - h) + K_{i,h} \int (h_{ref} - h) dt - K_{d,h} \dot{h}$$

---

## 📂 File Map
*   **[aircraft_parameters.m](file:///D:/Drone_Projects/Aircraft-Autopilot-Stability-MATLAB/aircraft_parameters.m)**: Defines Navion aerodynamic derivatives and builds the state-space matrices.
*   **[stability_analysis.m](file:///D:/Drone_Projects/Aircraft-Autopilot-Stability-MATLAB/stability_analysis.m)**: Computes and categorizes Phugoid and Short-Period modes (frequency and damping).
*   **[autopilot_design.m](file:///D:/Drone_Projects/Aircraft-Autopilot-Stability-MATLAB/autopilot_design.m)**: Derives transfer functions and generates Root Locus and Bode plot stability margins.
*   **[run_autopilot_sim.m](file:///D:/Drone_Projects/Aircraft-Autopilot-Stability-MATLAB/run_autopilot_sim.m)**: Executes the 20 Hz discrete closed-loop simulation (Step Climb & Wind Shear).
*   **[visualize_autopilot.m](file:///D:/Drone_Projects/Aircraft-Autopilot-Stability-MATLAB/visualize_autopilot.m)**: Exports climb tracking, wind gust recovery, and stability plots as PNG.

---

## 🚀 How to Run in MATLAB Online
1.  Open **[MATLAB Online](https://matlab.mathworks.com/)**.
2.  In the files sidebar, create a new folder named `Aircraft_Autopilot`.
3.  Upload the 5 `.m` files from this directory.
4.  Run `run_autopilot_sim` in the Command Window.
5.  Wait for the plots to export and download your `.png` files!
