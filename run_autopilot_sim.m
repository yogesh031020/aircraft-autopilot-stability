% run_autopilot_sim.m
% Closed-loop simulation of the Navion aircraft autopilot.
% Simulates altitude tracking and wind gust disturbance rejection.

clear; clc; close all;

% 1. Load parameters and design controllers
aircraft_parameters;
autopilot_design;

% 2. Define Simulation Time Parameters
dt = 0.05;          % Timestep (20 Hz controller rate)
t_end = 80;         % 80 seconds simulation
t_span = 0:dt:t_end;
n_steps = length(t_span);

% 3. SCENARIO 1: Altitude Step Command (Climb by 50 meters)
fprintf('Running Scenario 1: Altitude Command Step (Climb 50m)...\n');

% 5 States: [u; w; q; theta; h]
% Start at equilibrium (all perturbations = 0)
x = zeros(5, 1); 

h_ref = 50.0; % Target altitude change (meters)
e_h_integral = 0;

% Telemetry logging
states_log1  = zeros(5, n_steps);
delta_e_log1 = zeros(1, n_steps);
theta_ref_log1 = zeros(1, n_steps);

for i = 1:n_steps
    t = t_span(i);
    
    % Extract current states
    u_curr     = x(1);
    w_curr     = x(2);
    q_curr     = x(3);
    theta_curr = x(4);
    h_curr     = x(5);
    
    % --- Outer Loop: Altitude Controller (PI-D) ---
    e_h = h_ref - h_curr;
    e_h_integral = e_h_integral + e_h * dt;
    dh_dt = -w_curr + aircraft.V0 * theta_curr; % altitude rate
    
    theta_ref = Kp_h * e_h + Ki_h * e_h_integral - Kd_h * dh_dt;
    
    % Autopilot Saturation: Limit commanded pitch to +-15 degrees
    pitch_limit = deg2rad(15);
    theta_ref = min(max(theta_ref, -pitch_limit), pitch_limit);
    
    % --- Inner Loop: Pitch Controller (PD) ---
    e_theta = theta_curr - theta_ref;
    delta_e = Kp_theta * e_theta + Kd_theta * q_curr;
    
    % Actuator Saturation: Limit elevator deflection to +-25 degrees
    elev_limit = deg2rad(25);
    delta_e = min(max(delta_e, -elev_limit), elev_limit);
    
    % Log data
    states_log1(:, i) = x;
    delta_e_log1(i) = delta_e;
    theta_ref_log1(i) = theta_ref;
    
    % --- Integrate Flight Dynamics ---
    % Derivative equations:
    dxdt = zeros(5, 1);
    dxdt(1:4) = aircraft.A * x(1:4) + aircraft.B * delta_e;
    dxdt(5)   = -w_curr + aircraft.V0 * theta_curr; % dh/dt
    
    % Euler integration
    x = x + dxdt * dt;
end

% 4. SCENARIO 2: Wind Shear Disturbance Rejection
% Aircraft starts at cruise at target altitude h_ref = 0.
% At t = 10s, a vertical wind updraft of +8 m/s hits the aircraft for 4 seconds.
fprintf('Running Scenario 2: Wind Gust Disturbance Rejection...\n');

x = zeros(5, 1); % reset states
h_ref = 0.0;     % maintain cruise altitude
e_h_integral = 0;

states_log2  = zeros(5, n_steps);
delta_e_log2 = zeros(1, n_steps);
theta_ref_log2 = zeros(1, n_steps);
gust_log     = zeros(1, n_steps);

for i = 1:n_steps
    t = t_span(i);
    
    % Simulate Wind Updraft Gust (w_gust)
    % A 8 m/s upward vertical gust between 10 and 14 seconds
    w_gust = 0;
    if t >= 10 && t <= 14
        w_gust = 8.0; % positive vertical velocity perturbation
    end
    gust_log(i) = w_gust;
    
    % Extract states
    u_curr     = x(1);
    w_curr     = x(2); % Earth-relative vertical velocity (w)
    q_curr     = x(3);
    theta_curr = x(4);
    h_curr     = x(5);
    
    w_rel = w_curr + w_gust; % Relative vertical velocity felt by wing (includes gust)
    
    % --- Autopilot Logic ---
    e_h = h_ref - h_curr;
    e_h_integral = e_h_integral + e_h * dt;
    dh_dt = -w_curr + aircraft.V0 * theta_curr; % Ground-relative altitude rate
    
    theta_ref = Kp_h * e_h + Ki_h * e_h_integral - Kd_h * dh_dt;
    theta_ref = min(max(theta_ref, -pitch_limit), pitch_limit);
    
    e_theta = theta_curr - theta_ref;
    delta_e = Kp_theta * e_theta + Kd_theta * q_curr;
    delta_e = min(max(delta_e, -elev_limit), elev_limit);
    
    % Log data (we log state relative to equilibrium)
    states_log2(:, i) = x;
    delta_e_log2(i) = delta_e;
    theta_ref_log2(i) = theta_ref;
    
    % --- Dynamics Update ---
    dxdt = zeros(5, 1);
    % Note that the gust w_gust directly increases the w state derivative equations
    % because the aerodynamic force is a function of the relative airspeed w_rel
    x_for_dynamics = x(1:4);
    x_for_dynamics(2) = w_rel; % add gust to relative velocity for force calculations
    
    dxdt(1:4) = aircraft.A * x_for_dynamics + aircraft.B * delta_e;
    dxdt(5)   = -w_curr + aircraft.V0 * theta_curr; % Ground-relative climb rate
    
    x = x + dxdt * dt;
end

% Save results
save('autopilot_data.mat', 't_span', 'states_log1', 'delta_e_log1', 'theta_ref_log1', ...
     'states_log2', 'delta_e_log2', 'theta_ref_log2', 'gust_log');
fprintf('Simulation data saved to autopilot_data.mat.\n');

% Run visualization
visualize_autopilot;
