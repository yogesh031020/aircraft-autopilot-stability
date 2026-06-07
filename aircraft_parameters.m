% aircraft_parameters.m
% Defines the longitudinal state-space model of the Navion aircraft.
%
% States: x = [u; w; q; theta]
% where:
%   u     : Forward speed perturbation (m/s)
%   w     : Downward speed perturbation (m/s) (Alpha AoA approx: w/V0)
%   q     : Pitch rate (rad/s)
%   theta : Pitch angle (rad)
%
% Input: u = [delta_e] (Elevator deflection in radians)

% Cruise Flight Parameters (Navion general aviation aircraft)
aircraft.V0 = 53.6;     % Cruise velocity (m/s) (~176 ft/s)
aircraft.g  = 9.81;     % Gravity (m/s^2)

% Longitudinal State-Space Matrices (Standard Navion at sea level cruise)
aircraft.A = [
    -0.045,   0.036,   0.0,   -9.81;
    -0.370,  -2.02,   53.6,    0.0;
     0.0019, -0.040,  -2.99,   0.0;
     0.0,     0.0,     1.0,    0.0
];

aircraft.B = [
     0.0;
    -6.16;
   -18.4;
     0.0
];

aircraft.C = eye(4); % Output matches state vector directly
aircraft.D = zeros(4, 1);

fprintf('Navion flight parameters and state-space matrices loaded.\n');
