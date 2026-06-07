% autopilot_design.m
% Designs the Pitch-Hold (inner loop) and Altitude-Hold (outer loop) autopilots.
% Computes stability margins (Bode) and designs the root locus gains.

% Ensure parameters are loaded
if ~exist('aircraft', 'var')
    aircraft_parameters;
end

% 1. Create State-Space System
sys_ss = ss(aircraft.A, aircraft.B, aircraft.C, aircraft.D);
sys_tf = tf(sys_ss);

% Extract Transfer Function G_theta(s) = theta(s)/delta_e(s)
% State indices: 1:u, 2:w, 3:q, 4:theta
G_theta = sys_tf(4, 1);
G_theta = minreal(G_theta); % Cancel common poles/zeros

fprintf('\n================== AUTOPILOT CONTROL DESIGN ==================\n');
fprintf('Pitch Angle to Elevator Transfer Function G_theta(s):\n');
disp(G_theta);

% 2. Inner-Loop Pitch Controller Design
% We use Proportional-Derivative (PD) control to increase short-period damping.
% delta_e = Kp * (theta_ref - theta) - Kd * q
%
% Let's define the open-loop system for Bode analysis:
% We want to analyze the open-loop system with pitch angle feedback.
% In terms of classic loop transfer function: L_theta(s) = C_theta(s) * G_theta(s)
% Since q = s * theta, a PD controller can be written as C_theta(s) = Kp + Kd * s.
Kp_theta = 1.5;    % Proportional gain (positive because delta_e > 0 pitches nose down)
Kd_theta = 0.35;   % Derivative/pitch rate damping gain

C_theta = tf([Kd_theta, Kp_theta], 1);
L_theta = -C_theta * G_theta; % Open-loop loop transfer function (negated for negative feedback)

% Calculate Gain and Phase margins
[GM, PM, Wcg, Wcp] = margin(L_theta);
GM_db = 20 * log10(GM);

fprintf('Pitch-Loop (Inner Loop) Stability Margins:\n');
fprintf('  Gain Margin : %.2f dB (at %.2f rad/s)\n', GM_db, Wcg);
fprintf('  Phase Margin: %.2f deg (at %.2f rad/s)\n', PM, Wcp);

% Check FAA stability requirements (typically PM > 45 deg, GM > 6 dB)
if PM > 45 && GM_db > 6
    fprintf('  >> Meets FAA autopilot stability criteria.\n');
else
    fprintf('  >> Warning: Does not meet standard FAA stability criteria.\n');
end

% 3. Plot Root Locus and Bode plot for the Pitch Loop
fig_rl = figure('Name', 'Pitch Loop Root Locus', 'NumberTitle', 'off', 'Position', [100, 100, 700, 500]);
rlocus(-G_theta);
grid on;
title('Root Locus of Pitch Angle Transfer Function G_{\theta}(s)');

try
    outputDir = fileparts(mfilename('fullpath'));
    saveas(fig_rl, fullfile(outputDir, 'pitch_root_locus.png'));
    fprintf('Saved pitch root locus plot as pitch_root_locus.png\n');
catch ME
    fprintf('Warning: Failed to save root locus: %s\n', ME.message);
end

fig_bode = figure('Name', 'Pitch Loop Bode Diagram', 'NumberTitle', 'off', 'Position', [150, 150, 800, 600]);
margin(L_theta);
grid on;
title('Bode Diagram: Pitch Loop Frequency Response (Stability Margins)');

try
    outputDir = fileparts(mfilename('fullpath'));
    saveas(fig_bode, fullfile(outputDir, 'pitch_bode_margins.png'));
    fprintf('Saved pitch Bode plot as pitch_bode_margins.png\n');
catch ME
    fprintf('Warning: Failed to save Bode plot: %s\n', ME.message);
end

% 4. Outer-Loop Altitude Controller Design
% Altitude rate: dh/dt = -w + V0 * theta
% We command desired pitch theta_ref from altitude error using a PI controller:
% theta_ref = Kp_h * (h_ref - h) + Ki_h * integral(h_ref - h)
Kp_h = 0.012;   % Proportional gain (rad/m)
Ki_h = 0.0015;  % Integral gain (rad/m*s)
Kd_h = 0.005;   % Optional derivative gain for altitude damping

fprintf('\nAltitude-Loop (Outer Loop) Control Gains:\n');
fprintf('  Proportional Gain Kp_h: %.4f rad/m\n', Kp_h);
fprintf('  Integral Gain Ki_h    : %.4f rad/m*s\n', Ki_h);
fprintf('==============================================================\n\n');
