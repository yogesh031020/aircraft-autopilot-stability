% visualize_autopilot.m
% Plots the simulation telemetry for the Aircraft Autopilot.
% Generates climb response charts and wind gust recovery plots.

% Load simulation data
if exist('autopilot_data.mat', 'file')
    load('autopilot_data.mat');
else
    error('autopilot_data.mat not found. Run run_autopilot_sim.m first.');
end

t = t_span;

% =========================================================================
% FIGURE 1: SCENARIO 1 - ALTITUDE STEP RESPONSE (CLIMB)
% =========================================================================
fig1 = figure('Name', 'Autopilot Scenario 1: Altitude Climb Command', 'NumberTitle', 'off', 'Position', [100, 50, 1000, 800]);

% Subplot 1: Altitude Tracking
subplot(3, 1, 1);
plot(t, states_log1(5, :), 'b-', 'LineWidth', 2.0); hold on;
yline(50, 'r--', 'LineWidth', 1.5);
grid on;
legend('Actual Altitude (h)', 'Target Altitude (h_{ref})', 'Location', 'best');
ylabel('Altitude Change (m)');
title('Scenario 1: Altitude Step Command Tracking (50m Climb)');

% Subplot 2: Pitch Angle
subplot(3, 1, 2);
plot(t, rad2deg(states_log1(4, :)), 'b-', 'LineWidth', 1.8); hold on;
plot(t, rad2deg(theta_ref_log1), 'r--', 'LineWidth', 1.2);
grid on;
legend('Actual Pitch (\theta)', 'Commanded Pitch (\theta_{ref})', 'Location', 'best');
ylabel('Pitch Angle (deg)');

% Subplot 3: Elevator Input
subplot(3, 1, 3);
plot(t, rad2deg(delta_e_log1), 'k-', 'LineWidth', 1.5);
grid on;
yline(25, 'r:', 'LineWidth', 1.0);
yline(-25, 'r:', 'LineWidth', 1.0);
xlabel('Time (s)');
ylabel('Elevator Input \delta_e (deg)');
legend('Elevator Deflection', 'Physical Limits (\pm25\circ)', 'Location', 'best');

% Save Figure 1
try
    outputDir = fileparts(mfilename('fullpath'));
    saveas(fig1, fullfile(outputDir, 'autopilot_climb_telemetry.png'));
    fprintf('Saved climb tracking plot as autopilot_climb_telemetry.png\n');
catch ME
    fprintf('Warning: Failed to save climb plot: %s\n', ME.message);
end


% =========================================================================
% FIGURE 2: SCENARIO 2 - WIND GUST DISTURBANCE REJECTION
% =========================================================================
fig2 = figure('Name', 'Autopilot Scenario 2: Wind Shear Rejection', 'NumberTitle', 'off', 'Position', [150, 100, 1000, 850]);

% Subplot 1: Wind Gust Profile
subplot(4, 1, 1);
plot(t, gust_log, 'r-', 'LineWidth', 2.0);
grid on;
ylabel('Updraft Velocity (m/s)');
title('Scenario 2: +8 m/s Vertical Wind Shear Updraft Disturbance');
axis([0 80 -1 10]);

% Subplot 2: Altitude Deviation
subplot(4, 1, 2);
plot(t, states_log2(5, :), 'b-', 'LineWidth', 2.0); hold on;
yline(0, 'k--', 'LineWidth', 1.2);
grid on;
ylabel('Altitude Error (m)');
legend('Altitude Deviation (h)', 'Location', 'best');

% Subplot 3: Pitch angle response
subplot(4, 1, 3);
plot(t, rad2deg(states_log2(4, :)), 'b-', 'LineWidth', 1.8); hold on;
plot(t, rad2deg(theta_ref_log2), 'r--', 'LineWidth', 1.2);
grid on;
legend('Actual Pitch (\theta)', 'Commanded Pitch (\theta_{ref})', 'Location', 'best');
ylabel('Pitch Angle (deg)');

% Subplot 4: Elevator response
subplot(4, 1, 4);
plot(t, rad2deg(delta_e_log2), 'k-', 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('Elevator Deflection (deg)');
legend('Elevator Input \delta_e', 'Location', 'best');

% Save Figure 2
try
    outputDir = fileparts(mfilename('fullpath'));
    saveas(fig2, fullfile(outputDir, 'autopilot_gust_rejection_telemetry.png'));
    fprintf('Saved wind gust recovery plot as autopilot_gust_rejection_telemetry.png\n');
catch ME
    fprintf('Warning: Failed to save gust recovery plot: %s\n', ME.message);
end
