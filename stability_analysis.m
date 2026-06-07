% stability_analysis.m
% Analyzes the open-loop stability modes of the Navion aircraft.
% Identifies and prints the Short-Period and Phugoid oscillations.

% Ensure parameters are loaded
if ~exist('aircraft', 'var')
    aircraft_parameters;
end

% 1. Compute open-loop poles (eigenvalues of A)
poles = eig(aircraft.A);

fprintf('\n================== OPEN-LOOP STABILITY ANALYSIS ==================\n');
fprintf('Open-Loop Poles (Eigenvalues of A):\n');
for i = 1:4
    fprintf('  Pole %d: %+.4f %+.4fi\n', i, real(poles(i)), imag(poles(i)));
end

% 2. Separate Short-Period and Phugoid modes
% We identify them based on the magnitude of the poles (Short-Period is much faster)
[~, sort_idx] = sort(abs(poles), 'descend');
poles_sorted = poles(sort_idx);

poles_sp = poles_sorted(1:2); % Faster poles (Short-Period)
poles_ph = poles_sorted(3:4); % Slower poles (Phugoid)

% --- Short-Period Calculations ---
wn_sp = abs(poles_sp(1));
zeta_sp = -real(poles_sp(1)) / wn_sp;
period_sp = 2 * pi / (wn_sp * sqrt(1 - zeta_sp^2));

% --- Phugoid Calculations ---
wn_ph = abs(poles_ph(1));
zeta_ph = -real(poles_ph(1)) / wn_ph;
period_ph = 2 * pi / (wn_ph * sqrt(1 - zeta_ph^2));

fprintf('\n------------------ Short-Period Mode ------------------\n');
fprintf('  Poles            : %+.4f +- %.4fi\n', real(poles_sp(1)), imag(poles_sp(1)));
fprintf('  Natural Frequency: %.4f rad/s (%.2f Hz)\n', wn_sp, wn_sp / (2*pi));
fprintf('  Damping Ratio    : %.4f\n', zeta_sp);
fprintf('  Oscillation Period: %.2f seconds\n', period_sp);

fprintf('\n------------------ Phugoid Mode ------------------\n');
fprintf('  Poles            : %+.4f +- %.4fi\n', real(poles_ph(1)), imag(poles_ph(1)));
fprintf('  Natural Frequency: %.4f rad/s (%.2f Hz)\n', wn_ph, wn_ph / (2*pi));
fprintf('  Damping Ratio    : %.4f\n', zeta_ph);
fprintf('  Oscillation Period: %.2f seconds\n', period_ph);
fprintf('==================================================================\n\n');

% 3. Plot Open-Loop Poles on the s-plane
figure('Name', 'Open-Loop Pole-Zero Map', 'NumberTitle', 'off', 'Position', [100, 100, 600, 500]);
plot(real(poles_sp), imag(poles_sp), 'rx', 'MarkerSize', 12, 'LineWidth', 2.5, 'DisplayName', 'Short-Period'); hold on;
plot(real(poles_ph), imag(poles_ph), 'bo', 'MarkerSize', 10, 'LineWidth', 2.5, 'DisplayName', 'Phugoid');
grid on;
xline(0, 'k-', 'LineWidth', 1.0);
yline(0, 'k-', 'LineWidth', 1.0);
xlabel('Real Axis (seconds^{-1})');
ylabel('Imaginary Axis (rad/s)');
title('Navion Longitudinal Dynamics: Open-Loop Poles');
legend('show', 'Location', 'best');
axis([-3.5 0.5 -2.5 2.5]);

% Save plot
try
    outputDir = fileparts(mfilename('fullpath'));
    saveas(gcf, fullfile(outputDir, 'open_loop_poles.png'));
    fprintf('Saved open-loop poles plot as open_loop_poles.png\n');
catch ME
    fprintf('Warning: Failed to save poles plot: %s\n', ME.message);
end
