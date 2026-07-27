%% Open-Loop FOPDT Transfer Function Fit: Peltier Cooling Phase
% Fits: T(t) = T_initial                                    for t < L
%       T(t) = T_final - (T_final - T_initial)*exp(-(t-L)/tau)   for t >= L
%
% Corresponds to the open-loop transfer function:
%   G(s) = K * e^(-Ls) / (tau*s + 1)
%
% Uses the ORIGINAL hvac_log_final.csv data directly (no reindexing needed).
% PWM turns ON at t=136s and OFF at t=450s (confirmed from the raw data).
% We fit the clean cooling-down window t=100 to t=448 -- this starts
% right at the flat pre-step baseline (confirmed flat by this point,
% verified against the earlier recovery tail from t=2-100) and ends
% right before PWM turns off, avoiding the second, incomplete recovery
% step at the tail of the file.
%
% Uses ONLY base MATLAB (fminsearch) -- no toolboxes required.

clear; clc; close all;

%% 1. Load the full original dataset
data = readtable('hvac_log_PeltierCooling.csv');
t_full = data.time_s;
T_full = data.temp_C;
pwm_full = data.peltier_pwm;

%% 2. Trim to the confirmed clean cooling-down window
mask = (t_full >= 100) & (t_full <= 448);
t = t_full(mask);
T = T_full(mask);

%% 3. Initial parameter guesses
T_initial_guess = T(1);
T_final_guess = T(end);
tau_guess = 60;
L_guess = 136;   % matches the known PWM-on time in this file's absolute clock

p0 = [T_initial_guess, T_final_guess, tau_guess, L_guess];

%% 4. Define the FOPDT model as a function
% p(1) = T_initial, p(2) = T_final, p(3) = tau, p(4) = L
fopdtModel = @(p, t) p(1) + (p(2) - p(1)) .* (t >= p(4)) .* ...
                      (1 - exp(-(t - p(4)) ./ max(p(3), 1e-6)));

%% 5. Cost function for fminsearch (sum of squared error)
costFun = @(p) sum((T - fopdtModel(p, t)).^2);

%% 6. Run the fit
p_fit = fminsearch(costFun, p0, optimset('MaxFunEvals', 20000, 'MaxIter', 20000));

T_initial_fit = p_fit(1);
T_final_fit   = p_fit(2);
tau_fit       = p_fit(3);
L_fit         = p_fit(4);

fprintf('--- Open-Loop FOPDT Fit Results (Peltier Cooling Phase) ---\n');
fprintf('T_initial: %.3f C\n', T_initial_fit);
fprintf('T_final:   %.3f C\n', T_final_fit);
fprintf('Tau:       %.3f s\n', tau_fit);
fprintf('Dead time (L, absolute): %.3f s\n', L_fit);
fprintf('Dead time (relative to PWM-on at t=136): %.3f s\n', L_fit - 136);
fprintf('L / tau ratio: %.3f\n\n', (L_fit-136)/tau_fit);

fprintf('Open-loop transfer function:\n');
fprintf('  G(s) = %.3f * e^(-%.2fs) / (%.2fs + 1)\n\n', ...
    (T_final_fit - T_initial_fit), L_fit-136, tau_fit);

%% 7. Plot: dataset with PWM step markers and the fit overlaid
figure;
plot(t_full, T_full, 'o', 'MarkerSize', 3, 'DisplayName', 'Measured Data'); hold on;
t_smooth = linspace(min(t), max(t), 1000);
plot(t_smooth, fopdtModel(p_fit, t_smooth), '-', 'LineWidth', 2, 'DisplayName', 'FOPDT Fit');
xline(136, ':r', 'PWM ON', 'LabelVerticalAlignment', 'bottom');
xline(450, ':b', 'PWM OFF', 'LabelVerticalAlignment', 'bottom');
xline(L_fit, '--k', 'Fitted dead time');
xlabel('Time (s)');
ylabel('Temperature (°C)');
title(sprintf('Open-Loop FOPDT Fit: \\tau = %.2f s, L = %.2f s (relative to step)', tau_fit, L_fit-136));
legend('Location', 'best');
grid on;
xlim([0, 460]);

%% 8. Residuals plot (fit quality check, only over the fitted region)
T_fit_at_data_points = fopdtModel(p_fit, t);
residuals = T - T_fit_at_data_points;

figure;
plot(t, residuals, 'o', 'MarkerSize', 4);
yline(0, '--k');
xlabel('Time (s)');
ylabel('Residual (Measured - Fitted) °C');
title('Residuals: should look like random scatter around zero');
grid on;

%% 9. Goodness of fit (R-squared)
SS_res = sum(residuals.^2);
SS_tot = sum((T - mean(T)).^2);
R_squared = 1 - SS_res/SS_tot;
fprintf('R-squared: %.4f (closer to 1 = better fit)\n', R_squared);
