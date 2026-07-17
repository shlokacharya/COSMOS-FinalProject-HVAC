%% Peltier Setpoint-Tracking Accuracy Analysis
% Analyzes how accurately a PWM/variable-power-controlled Peltier system
% holds a target room temperature, using logged real-world data.
% Base MATLAB only -- no toolboxes required.

clear; clc; close all;

%% 1. LOAD DATA -----------------------------------------------------------
% Expected CSV format (no header, or adjust readmatrix accordingly):
%   time_s, setpoint_C, actual_temp_C, power_pwm_pct
%
% power_pwm_pct is optional (0-100% duty cycle or 0-1 fraction) -- include
% it if you're logging it, since it helps diagnose *why* tracking is bad
% (e.g. controller pinned at 100% means the Peltier can't keep up; a
% controller sitting near 0% with a big steady-state error means it's
% not being commanded hard enough, likely a controller tuning issue).

data_file = 'setpoint_test_log.csv';

% --- Uncomment once you have a real log file: ---
% raw = readmatrix(data_file);
% t = raw(:,1);
% setpoint = raw(:,2);
% actual = raw(:,3);
% power = raw(:,4);   % omit/comment out if you don't log this

% --- SYNTHETIC placeholder data so you can test this script now.
%     Delete this block once you load a real log. ---
fprintf('NOTE: using synthetic placeholder data. Replace with real CSV load above.\n\n');
rng(2);
dt = 5;                          % 5-second sample interval
t = (0:dt:5400)';                % 90-minute test
setpoint = -5 * ones(size(t));   % constant setpoint, 5K below ambient

% simulate a plausible PWM-controlled response: fast-ish approach to
% setpoint, small steady-state ripple from PWM cycling + sensor noise,
% a brief disturbance partway through (e.g. door opened)
tau_sim = 500;
actual = setpoint .* (1 - exp(-t/tau_sim)) + 0.15*sin(t/40) + 0.08*randn(size(t));
disturbance_window = (t > 3000 & t < 3300);
actual(disturbance_window) = actual(disturbance_window) + 1.2*exp(-(t(disturbance_window)-3000)/150);

power = min(100, max(0, 40 + 20*(setpoint - actual) + 5*randn(size(t))));

%% 2. TRACKING ERROR --------------------------------------------------------

error_t = actual - setpoint;   % positive = too warm, negative = overcooled

%% 3. SETTLING TIME ---------------------------------------------------------
% Time to enter a tolerance band around the setpoint AND STAY there for
% the remainder of the test (a common, robust settling-time definition).

tol_band = 0.5;   % +/- tolerance band, in K -- adjust to what you consider "close enough"

within_band = abs(error_t) <= tol_band;

settle_idx = find(within_band, 1, 'last');   % last sample within a moment of tolerance
% Walk backward to find the last point BEFORE it entered the band and
% never left again:
settle_start_idx = find(~within_band, 1, 'last') + 1;
if isempty(settle_start_idx) || settle_start_idx > length(t)
    settling_time = NaN;
    fprintf('WARNING: system never stayed within +/-%.2f K band -- check tolerance or data.\n', tol_band);
else
    settling_time = t(settle_start_idx);
    fprintf('Settling time (within +/-%.2f K, stays there): %.1f s (%.1f min)\n', ...
        tol_band, settling_time, settling_time/60);
end

%% 4. STEADY-STATE ACCURACY METRICS ------------------------------------------
% Compute metrics only over the settled portion of the test (after
% settling_time), since the approach transient isn't representative of
% "how well it holds" the setpoint long-term.

if ~isnan(settling_time)
    steady_mask = t >= settling_time;
else
    steady_mask = t >= 0.5*t(end);   % fallback: just use the back half of the test
end

steady_error = error_t(steady_mask);

mean_ss_error = mean(steady_error);           % bias / steady-state offset
rmse_ss       = sqrt(mean(steady_error.^2));  % overall tracking error magnitude
std_ss_error  = std(steady_error);            % ripple / noise around the mean

fprintf('\n--- Steady-state tracking accuracy ---\n');
fprintf('Mean steady-state error (bias):   %+.3f K\n', mean_ss_error);
fprintf('RMS steady-state error:            %.3f K\n', rmse_ss);
fprintf('Std dev of steady-state error:      %.3f K (ripple)\n', std_ss_error);

%% 5. TRANSIENT METRICS -------------------------------------------------------

if setpoint(1) ~= setpoint(end)
    warning('Setpoint changes during the test -- overshoot calc below assumes a single step change at t=0.');
end

target = setpoint(end);
if target < actual(1)
    % cooling case: overshoot means going BELOW target
    overshoot = target - min(actual);
    overshoot = max(overshoot, 0);
else
    overshoot = max(actual) - target;
    overshoot = max(overshoot, 0);
end
fprintf('\nMax overshoot beyond target: %.3f K\n', overshoot);

pct_within_tol = 100 * sum(within_band) / length(within_band);
fprintf('Percent of ENTIRE test spent within +/-%.2f K: %.1f%%\n', tol_band, pct_within_tol);

%% 6. PLOTS -------------------------------------------------------------------

figure;
subplot(3,1,1);
plot(t/60, actual, 'b-', 'LineWidth', 1.2); hold on;
plot(t/60, setpoint, 'r--', 'LineWidth', 1.2);
fill([t/60; flipud(t/60)], [setpoint+tol_band; flipud(setpoint-tol_band)], ...
    'r', 'FaceAlpha', 0.1, 'EdgeColor', 'none');
xlabel('Time [min]'); ylabel('Temp [K, dev. from ambient]');
title('Actual Temperature vs. Setpoint (shaded = tolerance band)');
legend('Actual', 'Setpoint', 'Tolerance band', 'Location', 'best');
grid on;

subplot(3,1,2);
plot(t/60, error_t, 'k-', 'LineWidth', 1); hold on;
yline(tol_band, 'r--'); yline(-tol_band, 'r--'); yline(0, 'k:');
xlabel('Time [min]'); ylabel('Error [K]');
title('Tracking Error (Actual - Setpoint)');
grid on;

subplot(3,1,3);
if exist('power', 'var')
    plot(t/60, power, 'm-', 'LineWidth', 1);
    xlabel('Time [min]'); ylabel('Commanded Power [%]');
    title('Peltier Power Command');
    ylim([-5 105]);
    grid on;
else
    text(0.5, 0.5, 'No power/PWM data logged', 'HorizontalAlignment', 'center');
    axis off;
end

%% 7. ERROR DISTRIBUTION (STEADY STATE ONLY) ---------------------------------

figure;
histogram(steady_error, 20);
xlabel('Steady-state error [K]'); ylabel('Count');
title(sprintf('Steady-State Error Distribution (mean=%.2f, std=%.2f)', mean_ss_error, std_ss_error));
grid on;

%% 8. HOW TO READ THESE RESULTS ----------------------------------------------
% - Large |mean_ss_error| (bias) with small std -> controller isn't
%   aggressive enough (needs more integral gain), or the Peltier is
%   maxed out and physically can't reach the setpoint (check the power
%   plot -- is it pinned near 100%?).
% - Large std_ss_error (ripple) with small bias -> PWM cycling, gain too
%   aggressive/noisy sensor, or a genuinely oscillating/underdamped
%   controller (check for regular oscillation in the error plot).
% - Large overshoot -> controller gains (especially integral term) are
%   too aggressive, or there's excessive delay/lag somewhere in the loop.
% - Long settling time -> controller too slow (gains too low), or the
%   room's physical time constant is simply large and the controller is
%   already doing about as well as it can.
