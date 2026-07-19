%% Rectangular Box Sizing Calculator with Two-Box Calibration
% Sweeps candidate RECTANGULAR (L x W x H) box dimensions and finds all
% combinations where:
%   (1) The Peltier has enough power to hold the target temperature
%       differential at steady state (with safety margin), AND
%   (2) The resulting time constant (tau) falls in an acceptable window.
%
% Calibration: uses TWO real test boxes (a smaller one and a larger one)
% to calibrate the convective heat transfer coefficient (h), and checks
% whether h is reasonably consistent across the two sizes (a sanity
% check on the whole scaling approach).

clear; clc; close all;

%% 1. KNOWN / GIVEN VALUES
k_cardboard = 0.05;        % W/m*K, corrugated cardboard thermal conductivity
wall_thickness = 0.004;    % m, ~4mm single-wall cardboard

rho_air = 1.2;             % kg/m^3, air density at room temp
c_air = 1005;              % J/(kg*K), specific heat of air

Peltier_Qmax_rated = 50;   % W, TEC1-12706 rated Qmax at DeltaT=0 (conservative)
Peltier_dTmax = 66;        % C, TEC1-12706 rated DeltaTmax at Qc=0

safety_margin = 1.5;       % Peltier capacity must exceed steady-state loss by this factor
target_dT = 10;            % WORST-CASE target temperature differential (C)

tau_min_acceptable = 5;   % seconds -- ADJUST to your actual requirement
tau_max_acceptable = 10;  % seconds -- ADJUST to your actual requirement

Q_available = Peltier_Qmax_rated * (1 - target_dT/Peltier_dTmax);

%% 1c. PHYSICS-BASED h CALCULATION (using fan CFM + McAdams correlation)
% Since exact fan CFM isn't published for this bundled kit, we estimate it.
% Your fan draws 12V/1A, higher than typical 40mm fans (~0.1-0.2A, 5-11 CFM),
% suggesting somewhat higher airflow. Using 10 CFM as a middle estimate --
% ADJUST if you find a more precise spec.
fan_CFM = 10;                          % <- ADJUST if you find a better spec
fan_flow_m3s = fan_CFM * 0.000471947;  % convert CFM to m^3/s

% Air velocity depends on the cross-sectional area the air is blown through.
% Using the fan's own 4x4cm opening as the reference area (a simplification --
% actual velocity in a larger box will be lower as air spreads out/mixes):
fan_area_m2 = 0.04 * 0.04;             % 4cm x 4cm fan opening
air_velocity = fan_flow_m3s / fan_area_m2;  % m/s

% McAdams correlation for forced convection heat transfer coefficient of air
h_physics_based = 10.45 - air_velocity + 10*sqrt(air_velocity);   % W/(m^2*K)

fprintf('--- Physics-Based h Calculation (no experiment needed) ---\n');
fprintf('Estimated fan CFM: %.1f (fan spec not precisely published)\n', fan_CFM);
fprintf('Air velocity at fan outlet: %.2f m/s\n', air_velocity);
fprintf('Calculated h (McAdams correlation): %.2f W/(m^2*K)\n\n', h_physics_based);

% This h_physics_based can be used directly in the sweep (Section 3) if you
% don't yet have two real test boxes -- OR compare it against the
% calibrated h from Section 2 below once you do, as a cross-check.

%% 2. TWO-BOX CALIBRATION
% Fill these in once you've built and tested a SMALLER and a LARGER real
% box, each fitted with fit_fopdt_model.m to get a real tau.

% --- SMALLER test box ---
box_small_L = 0.20;        % m, length  <- EDIT to your real small box dims
box_small_W = 0.20;        % m, width   <- EDIT
box_small_H = 0.20;        % m, height  <- EDIT
tau_small_measured = 30;   % s, <- EDIT: your FOPDT-fitted tau for this box

% --- LARGER test box ---
box_large_L = 0.40;        % m, length  <- EDIT to your real large box dims
box_large_W = 0.40;        % m, width   <- EDIT
box_large_H = 0.40;        % m, height  <- EDIT
tau_large_measured = 90;   % s, <- EDIT: your FOPDT-fitted tau for this box

% --- Calculate calibrated h for each box ---
[h_small, R_small, C_small] = calibrate_h(box_small_L, box_small_W, box_small_H, ...
    tau_small_measured, wall_thickness, k_cardboard, rho_air, c_air);

[h_large, R_large, C_large] = calibrate_h(box_large_L, box_large_W, box_large_H, ...
    tau_large_measured, wall_thickness, k_cardboard, rho_air, c_air);

fprintf('--- Two-Box Calibration Results ---\n');
fprintf('Small box (%.2fx%.2fx%.2f m): tau=%.1fs -> h = %.2f W/(m^2*K)\n', ...
    box_small_L, box_small_W, box_small_H, tau_small_measured, h_small);
fprintf('Large box (%.2fx%.2fx%.2f m): tau=%.1fs -> h = %.2f W/(m^2*K)\n', ...
    box_large_L, box_large_W, box_large_H, tau_large_measured, h_large);

pct_diff = abs(h_small - h_large) / mean([h_small, h_large]) * 100;
fprintf('Difference between the two h values: %.1f%%\n', pct_diff);

if pct_diff < 30
    fprintf('-> h is reasonably CONSISTENT across sizes. Scaling assumption looks OK.\n\n');
    h_calibrated = mean([h_small, h_large]);
else
    fprintf('-> WARNING: h differs a lot between sizes. The "constant h" scaling\n');
    fprintf('   assumption may not hold well -- treat sweep results with caution,\n');
    fprintf('   or test a third size to see the trend more clearly.\n\n');
    h_calibrated = mean([h_small, h_large]);  % still use average, but flagged above
end

%% 2b. WHICH h TO ACTUALLY USE IN THE SWEEP
% By default, use the PHYSICS-BASED h (no experiment needed yet).
% Once you've tested two real boxes and filled in real tau values above
% (replacing the placeholder 30/90), switch this to h_calibrated instead.
h_to_use = h_physics_based;   % <-- change to h_calibrated once you have real data

%% 3. SWEEP CANDIDATE RECTANGULAR SIZES
L_range = 0.15:0.05:1.0;   % meters
W_range = 0.15:0.05:1.0;   % meters
H_range = 0.15:0.05:1.0;   % meters

[Lg, Wg, Hg] = ndgrid(L_range, W_range, H_range);

Volume = Lg .* Wg .* Hg;
SurfaceArea = 2 * (Lg.*Wg + Lg.*Hg + Wg.*Hg);

R_conduction = wall_thickness ./ (k_cardboard .* SurfaceArea);
R_convection = 1 ./ (h_to_use .* SurfaceArea);
R_total = R_conduction + R_convection;

C_total = rho_air .* Volume .* c_air;
Tau = R_total .* C_total;

Q_required = target_dT ./ R_total;

power_ok = (Q_required * safety_margin) <= Q_available;
tau_ok = (Tau >= tau_min_acceptable) & (Tau <= tau_max_acceptable);
valid = power_ok & tau_ok;

fprintf('--- Rectangular Sweep Results ---\n');
fprintf('Peltier usable power: %.2f W (at target dT=%.1fC)\n', Q_available, target_dT);
fprintf('Acceptable tau window: %.0f s to %.0f s\n', tau_min_acceptable, tau_max_acceptable);
fprintf('h used in this sweep: %.2f W/(m^2*K)\n\n', h_to_use);

n_valid = sum(valid(:));
fprintf('Number of valid (L,W,H) combinations found: %d\n', n_valid);

if n_valid > 0
    valid_volumes = Volume(valid);
    [min_vol, min_idx_in_valid] = min(valid_volumes);
    [max_vol, max_idx_in_valid] = max(valid_volumes);

    valid_L = Lg(valid); valid_W = Wg(valid); valid_H = Hg(valid);

    fprintf('\nSMALLEST valid box: %.2f x %.2f x %.2f m (Volume = %.4f m^3)\n', ...
        valid_L(min_idx_in_valid), valid_W(min_idx_in_valid), valid_H(min_idx_in_valid), min_vol);
    fprintf('LARGEST valid box:  %.2f x %.2f x %.2f m (Volume = %.4f m^3)\n', ...
        valid_L(max_idx_in_valid), valid_W(max_idx_in_valid), valid_H(max_idx_in_valid), max_vol);
else
    fprintf('No valid combinations found -- try relaxing target_dT, tau bounds, or safety_margin.\n');
end

%% 4. VISUALIZE VALID REGION (3D scatter)
figure;
if n_valid > 0
    scatter3(Lg(valid), Wg(valid), Hg(valid), 20, Volume(valid), 'filled');
    colorbar;
    hold on;
end
scatter3(box_small_L, box_small_W, box_small_H, 100, 'r', 'x', 'LineWidth', 2);
scatter3(box_large_L, box_large_W, box_large_H, 100, 'r', 'x', 'LineWidth', 2);
xlabel('Length (m)'); ylabel('Width (m)'); zlabel('Height (m)');
title('Valid Rectangular Box Dimensions (color = volume, red X = your test boxes)');
grid on;

%% --- Helper function for calibration ---
function [h, R, C] = calibrate_h(L, W, H, tau_measured, wall_thickness, k_cardboard, rho_air, c_air)
    V = L * W * H;
    A = 2 * (L*W + L*H + W*H);
    C = rho_air * V * c_air;
    R = tau_measured / C;
    R_conduction = wall_thickness / (k_cardboard * A);
    R_convection = R - R_conduction;
    h = 1 / (R_convection * A);
end
