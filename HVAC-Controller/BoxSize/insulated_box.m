%% Box-in-Box Sizing Calculator (with sealed air gap insulation)
% Models an INNER box (Peltier-conditioned space) surrounded by a sealed
% air gap, surrounded by an OUTER box -- a "double-wall" design that adds
% real insulating resistance without needing purchased insulation.
%
% All dimensions in CENTIMETERS. Physics internally uses meters.
%
% Total thermal resistance path (in series):
%   R_total = R_inner_wall + R_air_gap + R_outer_wall + R_convection
%
% Sweeps candidate INNER box dimensions and finds all combinations where:
%   (1) The Peltier has enough power to hold target_dT (with safety margin)
%   (2) The resulting tau falls in your acceptable window

clear; clc; close all;

CM_TO_M = 0.01;

%% 1. KNOWN / GIVEN VALUES
k_cardboard = 0.05;         % W/(m*K), corrugated cardboard thermal conductivity
wall_thickness_cm = 0.4;    % cm, ~4mm single-wall cardboard (applies to BOTH inner and outer wall)
wall_thickness = wall_thickness_cm * CM_TO_M;

k_air_gap = 0.026;          % W/(m*K), still/trapped air thermal conductivity
gap_thickness_cm = 1.5;     % cm -- ADJUSTABLE. Keep under ~2cm to avoid convection
                             % currents forming inside the gap, which would
                             % reduce its effectiveness below this idealized value.
gap_thickness = gap_thickness_cm * CM_TO_M;

rho_air = 1.2;              % kg/m^3, air density (for INNER box air mass -> C)
c_air = 1005;               % J/(kg*K), specific heat of air

Peltier_Qmax_rated = 50;    % W, TEC1-12706 rated Qmax at DeltaT=0 (conservative)
Peltier_dTmax = 66;         % C, TEC1-12706 rated DeltaTmax at Qc=0

safety_margin = 1.5;        % Peltier capacity must exceed steady-state loss by this factor
target_dT = 10;             % WORST-CASE target temperature differential (C)

tau_min_acceptable = 60;    % seconds -- ADJUST to your actual requirement
tau_max_acceptable = 300;   % seconds -- ADJUST to your actual requirement

Q_available = Peltier_Qmax_rated * (1 - target_dT/Peltier_dTmax);
Q_limit = Q_available / safety_margin;

%% 1c. PHYSICS-BASED h CALCULATION (fan-driven convection, inner box only)
fan_CFM = 10;                          % <- ADJUST if you find a better spec
fan_flow_m3s = fan_CFM * 0.000471947;
fan_side_cm = 4;
fan_area_m2 = (fan_side_cm*CM_TO_M)^2;
air_velocity = fan_flow_m3s / fan_area_m2;
h_convection = 10.45 - air_velocity + 10*sqrt(air_velocity);   % W/(m^2*K)

fprintf('--- Setup Summary ---\n');
fprintf('Peltier usable power: %.2f W (target dT=%.1fC)\n', Q_available, target_dT);
fprintf('Power limit with safety margin: %.2f W\n', Q_limit);
fprintf('Fan air velocity: %.2f m/s -> h = %.2f W/(m^2*K)\n', air_velocity, h_convection);
fprintf('Air gap thickness: %.1f cm\n', gap_thickness_cm);
fprintf('Tau window: %.0f to %.0f seconds\n\n', tau_min_acceptable, tau_max_acceptable);

%% 2. SWEEP CANDIDATE INNER BOX DIMENSIONS (all in CM)
L_range_cm = 15:2:80;
W_range_cm = 15:2:80;
H_range_cm = 15:2:80;

[Lg_cm, Wg_cm, Hg_cm] = ndgrid(L_range_cm, W_range_cm, H_range_cm);
Lg = Lg_cm * CM_TO_M; Wg = Wg_cm * CM_TO_M; Hg = Hg_cm * CM_TO_M;

Volume = Lg .* Wg .* Hg;                          % m^3, INNER box volume (sets C)
SurfaceArea = 2 * (Lg.*Wg + Lg.*Hg + Wg.*Hg);      % m^2, INNER box surface area

% Three resistances in series: inner wall + air gap + outer wall + convection film
% (all referenced to inner box's surface area as the approximation, since
% the outer box is only slightly larger)
R_inner_wall = wall_thickness ./ (k_cardboard .* SurfaceArea);
R_gap = gap_thickness ./ (k_air_gap .* SurfaceArea);
R_outer_wall = wall_thickness ./ (k_cardboard .* SurfaceArea);
R_convection = 1 ./ (h_convection .* SurfaceArea);

R_total = R_inner_wall + R_gap + R_outer_wall + R_convection;

C_total = rho_air .* Volume .* c_air;
Tau = R_total .* C_total;

Q_required = target_dT ./ R_total;

power_ok = (Q_required * safety_margin) <= Q_available;
tau_ok = (Tau >= tau_min_acceptable) & (Tau <= tau_max_acceptable);
valid = power_ok & tau_ok;

n_valid = sum(valid(:));
fprintf('--- Sweep Results (INNER box dimensions) ---\n');
fprintf('Number of valid (L,W,H) combinations found: %d\n', n_valid);

if n_valid > 0
    valid_volumes_cm3 = Lg_cm(valid) .* Wg_cm(valid) .* Hg_cm(valid);
    [min_vol, min_idx] = min(valid_volumes_cm3);
    [max_vol, max_idx] = max(valid_volumes_cm3);

    valid_L = Lg_cm(valid); valid_W = Wg_cm(valid); valid_H = Hg_cm(valid);

    L_small = valid_L(min_idx); W_small = valid_W(min_idx); H_small = valid_H(min_idx);
    L_large = valid_L(max_idx); W_large = valid_W(max_idx); H_large = valid_H(max_idx);

    fprintf('\nSMALLEST valid INNER box: %.0f x %.0f x %.0f cm (Volume = %.0f cm^3)\n', ...
        L_small, W_small, H_small, min_vol);
    fprintf('  -> OUTER box needed: %.1f x %.1f x %.1f cm (adding %.1fcm gap x2 per side)\n', ...
        L_small + 2*gap_thickness_cm, W_small + 2*gap_thickness_cm, ...
        H_small + 2*gap_thickness_cm, gap_thickness_cm);

    fprintf('\nLARGEST valid INNER box:  %.0f x %.0f x %.0f cm (Volume = %.0f cm^3)\n', ...
        L_large, W_large, H_large, max_vol);
    fprintf('  -> OUTER box needed: %.1f x %.1f x %.1f cm\n', ...
        L_large + 2*gap_thickness_cm, W_large + 2*gap_thickness_cm, ...
        H_large + 2*gap_thickness_cm);
else
    fprintf('No valid combinations found -- try adjusting gap_thickness_cm,\n');
    fprintf('target_dT, tau bounds, or safety_margin.\n');
end

%% 3. VISUALIZE VALID REGION (3D scatter, axes in CM)
figure;
if n_valid > 0
    scatter3(Lg_cm(valid), Wg_cm(valid), Hg_cm(valid), 20, ...
        Lg_cm(valid).*Wg_cm(valid).*Hg_cm(valid), 'filled');
    colorbar;
end
xlabel('Length (cm)'); ylabel('Width (cm)'); zlabel('Height (cm)');
title(sprintf('Valid INNER Box Dimensions (gap=%.1fcm, color=volume cm^3)', gap_thickness_cm));
grid on;

%% 4. SENSITIVITY: how does gap thickness affect max achievable tau?
gap_test_range_cm = [0, 0.5, 1, 1.5, 2, 3];
max_tau_by_gap = zeros(size(gap_test_range_cm));

for gi = 1:length(gap_test_range_cm)
    g = gap_test_range_cm(gi) * CM_TO_M;
    R_g = wall_thickness./(k_cardboard.*SurfaceArea) + g./(max(k_air_gap,1e-9).*SurfaceArea) + ...
          wall_thickness./(k_cardboard.*SurfaceArea) + 1./(h_convection.*SurfaceArea);
    if g == 0
        R_g = wall_thickness./(k_cardboard.*SurfaceArea)*2 + 1./(h_convection.*SurfaceArea);
    end
    Q_r = target_dT ./ R_g;
    ok = (Q_r*safety_margin) <= Q_available;
    if any(ok(:))
        tau_g = R_g .* C_total;
        max_tau_by_gap(gi) = max(tau_g(ok));
    else
        max_tau_by_gap(gi) = NaN;
    end
end

figure;
plot(gap_test_range_cm, max_tau_by_gap, 'o-', 'LineWidth', 2, 'MarkerSize', 8);
xlabel('Air gap thickness (cm)');
ylabel('Max achievable tau (s), power-feasible');
title('Sensitivity: Air Gap Thickness vs Max Achievable Tau');
yline(tau_min_acceptable, '--r', 'Min acceptable tau');
yline(tau_max_acceptable, '--r', 'Max acceptable tau');
grid on;
