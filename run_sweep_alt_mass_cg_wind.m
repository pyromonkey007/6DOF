% run_sweep_alt_mass_cg_wind.m
% Sweep altitude, mass (weight), CG x/y, wind speed & direction.
clear; clc; close all;
fprintf('========== [6-DOF SWEEP: ALT/MASS/CG/WIND] ==========');


% ------------------- Globals & Model Data -------------------
global ACtype MODEL mSim SMsim Ixx Iyy Izz Ixz S b cBar CONHIS u x V tuHis deluHis TrimHist RUNNING ...
CURRENT_WIND CURRENT_MASS GLOBAL_CG_OFFSET


ACtype = 'BusinJetM'; MODEL = 'Mach';
if ~isfile('MachModelData.mat')
fprintf('Building MachModelData.mat via BusinJetM2.m ...');
BusinJetM2; % writes MachModelData.mat
end
load('MachModelData.mat','mSim','cBar');


% ------------------- Sweep Definitions (safe defaults) -------------------
ALTITUDES = [5000]; % m
MASS_MULT = [0.95, 1.05]; % × baseline mass
CGX = [-0.01*cBar, +0.01*cBar];% m (≈ ±1% MAC)
CGY = [-0.05, +0.05]; % m
WIND_SPEEDS= [25]; % kts
WIND_DIRS = [0, 45, 90, 135, 270]; % deg-from
TARGET_MACH= 0.30; % straight-level regime
TI = 0; TF = 30; TSPAN = [TI TF];
MAX_CASES = 150; % cap to keep runs short (set <=0 for all)
Header = {'Alt_m','Mass_mult','CGx_m','CGy_m','Wind_kts','Wind_from_deg','TrimCost','Status', ...
'StartAlt_m','EndAlt_m','StartHdg_deg','EndHdg_deg','StartPitch_deg','EndPitch_deg'};
results = [];


case_count = 0;
for hm = ALTITUDES
[~,~,~,a] = Atmos(hm); V = TARGET_MACH * a; % global V used by TrimCostv2
for mm = MASS_MULT
CURRENT_MASS = mSim * mm;
for cgx = CGX
for cgy = CGY
GLOBAL_CG_OFFSET = [cgx; cgy; 0];
for ws = WIND_SPEEDS
for wd = WIND_DIRS
case_count = case_count + 1;
if MAX_CASES>0 && case_count>MAX_CASES
fprintf('MAX_CASES reached (%d). Stopping.', MAX_CASES);
break; end
CURRENT_WIND.speed_kts = ws; CURRENT_WIND.dir_deg = wd;
fprintf('--> Case %3d: h=%4dm, m=%.3fg, cg=[%.3f %.3f]m, wind=%2dkts@%3d° ... ', ...
case_count, hm, mm, cgx, cgy, ws, wd);
% Trim
CONHIS = 0; RUNNING = 0; TrimHist = [];
u = zeros(7,1); x = zeros(12,1); x(6) = -hm; % set altitude
options_fmin = optimset('TolX',1e-6,'TolFun',1e-9,'Display','off');
InitParam = [-0.1; 0.4; 0.01]; % [El/Stab, Throttle, Pitch]
[OptParam, J, ExitFlag] = fminsearch('TrimCostv2', InitParam, options_fmin);
if ExitFlag <= 0 || ~isfinite(J)
fprintf('TRIM FAIL (J=%.3g)', J);
results = [results; hm, mm, cgx, cgy, ws, wd, J, 0, NaN(1,7)];
continue;
end
% Build trimmed ICs
u_trim = [u(1); u(2); u(3); OptParam(2); u(5); u(6); OptParam(1)];
x_trim = [V * cos(OptParam(3)); x(2); V * sin(OptParam(3)); x(4); x(5); x(6); ...
x(7); x(8); x(9); x(10); OptParam(3); x(12)];
% Simulate
RUNNING = 1; u = u_trim;
opts = odeset('Events', @event, 'RelTol',1e-6, 'AbsTol',1e-6);
try
[t_hist, x_hist] = ode45(@EoMv2, TSPAN, x_trim, opts); %#ok<ASGLU>
start_alt = -x_trim(6); end_alt = -x_hist(end,6); R2D = 180/pi;
start_hdg = R2D*x_trim(12); end_hdg = R2D*x_hist(end,12);
start_ptc = R2D*x_trim(11); end_ptc = R2D*x_hist(end,11);
fprintf('OK (J=%.3g)', J);
results = [results; hm, mm, cgx, cgy, ws, wd, J, 1, start_alt, end_alt, start_hdg, end_hdg, start_ptc, end_ptc];
catch ME
fprintf('SIM FAIL (%s)', ME.message);
results = [results; hm, mm, cgx, cgy, ws, wd, J, -1, NaN(1,7)];
end
end
if MAX_CASES>0 && case_count>MAX_CASES, break; end
end
if MAX_CASES>0 && case_count>MAX_CASES, break; end
end
if MAX_CASES>0 && case_count>MAX_CASES, break; end
end
if MAX_CASES>0 && case_count>MAX_CASES, break; end
end
if MAX_CASES>0 && case_count>MAX_CASES, break; end
end


% Results
if ~isempty(results)
results_table = array2table(results,'VariableNames',Header);
disp(results_table);
writetable(results_table, 'sweep_results.csv');
fprintf('Saved results to sweep_results.csv');
else
fprintf('No results recorded.');
end