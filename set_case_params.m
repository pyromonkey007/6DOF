function CASE = set_case_params(BASE, alt_m, mass_kg, cg_x_frac_MAC, cg_y_frac_b, ...
                                wind_speed_kts, wind_dir_deg, Mach_target, heading_deg)
% SET_CASE_PARAMS  Build the CASE struct for one run (alt/mass/CG/wind/Mach/heading).
%
% CASE = set_case_params(BASE, alt_m, mass_kg, cg_x_frac_MAC, cg_y_frac_b, ...
%                        wind_speed_kts, wind_dir_deg, Mach_target, heading_deg)
%
% Inputs
%   BASE  : struct providing baseline geometry & mass properties (from your model build)
%           Required fields (examples shown):
%             BASE.m0                 % [kg] baseline mass
%             BASE.Ixx0, Iyy0, Izz0  % [kg*m^2] baseline inertias about baseline CG
%             BASE.Ixz0              % [kg*m^2] cross inertial term used in EOM
%             BASE.cBar              % [m] mean aerodynamic chord
%             BASE.b                 % [m] wingspan
%             BASE.SM_baseline       % [frac MAC] baseline static margin (e.g., 0.08)
%             BASE.cg_baseline_frac  % [frac MAC] baseline CG x/cBar (e.g., 0.25)
%             (optional) BASE.cg_baseline_y_frac  % [frac span], default 0 if absent
%
%   alt_m           : geometric altitude [m]
%   mass_kg         : case mass [kg]
%   cg_x_frac_MAC   : case CG x/cBar [fraction of MAC]
%   cg_y_frac_b     : case CG y/b   [fraction of span] (+ right wing, if using that conv.)
%   wind_speed_kts  : wind speed [knots], met convention (coming-from)
%   wind_dir_deg    : wind direction [deg true], coming-from
%   Mach_target     : target Mach number for trim/initialization
%   heading_deg     : desired initial heading [deg] (for straight-and-level init)
%
% Output
%   CASE : struct holding all parameters & derived properties for this run.
%
% Notes
%   - Uses Atmos() to get speed of sound; if your Atmos signature order differs,
%     the try/catch below attempts a common alternative ordering.
%   - Static margin update follows: SM = (x_np - x_cg)/cBar, so aft-CG lowers SM.
%   - Inertias are updated via mass scaling + parallel-axis using CG deltas
%     (compute_inertia_from_cg.m). Cross terms limited to Ixz as per your EOM.

    arguments
        BASE struct
        alt_m (1,1) double
        mass_kg (1,1) double {mustBePositive}
        cg_x_frac_MAC (1,1) double
        cg_y_frac_b (1,1) double
        wind_speed_kts (1,1) double {mustBeNonnegative}
        wind_dir_deg (1,1) double
        Mach_target (1,1) double {mustBePositive}
        heading_deg (1,1) double
    end

    % ---- Pull baseline values & set safe defaults for any optional fields ----
    m0   = BASE.m0;
    Ixx0 = BASE.Ixx0;  Iyy0 = BASE.Iyy0;  Izz0 = BASE.Izz0;  Ixz0 = BASE.Ixz0;
    cBar = BASE.cBar;  b    = BASE.b;
    SM0  = BASE.SM_baseline;
    if isfield(BASE,'cg_baseline_frac')
        cg0x = BASE.cg_baseline_frac;
    else
        cg0x = 0.25; % fallback; replace with your true baseline if known
        warning('set_case_params:BaselineCG','BASE.cg_baseline_frac missing; defaulting to 0.25 MAC.');
    end
    if isfield(BASE,'cg_baseline_y_frac')
        cg0y = BASE.cg_baseline_y_frac;
    else
        cg0y = 0.0; % assume baseline lateral CG centered
    end

    % ---- Atmosphere and target TAS from Mach ----
    % Prefer [rho, p, T, a] = Atmos(h); fallback to a common [T, a, p, rho]
    try
        [rho, p, T, a] = Atmos(alt_m);
    catch
        [T, a, p, rho] = Atmos(alt_m);
    end
    V_target_ms = Mach_target * a;

    % ---- CG deltas (fractions) and static margin update ----
    dx_frac = cg_x_frac_MAC - cg0x;        % (+) aft shift reduces SM
    dy_frac = cg_y_frac_b   - cg0y;        % (+) right wing (sign conv. is up to your axes)
    [SM_used, delta_SM] = static_margin_from_cg(SM0, cg0x, cg_x_frac_MAC);

    % ---- Inertia update from mass change + CG shift (parallel-axis) ----
    [Ixx, Iyy, Izz, Ixz] = compute_inertia_from_cg( ...
        m0, Ixx0, Iyy0, Izz0, Ixz0, ...
        mass_kg, cBar, b, dx_frac, dy_frac);

    % ---- Warnings (soft guardrails) ----
    notes = string.empty(0,1);
    if mass_kg < 0.90*m0 || mass_kg > 1.10*m0
        notes(end+1) = "Mass deviates >10% from baseline; trim may be challenging.";
    end
    if abs(dx_frac) > 0.05
        notes(end+1) = "CG-X shift >5% MAC; static stability may degrade.";
    end
    if abs(dy_frac) > 0.02
        notes(end+1) = "CG-Y shift >2% span; lateral coupling may be non-negligible.";
    end

    % ---- Assemble CASE struct ----
    CASE = struct();

    % Primary case inputs
    CASE.alt_m          = alt_m;
    CASE.mass_kg        = mass_kg;
    CASE.cg_x_frac_MAC  = cg_x_frac_MAC;
    CASE.cg_y_frac_b    = cg_y_frac_b;
    CASE.Mach_target    = Mach_target;
    CASE.heading_deg    = heading_deg;

    % Atmos & speed targets
    CASE.atmos = struct('rho',rho,'p',p,'T',T,'a',a);
    CASE.V_target_ms = V_target_ms;

    % Wind (met: coming-from direction)
    CASE.wind = struct();
    CASE.wind.speed_kts  = wind_speed_kts;
    CASE.wind.dir_deg    = wind_dir_deg;          % coming-from
    CASE.wind.speed_ms   = wind_speed_kts * 0.514444;

    % Geometry & baseline refs
    CASE.geom = struct('cBar',cBar,'b',b);
    CASE.baseline = struct('m0',m0,'Ixx0',Ixx0,'Iyy0',Iyy0,'Izz0',Izz0,'Ixz0',Ixz0, ...
                           'SM0',SM0,'cg0x',cg0x,'cg0y',cg0y);

    % Updated stability metric (static margin) and deltas
    CASE.SM_used   = SM_used;
    CASE.delta_SM  = delta_SM;
    CASE.dx_frac   = dx_frac;
    CASE.dy_frac   = dy_frac;

    % Updated inertias for this case
    CASE.Ixx = Ixx; CASE.Iyy = Iyy; CASE.Izz = Izz; CASE.Ixz = Ixz;

    % Convenience angles (rad)
    CASE.heading_rad = deg2rad(heading_deg);
    CASE.wind.dir_rad = deg2rad(wind_dir_deg);

    % Notes / warnings
    CASE.notes = notes;

    % Make globally visible if you want MachModel/EOM to read CASE directly
    % (Uncomment if you prefer global access pattern)
    % global CASE
end
