function GRID = case_grid(BASE, preset)
% CASE_GRID  Generate safe parameter grids using your baseline.
%
%   GRID = case_grid(BASE, preset)
%
% Inputs
%   BASE   : baseline struct (see set_case_params.m header for required fields)
%   preset : 'lite' (default) or 'full'
%
% Output
%   GRID : struct of vectors used to build case combinations
%          .alt_m
%          .mass_kg
%          .cg_x_frac_MAC
%          .cg_y_frac_b
%          .wind_speed_kts
%          .wind_dir_deg
%          .Mach_target
%          .heading_deg

    if nargin < 2 || isempty(preset), preset = 'lite'; end

    % --- Baseline pulls with safe fallbacks ---
    m0   = BASE.m0;
    cBar = BASE.cBar; %#ok<NASGU>  % (not used here but handy for tweaking)
    b    = BASE.b;    %#ok<NASGU>
    if isfield(BASE,'cg_baseline_frac'),    cg0x = BASE.cg_baseline_frac; else, cg0x = 0.25; end
    if isfield(BASE,'cg_baseline_y_frac'),  cg0y = BASE.cg_baseline_y_frac; else, cg0y = 0.00; end

    switch lower(string(preset))
        case "lite"
            alt_m          = [1500, 3000];
            mass_kg        = m0 * [1.00, 1.05];
            cg_x_frac_MAC  = cg0x + [0.00, +0.03];
            cg_y_frac_b    = cg0y + [0.00];       % keep lateral CG centered for lite
            wind_speed_kts = [0, 20];
            wind_dir_deg   = [0, 180];
            Mach_target    = 0.30;
            heading_deg    = 0;

        case "full"
            alt_m          = [500, 1500, 3000];
            mass_kg        = m0 * [0.95, 1.00, 1.05];
            cg_x_frac_MAC  = cg0x + [-0.03, 0.00, +0.03];
            cg_y_frac_b    = cg0y + [-0.01, 0.00, +0.01];
            wind_speed_kts = [0, 10, 20, 30];
            wind_dir_deg   = [0, 90, 180, 270];
            Mach_target    = 0.30;
            heading_deg    = 0;

        otherwise
            error('case_grid:UnknownPreset','Unknown preset "%s". Use "lite" or "full".', preset);
    end

    GRID = struct( ...
        'alt_m',          alt_m, ...
        'mass_kg',        mass_kg, ...
        'cg_x_frac_MAC',  cg_x_frac_MAC, ...
        'cg_y_frac_b',    cg_y_frac_b, ...
        'wind_speed_kts', wind_speed_kts, ...
        'wind_dir_deg',   wind_dir_deg, ...
        'Mach_target',    Mach_target, ...
        'heading_deg',    heading_deg);
end
