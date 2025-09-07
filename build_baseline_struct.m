function BASE = build_baseline_struct(opts)
% BUILD_BASELINE_STRUCT  Collect baseline mass/geometry/stability from your model data.
%
%   BASE = build_baseline_struct(opts)
%
% Inputs (optional)
%   opts.matfile      : MAT file to read (default 'MachModelData.mat')
%   opts.builderFcn   : function handle or name to build the MAT if missing (e.g., 'BusinJetM2')
%   opts.assumeSM     : default static margin if not found (default 0.08 -> 8% MAC)
%   opts.assumeCGx    : default baseline x_cg/cBar if not found (default 0.25 -> 25% MAC)
%   opts.assumeCGy    : default baseline y_cg/b if not found (default 0.00)
%
% Output
%   BASE : struct with fields required by set_case_params() and case_grid():
%          m0, Ixx0, Iyy0, Izz0, Ixz0, cBar, b, SM_baseline, cg_baseline_frac, cg_baseline_y_frac
%
% Notes
% - Units assumed SI (kg, m, kg·m^2).
% - This is forgiving about field names inside your MAT; it tries common aliases.

    % ---- defaults ----
    if nargin < 1, opts = struct(); end
    if ~isfield(opts,'matfile'),    opts.matfile    = 'MachModelData.mat'; end
    if ~isfield(opts,'builderFcn'), opts.builderFcn = []; end
    if ~isfield(opts,'assumeSM'),   opts.assumeSM   = 0.08;  end    % 8% MAC typical
    if ~isfield(opts,'assumeCGx'),  opts.assumeCGx  = 0.25;  end    % 25% MAC typical
    if ~isfield(opts,'assumeCGy'),  opts.assumeCGy  = 0.00;  end    % centered laterally

    notes = strings(0,1);

    % ---- load or build the MAT payload S ----
    S = struct();
    if exist(opts.matfile,'file') == 2
        try
            S = load(opts.matfile);
        catch ME
            notes(end+1) = "Failed to load MAT: " + string(ME.message);
        end
    elseif ~isempty(opts.builderFcn)
        try
            if isa(opts.builderFcn,'function_handle')
                opts.builderFcn();           % expected to write the MAT
            else
                feval(opts.builderFcn);      % e.g., BusinJetM2
            end
            if exist(opts.matfile,'file') == 2
                S = load(opts.matfile);
            else
                notes(end+1) = "Builder ran but MAT still not found.";
            end
        catch ME
            notes(end+1) = "Builder function error: " + string(ME.message);
        end
    else
        notes(end+1) = "MAT not found and no builderFcn provided; using assumptions for BASE.";
    end

    % ---- fuzzy pulls with aliases ----
    m0   = pick(S, ["mSim","mass","m0","m","Mass_kg","M0"], NaN);
    Ixx0 = pick(S, ["Ixx","Ixx0","Ixx_baseline"], NaN);
    Iyy0 = pick(S, ["Iyy","Iyy0","Iyy_baseline"], NaN);
    Izz0 = pick(S, ["Izz","Izz0","Izz_baseline"], NaN);
    Ixz0 = pick(S, ["Ixz","Ixz0","Ixz_baseline"], 0);   % many datasets omit—default 0

    cBar = pick(S, ["cBar","MAC","mac","cbar","MeanAerodynamicChord_m"], NaN);
    b    = pick(S, ["b","span","wingspan","Span_m"], NaN);

    SMb  = pick(S, ["SM_baseline","StaticMargin0","SM0","SM"], opts.assumeSM);
    cgx0 = pick(S, ["cg_baseline_frac","x_cg_frac","cg0_frac","x_cg_over_cbar"], opts.assumeCGx);
    cgy0 = pick(S, ["cg_baseline_y_frac","y_cg_frac","ycg_over_b"], opts.assumeCGy);

    % ---- sanity & fill if anything missing ----
    if ~isfinite(m0)
        notes(end+1) = "Baseline mass not found; set BASE.m0 manually.";
        m0 = 4536; % conservative placeholder (≈ 10,000 lb)
    end
    if ~isfinite(cBar)
        notes(end+1) = "cBar (MAC) not found; set BASE.cBar manually.";
        cBar = 2.0; % placeholder
    end
    if ~isfinite(b)
        notes(end+1) = "span b not found; set BASE.b manually.";
        b = 18.0; % placeholder
    end
    if ~isfinite(Ixx0) || ~isfinite(Iyy0) || ~isfinite(Izz0)
        notes(end+1) = "One or more inertias missing; estimating from mass & geometry.";
        % crude box estimate to keep EOM stable (rectangular prism about CG)
        % dimensions guess from span & MAC
        L = 6*cBar;   % fuselage length ~ 6 MAC (very rough)
        W = b;        % full span
        H = 0.3*cBar; % thickness guess
        Ixx0 = (1/12)*m0*(H^2 + L^2);
        Iyy0 = (1/12)*m0*(W^2 + H^2);
        Izz0 = (1/12)*m0*(W^2 + L^2);
        Ixz0 = 0;
    end

    BASE = struct( ...
        'm0',  m0, ...
        'Ixx0', Ixx0, 'Iyy0', Iyy0, 'Izz0', Izz0, 'Ixz0', Ixz0, ...
        'cBar', cBar, 'b', b, ...
        'SM_baseline', SMb, ...
        'cg_baseline_frac', cgx0, ...
        'cg_baseline_y_frac', cgy0, ...
        'notes', notes );

    % Friendly echo
    if ~isempty(notes)
        fprintf('[build_baseline_struct] Notes:\n');
        for i = 1:numel(notes), fprintf('  - %s\n', notes(i)); end
    end
end

% ---- local helper: pick first existing field or default ----
function v = pick(S, names, defaultVal)
    v = defaultVal;
    if ~isstruct(S), return; end
    for k = 1:numel(names)
        n = names(k);
        if isfield(S, n)
            val = S.(n);
            if isnumeric(val) && isscalar(val)
                v = double(val);
                return
            end
        end
    end
end
