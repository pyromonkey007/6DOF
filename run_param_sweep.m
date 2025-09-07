function RESULTS = run_param_sweep(BASE, preset, sim_opts)
% RUN_PARAM_SWEEP  Execute multi-case sweep over alt/mass/CG/wind with straight-and-level starts.
%
%   RESULTS = run_param_sweep(BASE, preset, sim_opts)
%
% Inputs
%   BASE    : baseline struct (m0, Ixx0/Iyy0/Izz0/Ixz0, cBar, b, SM_baseline, cg_baseline_frac, ...)
%   preset  : 'lite' (default) or 'full'  -- passed to case_grid()
%   sim_opts: optional struct
%             .t_end_s   (default 60)
%             .RelTol    (default 1e-6)
%             .AbsTol    (default 1e-6)
%             .trim_opts : struct passed to set_straight_and_level_init (e.g., guesses/bounds)
%             .state_layout : forwarded to set_straight_and_level_init
%
% Output
%   RESULTS : struct with summary table and per-run traces
%             .summary      : table of case params + trim metrics + status
%             .traj(i).t    : time vector
%             .traj(i).x    : state history
%             .traj(i).meta : CASE, u0, trim, info

    if nargin < 2 || isempty(preset), preset = 'lite'; end
    if nargin < 3, sim_opts = struct(); end

    % --- Defaults ---
    if ~isfield(sim_opts,'t_end_s'),     sim_opts.t_end_s = 60;     end
    if ~isfield(sim_opts,'RelTol'),      sim_opts.RelTol  = 1e-6;   end
    if ~isfield(sim_opts,'AbsTol'),      sim_opts.AbsTol  = 1e-6;   end
    if ~isfield(sim_opts,'trim_opts'),   sim_opts.trim_opts = struct(); end
    if ~isfield(sim_opts,'state_layout'), sim_opts.state_layout = 'uvw_pr_phi_theta_psi_XYH'; end

    % --- Build grid ---
    GRID = case_grid(BASE, preset);

    % --- Pre-build combinations (nested loops keep it clear & debuggable) ---
    idx = 0;
    traj = struct('t',{},'x',{},'meta',{});
    rows = [];  % will accumulate into a table at the end

    % --- ODE options (ground event optional) ---
    opts = odeset('RelTol',sim_opts.RelTol, 'AbsTol',sim_opts.AbsTol);
    if exist('event','file') == 2
        opts = odeset(opts, 'Events', @event);
    end

    % --- Globals used by some components ---
    global CASE CURRENT_WIND TRIM %#ok<TLEV>
    %#ok<*NASGU>  % quiet analyzer for globals set but not read here

    % --- Sweep ---
    for a = GRID.alt_m
        for m = GRID.mass_kg
            for cgx = GRID.cg_x_frac_MAC
                for cgy = GRID.cg_y_frac_b
                    for wspd = GRID.wind_speed_kts
                        for wdir = GRID.wind_dir_deg

                            % Build CASE for this run
                            CASE = set_case_params( ...
                                BASE, a, m, cgx, cgy, ...
                                wspd, wdir, GRID.Mach_target, GRID.heading_deg);

                            % Trim and initial condition
                            [x0, u0, trim, info] = set_straight_and_level_init( ...
                                CASE, BASE, merge(struct('state_layout',sim_opts.state_layout), sim_opts.trim_opts));

                            % Export trim controls for models/controllers that read globals
                            TRIM = u0;  %#ok<NASGU>
                            CURRENT_WIND = struct('speed_kts', wspd, 'dir_deg', wdir); %#ok<NASGU>

                            % Integrate
                            tspan = [0, sim_opts.t_end_s];
                            try
                                [t, x] = ode45(@EoMv2, tspan, x0, opts);
                                status = "ok";
                                note   = info.note;
                            catch ME
                                t = []; x = [];
                                status = "ode_error";
                                note   = string(ME.message);
                            end

                            % Log trajectory and meta
                            idx = idx + 1;
                            traj(idx).t    = t;
                            traj(idx).x    = x;
                            traj(idx).meta = struct('CASE',CASE,'u0',u0,'trim',trim,'info',info);

                            % One-line KPIs
                            kpi = struct();
                            kpi.alt_m          = a;
                            kpi.mass_kg        = m;
                            kpi.cg_x_frac_MAC  = cgx;
                            kpi.cg_y_frac_b    = cgy;
                            kpi.wind_speed_kts = wspd;
                            kpi.wind_dir_deg   = wdir;
                            kpi.Mach_target    = GRID.Mach_target;
                            kpi.heading_deg    = GRID.heading_deg;

                            kpi.trim_cost   = trim.cost;
                            kpi.trim_exit   = trim.exitflag;
                            kpi.Mach_est    = info.Mach_est;
                            kpi.Mach_err    = info.Mach_err;
                            kpi.status      = status;
                            kpi.note        = note;

                            rows = [rows; struct2table(kpi)]; %#ok<AGROW>
                        end
                    end
                end
            end
        end
    end

    % --- Assemble results ---
    if ~isempty(rows)
        summary = rows;
    else
        summary = table();
    end

    RESULTS = struct('summary',summary,'traj',traj,'grid',GRID,'sim_opts',sim_opts);
end

% ---------- small local helper ----------
function s = merge(a,b)
% MERGE  shallow-merge struct b into a
    s = a;
    if ~isstruct(b), return; end
    fn = fieldnames(b);
    for i = 1:numel(fn)
        s.(fn{i}) = b.(fn{i});
    end
end
