function [x0, u0, trim, info] = set_straight_and_level_init(CASE, BASE, varargin)
% SET_STRAIGHT_AND_LEVEL_INIT  Compute trim (straight & level) and build initial state/control.
%
% Supports:
%   set_straight_and_level_init(CASE, BASE)
%   set_straight_and_level_init(CASE, BASE, optsStruct)
%
% opts fields (all optional):
%   .guess_deg    = [stab_deg, throttle_01, pitch_deg]  (default [0, 0.50, 3])
%   .use_fmincon  = false
%   .maxIter      = 300
%   .tolX         = 1e-5
%   .tolFun       = 1e-7
%   .state_layout = 'uvw_pr_phi_theta_psi_XYH'

    % ---- defaults ----
    opts = struct();
    opts.guess_deg    = [0, 0.50, 3.0];
    opts.use_fmincon  = false;
    opts.maxIter      = 300;
    opts.tolX         = 1e-5;
    opts.tolFun       = 1e-7;
    opts.state_layout = 'uvw_pr_phi_theta_psi_XYH';

    % ---- optional user opts ----
    if ~isempty(varargin)
        user = varargin{1};
        if ~isstruct(user)
            error('set_straight_and_level_init:BadOpts','Third argument must be a struct.');
        end
        fn = fieldnames(user);
        for k = 1:numel(fn), opts.(fn{k}) = user.(fn{k}); end
    end

    info = struct();

    % Expose globals commonly used by legacy stacks
    global CASE GLOBAL_CASE CURRENT_WIND MODEL
    CASE = CASE; %#ok<NASGU>
    GLOBAL_CASE = CASE; %#ok<NASGU>
    CURRENT_WIND = struct('speed_kts', CASE.wind.speed_kts, 'dir_deg', CASE.wind.dir_deg);
    % Seed MODEL as numeric (many EoM implementations use numeric cases)
    if isempty(MODEL) || ~(isscalar(MODEL) && (isnumeric(MODEL) || ischar(MODEL)))
        MODEL = 1;   % <-- if your EoMv2 uses different numeric for MachModel, change this (e.g., 2)
    end

    % ---------------------------
    % 1) Set up trim optimization
    % ---------------------------
    z0 = opts.guess_deg(:).';  % [stab_deg, throttle_01, pitch_deg]
    lb = [-15, 0.00, -5];
    ub = [ +15, 1.00, +15];

    obj = @(z) trim_objective_seeded(z, CASE, BASE, opts.state_layout);

    if opts.use_fmincon && exist('fmincon','file') == 2
        A=[];B=[];Aeq=[];Beq=[]; nonlcon=[];
        options = optimoptions('fmincon','Algorithm','sqp', ...
            'Display','none','MaxIterations',opts.maxIter, ...
            'OptimalityTolerance',opts.tolFun,'StepTolerance',opts.tolX);
        [z_opt, fval, exitflag, output] = fmincon(@(z)obj(clamp(z,lb,ub)), clamp(z0,lb,ub), ...
                                                  A,B,Aeq,Beq, lb,ub, nonlcon, options);
        solver = 'fmincon';
    else
        options = optimset('Display','none','MaxIter',opts.maxIter, ...
                           'TolFun',opts.tolFun,'TolX',opts.tolX);
        [z_opt, fval, exitflag, output] = fminsearch(@(z)obj(clamp(z,lb,ub)), z0, options);
        z_opt = clamp(z_opt, lb, ub);
        solver = 'fminsearch';
    end

    stab_deg   = z_opt(1);
    throttle01 = z_opt(2);
    pitch_deg  = z_opt(3);

    % ---------------------------
    % 2) Build initial state x0
    % ---------------------------
    V  = CASE.V_target_ms;
    u_b = V; v_b = 0; w_b = 0;
    p=0; q=0; r=0;
    phi = 0;
    theta = deg2rad(pitch_deg);
    psi = deg2rad(CASE.heading_deg);
    X=0; Y=0; H=CASE.alt_m;

    x0 = pack_state([u_b v_b w_b p q r phi theta psi X Y H], opts.state_layout);

    % ---------------------------
    % 3) Controls & bookkeeping
    % ---------------------------
    u0 = struct();
    u0.throttle01   = throttle01;
    u0.stab_deg     = stab_deg;
    u0.pitch_trim_d = pitch_deg;
    u0.rudder_deg   = 0.0;
    u0.aileron_deg  = 0.0;
    u0.speed_ms_cmd = V;

    trim = struct('z_opt', z_opt, 'cost', fval, 'exitflag', exitflag, ...
                  'solver', solver, 'output', output);

    a = CASE.atmos.a;
    Mach_est = V / max(a, eps);
    info.Mach_target = CASE.Mach_target;
    info.Mach_est    = Mach_est;
    info.Mach_err    = Mach_est - CASE.Mach_target;
    if abs(info.Mach_err) > 0.02
        info.note = "Estimated Mach deviates >0.02 from target; consider re-trim or adjust guess.";
    else
        info.note = "Trim within nominal Mach tolerance.";
    end
end

% =======================
% Helpers (local functions)
% =======================

function f = trim_objective_seeded(z_deg, CASEin, BASE, state_layout)
% Seeds legacy globals (u, x, CASE, CURRENT_WIND, MODEL) so TrimCostv2() can run
% even if it expects workspace variables. Prefers TrimCostv2(z, CASE), then TrimCostv2(z).

    % ---------- seed controls ----------
    stab_deg   = z_deg(1);
    throttle01 = min(max(z_deg(2),0),1);

    Useed = zeros(7,1);          % [dA dE dF throttle dR dAS dS]
    Useed(2) = deg2rad(stab_deg);
    Useed(4) = throttle01;

    global u TRIM CASE CURRENT_WIND MODEL
    u    = Useed;                            %#ok<NASGU>
    TRIM = struct('throttle01',throttle01,'stab_deg',stab_deg); %#ok<NASGU>
    CASE = CASEin;                           %#ok<NASGU>
    CURRENT_WIND = struct('speed_kts', CASEin.wind.speed_kts, 'dir_deg', CASEin.wind.dir_deg); %#ok<NASGU>
    if isempty(MODEL) || ~(isscalar(MODEL) && (isnumeric(MODEL) || ischar(MODEL)))
        MODEL = 1;  % adjust if your EoMv2 uses a different numeric for MachModel
    end

    % ---------- seed state (so TrimCostv2 can index x) ----------
    V     = CASEin.V_target_ms;
    theta = deg2rad(z_deg(3));
    psi   = deg2rad(CASEin.heading_deg);
    H     = CASEin.alt_m;

    v_can = [V 0 0  0 0 0  0 theta psi  0 0 H];   % [u v w p q r phi theta psi X Y H]
    x_loc = pack_state(v_can, state_layout);

    global x t
    x = x_loc;   %#ok<NASGU>
    t = 0;       %#ok<NASGU>

    % ---------- evaluate TrimCostv2 ----------
    f = Inf;

    % Preferred: explicit CASE arg
    try
        f = TrimCostv2(z_deg, CASEin);
        if ~isscalar(f) || ~isfinite(f), error('BadCost'); end
        return
    catch
        % Legacy: single-arg variant
        try
            f = TrimCostv2(z_deg);
            if ~isscalar(f) || ~isfinite(f), error('BadCost2'); end
            return
        catch
            % If it still fails, return large penalty (optimizer will move)
            f = 1e9;
            return
        end
    end
end

function y = clamp(x, lb, ub)
    y = min(max(x, lb), ub);
end

function x = pack_state(v, layout)
% PACK_STATE  Map canonical [u v w p q r phi theta psi X Y H] into EoM ordering.

    switch layout
        case 'uvw_pr_phi_theta_psi_XYH'
            x = v;

        case 'uvw_pr_XYH_phi_theta_psi'
            x = [v(1:6), v(10:12), v(7:9)];

        case 'custom'
            % >>> EDIT THIS BRANCH to match your exact EoMv2 state vector <<<
            % x = [ ... ];
            error('pack_state:custom','Define your custom state mapping.');

        otherwise
            error('Unknown state_layout "%s".', layout);
    end
end
