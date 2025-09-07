function [Ixx, Iyy, Izz, Ixz] = compute_inertia_from_cg( ...
        m0, Ixx0, Iyy0, Izz0, Ixz0, ...
        m1, cBar, b, delta_cg_frac_x, delta_cg_frac_y)
% COMPUTE_INERTIA_FROM_CG  Update inertias for mass change and CG shift (Δx, Δy).
%
%   [Ixx, Iyy, Izz, Ixz] = compute_inertia_from_cg( ...
%       m0, Ixx0, Iyy0, Izz0, Ixz0, ...
%       m1, cBar, b, delta_cg_frac_x, delta_cg_frac_y)
%
% Inputs
%   m0, I**0  : baseline mass and inertias about *baseline CG* in body axes
%   m1        : case mass
%   cBar, b   : mean aerodynamic chord and span (meters)
%   delta_*   : CG shift from baseline to case, as FRACTIONS of MAC/span:
%               delta_cg_frac_x = (x_cg_case - x_cg_base)/cBar
%               delta_cg_frac_y = (y_cg_case - y_cg_base)/b
%
% Outputs
%   Ixx,Iyy,Izz,Ixz : updated inertias about the *case CG* in the same body axes
%
% Method
%   1) Mass scaling: I_scaled = I0 * (m1/m0).
%   2) Parallel-axis from baseline CG to case CG:  I1 = I_scaled - m1*(d^2*I - d*d^T),
%      where d = [Δx, Δy, 0] in meters and I is 3x3 identity.
%
% Notes
%   - We keep only {Ixx, Iyy, Izz, Ixz} because your EOM uses these; Ixy=Iyz=0.
%   - For small Δy (±1% b) the change is modest and stable.
%   - If you have explicit per-case inertias, prefer passing those directly.

    arguments
        m0  (1,1) double {mustBePositive}
        Ixx0 (1,1) double {mustBeNonnegative}
        Iyy0 (1,1) double {mustBeNonnegative}
        Izz0 (1,1) double {mustBeNonnegative}
        Ixz0 (1,1) double
        m1  (1,1) double {mustBePositive}
        cBar (1,1) double {mustBePositive}
        b    (1,1) double {mustBePositive}
        delta_cg_frac_x (1,1) double
        delta_cg_frac_y (1,1) double
    end

    % --- Step 0: guardrails on large shifts (informational) ---
    if abs(delta_cg_frac_x) > 0.06 || abs(delta_cg_frac_y) > 0.03
        warning('compute_inertia_from_cg:LargeShift', ...
            'CG shifts are large (dx=%.3f MAC, dy=%.3f span); results may be less accurate.', ...
            delta_cg_frac_x, delta_cg_frac_y);
    end

    % --- Step 1: mass scaling (geometry unchanged) ---
    ratio  = m1 / max(eps, m0);
    Ixx_sc = Ixx0 * ratio;
    Iyy_sc = Iyy0 * ratio;
    Izz_sc = Izz0 * ratio;
    Ixz_sc = Ixz0 * ratio;

    % Assemble scaled inertia tensor with only Ixz cross-term
    I_sc = [ Ixx_sc,    0.0,    Ixz_sc; ...
                0.0,  Iyy_sc,     0.0;  ...
             Ixz_sc,    0.0,  Izz_sc ];

    % --- Step 2: parallel-axis correction from baseline CG -> case CG ---
    dx = delta_cg_frac_x * cBar;   % meters
    dy = delta_cg_frac_y * b;      % meters
    dz = 0.0;                      % assume no vertical CG shift

    d  = [dx; dy; dz];
    d2 = (dx*dx + dy*dy + dz*dz);
    I3 = eye(3);

    I_new = I_sc - m1 * ( d2*I3 - (d*d.') );

    % --- Step 3: extract the components you use ---
    Ixx = I_new(1,1);
    Iyy = I_new(2,2);
    Izz = I_new(3,3);
    Ixz = I_new(1,3);   % = I_new(3,1)

    % Final sanity checks to avoid negative small numbers from numerics
    Ixx = max(Ixx, 0); Iyy = max(Iyy, 0); Izz = max(Izz, 0);
end
