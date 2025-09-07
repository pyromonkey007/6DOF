function visualize_results_quick(RESULTS, idxs)
% VISUALIZE_RESULTS_QUICK  Fast plots to sanity-check trajectories.
%
%   visualize_results_quick(RESULTS)
%   visualize_results_quick(RESULTS, idxs)   % vector of run indices to show
%
% Shows: Altitude vs time, Mach vs time, Pitch/Theta vs time.
% Adapts to RESULTS.sim_opts.state_layout used in run_param_sweep().
%
% Notes:
% - Mach uses CASE.atmos.a from each run (good for short sims).
% - If your EoM uses a different state ordering, ensure sim_opts.state_layout matches.

    if nargin < 2 || isempty(idxs)
        n = numel(RESULTS.traj);
        idxs = 1:min(n,6);  % default: first up to 6 runs
    end
    if isempty(idxs), disp('No runs to visualize.'); return; end

    layout = 'uvw_pr_phi_theta_psi_XYH';
    if isfield(RESULTS,'sim_opts') && isfield(RESULTS.sim_opts,'state_layout')
        layout = RESULTS.sim_opts.state_layout;
    end
    idxmap = indices_by_layout(layout);

    for k = 1:numel(idxs)
        i = idxs(k);
        if i<1 || i>numel(RESULTS.traj), continue; end

        t  = RESULTS.traj(i).t;
        x  = RESULTS.traj(i).x;
        m  = RESULTS.traj(i).meta;

        if isempty(t) || isempty(x), continue; end

        % Pull state channels
        u = x(:,idxmap.u); v = x(:,idxmap.v); w = x(:,idxmap.w);
        theta = x(:,idxmap.theta);
        H = x(:,idxmap.H);   % altitude positive-up

        V = sqrt(u.^2 + v.^2 + w.^2);
        a = m.CASE.atmos.a;
        Mach = V / max(a, eps);

        figure('Name',sprintf('Run %d',i),'Color','w');
        tl = tiledlayout(3,1,'TileSpacing','compact','Padding','compact');

        % Altitude
        nexttile; plot(t, H, 'LineWidth',1.2);
        grid on; xlabel('Time [s]'); ylabel('Altitude H [m]');
        title(sprintf('Run %d — Altitude', i));

        % Mach
        nexttile; plot(t, Mach, 'LineWidth',1.2);
        grid on; xlabel('Time [s]'); ylabel('Mach [-]');
        title('Mach');

        % Pitch (theta)
        nexttile; plot(t, rad2deg(theta), 'LineWidth',1.2);
        grid on; xlabel('Time [s]'); ylabel('\theta [deg]');
        title('Pitch Angle');

        caseStr = sprintf('Alt=%g m | Mass=%.0f kg | CGx=%+.3f MAC | CGy=%+.3f b | Wind=%g kt from %g° | Target M=%.2f', ...
            m.CASE.alt_m, m.CASE.mass_kg, m.CASE.cg_x_frac_MAC, m.CASE.cg_y_frac_b, ...
            m.CASE.wind.speed_kts, m.CASE.wind.dir_deg, m.CASE.Mach_target);
        sgtitle(caseStr, 'FontWeight','bold');

        % Print quick notes to console
        fprintf('Run %d: status=%s, trim_cost=%.3g, Mach_est=%.3f (err=%.3f)\n', ...
            i, string(m.info.note), m.trim.cost, m.info.Mach_est, m.info.Mach_err);
    end
end

% --- helpers ---
function idx = indices_by_layout(layout)
% Return indices for channels used here under known layouts.
% Canonical order reference (not required, for clarity):
% [u v w p q r phi theta psi X Y H]
    switch layout
        case 'uvw_pr_phi_theta_psi_XYH'
            idx.u=1; idx.v=2; idx.w=3;
            idx.p=4; idx.q=5; idx.r=6;
            idx.phi=7; idx.theta=8; idx.psi=9;
            idx.X=10; idx.Y=11; idx.H=12;

        case 'uvw_pr_XYH_phi_theta_psi'
            idx.u=1; idx.v=2; idx.w=3;
            idx.p=4; idx.q=5; idx.r=6;
            idx.X=7; idx.Y=8; idx.H=9;
            idx.phi=10; idx.theta=11; idx.psi=12;

        otherwise
            error('visualize_results_quick:layout', ...
                'Unknown state layout "%s". Update indices_by_layout().', layout);
    end
end
