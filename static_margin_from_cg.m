function [SM_used, delta_SM] = static_margin_from_cg(SM_baseline, cg_baseline_frac, cg_case_frac)
% STATIC_MARGIN_FROM_CG  Update static margin from a CG-X shift (fractions of MAC).
%
%   [SM_used, delta_SM] = static_margin_from_cg(SM_baseline, cg_baseline_frac, cg_case_frac)
%
% Inputs
%   SM_baseline     : baseline static margin (unitless, e.g., 0.10 for 10% MAC)
%   cg_baseline_frac: baseline x_cg / cBar (fraction of MAC, e.g., 0.25)
%   cg_case_frac    : case     x_cg / cBar (fraction of MAC)
%
% Outputs
%   SM_used         : updated static margin for the case
%   delta_SM        : SM_used - SM_baseline  (should be negative for aft-CG moves)
%
% Convention:
%   SM = (x_np - x_cg) / cBar.  If CG moves aft (cg_case_frac increases),
%   SM decreases: SM_used = SM_baseline - (cg_case_frac - cg_baseline_frac).

    arguments
        SM_baseline      (1,1) double
        cg_baseline_frac (1,1) double
        cg_case_frac     (1,1) double
    end

    delta_SM = -(cg_case_frac - cg_baseline_frac);
    SM_used  = SM_baseline + delta_SM;
end
