% sweep_quickstart.m
clc;
clear all;
BASE = build_baseline_struct(struct('builderFcn','BusinJetM2'));  % or omit if MAT exists
RESULTS = run_param_sweep(BASE, 'lite', struct('t_end_s', 45));
visualize_results_quick(RESULTS);
