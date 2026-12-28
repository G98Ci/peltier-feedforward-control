%% Main script: identification, controller design, simulations & experimental data
% Run this script with MATLAB's Current Folder set to the "matlab" folder of the repository.
clear; close all; clc;

dataDir = 'data';

%% 1. Configuration (aligned with firmware/peltier_controller/peltier_controller.ino)
cfg = struct();
cfg.Ts           = 0.2;                % [s] Sampling period
cfg.V_ref        = 0.16;               % [V] Peltier voltage set-point
cfg.Vf_ref       = 0.0;                % [V] Fan reference: fan off (dVf = Vf - Vf_ref)
cfg.t_start      = 250.0;              % [s] Initial settling time at Vf_init
cfg.t_end        = 850.0;              % [s] Simulation length
cfg.Vf_init      = 6.0;                % [V] Initial fan voltage before the disturbances
cfg.Vf_step_post = 12.0;               % [V] Fan voltage after the single step

% Standard multi-step profile
cfg.multi_levels = [6, 12, 8, 4, 10];       % [V]
cfg.multi_times  = [0, 250, 400, 550, 700]; % [s]

% Random profiles (steps and ramps)
cfg.Vf_min = 4.0;                      % [V] Random minimum (above the fan start-up threshold)
cfg.Vf_max = 12.0;                     % [V] Random maximum
cfg.dt_min = 20.0;                     % [s] Minimum step/segment duration
cfg.dt_max = 60.0;                     % [s] Maximum step/segment duration
cfg.seed   = 42;                       % Fixed random seed

% Run & export options
recompute_models = false;              % true to force a new tfest estimation
Kp_custom        = [];                 % [] = use pidtune(G21, 'PI')
Ki_custom        = [];                 % [] = use pidtune(G21, 'PI')
show_models      = true;               % Plot compare() of G(s) and H(s)
export_figures   = true;               % Save PNG (300 dpi) + PDF in export/
export_formats   = {'png', 'pdf'};

outDir = '';
if export_figures
    outDir = 'export';
end

%% 2. Experimental files logged by the Arduino (leave '' until available)
% Put the file name (in data/ or a full path) to enable the Real vs Simulation plots.
% Supports both new CSVs (7 columns, with u_ff) and old 6-column CSVs.
exp_files = struct( ...
    'single_step',    struct('pi', '', 'ff_stat', '', 'ff_din', ''), ...
    'multistep_std',  struct('pi', 'exp_multistep_std_pi.csv', 'ff_stat', '', 'ff_din', 'exp_multistep_std_ff_dyn.csv'), ...
    'multistep_rand', struct('pi', '', 'ff_stat', '', 'ff_din', ''), ...
    'multiramp_rand', struct('pi', '', 'ff_stat', '', 'ff_din', '') ...
);

%% 3. Identification of G(s) and H(s) + validation (compare)
if ~exist('models', 'var') || recompute_models || ~isfield(models, 'G21') || models.Ts ~= cfg.Ts
    models = lab_tools.identify_models(dataDir, cfg.Ts);
end
if show_models
    lab_tools.plot_models(models, '01_models', outDir, export_formats);
end

%% 4. Design of PI, static FF and dynamic FF (parameters are printed)
ctrl = lab_tools.design_controllers(models, Kp_custom, Ki_custom);

%% 5. Simulation of the 4 disturbance profiles (PI only vs static FF vs dynamic FF)
scenarios = {
    'single_step',    '02_sim_single_step';
    'multistep_std',  '03_sim_multistep_std';
    'multistep_rand', '04_sim_multistep_rand';
    'multiramp_rand', '05_sim_multiramp_rand'
};

sim = struct();
for i = 1:size(scenarios, 1)
    key      = scenarios{i, 1};
    out_name = scenarios{i, 2};
    sim.(key) = lab_tools.simulate_profile(models, ctrl, key, cfg);
    lab_tools.plot_simulation(sim.(key), out_name, outDir, export_formats);
end

%% 6. Simulation vs experimental data (only for the files set in exp_files)
exp_res = struct();
for i = 1:size(scenarios, 1)
    key = scenarios{i, 1};
    exp_res.(key) = lab_tools.compare_experimental( ...
        models, ctrl, exp_files.(key), cfg, dataDir, ...
        sim.(key).plot_title, ['06_exp_' key], outDir, export_formats);
end
