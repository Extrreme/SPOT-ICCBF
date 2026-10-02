%% ============================================================
%  RL-ICCBF initSettings
% =============================================================

clear; clc; close all;

%% SETTINGS
% SPOTEmulate root folder
SPOT_EMU = "C:\Users\click\Desktop\Research\SPOTEmulate\SPOTEmulate\";

% Choose the RL model here
MODEL_NAME = "PPO_adaptive_l2_n128_lr0.0003D_std0.2_ne10_g0.9997_ent0.01_scratch_rand_anneal_resid_prop/"; % "adaptive_5of5_4457_FROMSCRATCH"; % "adaptive_5of5_4517"; % "adaptive_5of5_4457_FROMSCRATCH";

% Python executable in the Miniforge 'spot' environment
PYTHON_EXE = "C:\Users\click\miniforge3\envs\spot\python.exe";


%%
MODEL_DIR = fullfile( ...
    SPOT_EMU, ...
    "TrainedModels", ...
    MODEL_NAME);

assert(isfolder(MODEL_DIR), ...
    "RL model folder does not exist: %s", MODEL_DIR);

assert(isfile(fullfile(MODEL_DIR,"best_model.zip")), ...
    "best_model.zip not found in: %s", MODEL_DIR);

assert(isfile(fullfile(MODEL_DIR,"vecnormalize.pkl")), ...
    "vecnormalize.pkl not found in: %s", MODEL_DIR);


% reset previously loaded Python policy if necessary
pe = pyenv;

if pe.Status == "Loaded"

    if pe.ExecutionMode == "OutOfProcess"
        terminate(pe);
    % else
    %     error(["Python is already loaded InProcess. " ...
    %            "Restart MATLAB and run setup_RL_policy again."]);
    end
end

clear call_python_policy


% Tell Python which model to use
setenv("SPOT_RL_MODEL", MODEL_DIR);


% Configure Python
% pyenv( ...
%     Version=PYTHON_EXE, ...
%     ExecutionMode="OutOfProcess");

pyenv( ...
    Version=PYTHON_EXE, ...
    ExecutionMode="InProcess");

% Add paths
addpath(fullfile(SPOT_EMU,"SPOT_pyenv_bridge"));
addpath(genpath('../SPOT-main'))

insert(py.sys.path, int32(0), SPOT_EMU);


% Load policy
policy = py.importlib.import_module("spot_rl_policy_torch");


% Verify loaded model
loaded_model = string(py.getattr(policy,"_DIR"));

fprintf("\n============================================\n");
fprintf(" RL policy initialized successfully\n");
fprintf("============================================\n");
fprintf("Model:\n  %s\n\n", MODEL_NAME);
fprintf("Model directory:\n  %s\n\n", loaded_model);
fprintf("Python:\n  %s\n", PYTHON_EXE);
fprintf("============================================\n\n");