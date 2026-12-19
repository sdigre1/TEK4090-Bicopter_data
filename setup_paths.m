function root = setup_paths()
%SETUP_PATHS Put the step folders of this repo on the MATLAB path.
%   root = SETUP_PATHS() adds the step folders that hold shared functions
%   (Kalman filter, LQG, MPC, closed-loop simulation, holdover time) and
%   returns the repo root. Scripts call it at the top as
%
%       addpath(repo_root()); root = setup_paths();
%
%   where repo_root is a local function at the end of the script, so
%   they run with any current folder. Typing setup_paths once in the
%   Command Window (repo root as current folder) also puts the script
%   folders 0-9 on the path, so the Run button never asks to change folder.
%
%   The models ARX1-3 are read from fullfile(root,'1_ARX_identification'),
%   where the step 1 live script writes them.
%
%   Only the step folders themselves are added, not their subfolders. The
%   tuning scripts copy create_mpc.m and Kalman_Filter_Predictor.m into
%   every results/.../run_* folder, and those snapshot copies must never
%   shadow the real functions. So do not replace this with genpath.

root = fileparts(mfilename('fullpath'));

steps = {'0_Collect_IO_data', ...
         '1_ARX_identification', ...
         '2_ARX_quality_models', ...
         '3_Parameter_estimation', ...
         '4_Kalman_Filter_LQG', ...          % Kalman_Filter_Predictor, create_lqg
         '5_MPC_Controller', ...             % create_mpc
         '6_CL_validation_no_jamming', ...   % simulate_closed_loop
         '7_Jamming', ...
         '8_Holdover_and_baseline', ...
         '9_Holdover_time_uncertainty'};     % calculate_holdover_time

for i = 1:numel(steps)
    folder = fullfile(root, steps{i});
    if isfolder(folder)
        addpath(folder);
    end
end

end
