function root = setup_paths()
%SETUP_PATHS Put the step folders of this repo on the MATLAB path.
%   root = SETUP_PATHS() adds every step folder of the repo (the folders
%   whose name starts with a number and an underscore, 00_Collect_IO_data
%   to 10_Holdover_time_uncertainty) and returns the repo root. The step
%   folders are found by that pattern, so renaming or adding a step needs
%   no change here. Scripts call it at the top as
%
%       addpath(repo_root()); root = setup_paths();
%
%   where repo_root is a local function at the end of the script that
%   looks for this file, so they run with any current folder. Typing
%   setup_paths once in the Command Window (repo root as current folder)
%   also puts every script folder on the path, so the Run button never
%   asks to change folder.
%
%   Shared functions: 04_Kalman_Filter (Kalman_Filter_Predictor),
%   05_LQG_Controller (create_lqg), 06_MPC_Controller (create_mpc),
%   07_CL_validation_no_jamming (simulate_closed_loop), 08_Jamming
%   (jamming_mask), 10_Holdover_time_uncertainty (calculate_holdover_time).
%   The models ARX1-3 are read from fullfile(root,'01_ARX_identification'),
%   where the step 1 live script writes them.
%
%   Only the step folders themselves are added, not their subfolders. The
%   tuning scripts copy create_mpc.m and Kalman_Filter_Predictor.m into
%   every results/.../run_* folder, and those snapshot copies must never
%   shadow the real functions. So do not replace this with genpath.

root = fileparts(mfilename('fullpath'));

d = dir(root);
d = d([d.isdir]);
names = {d.name};
names = names(~cellfun(@isempty, regexp(names, '^\d+_', 'once')));
num = cellfun(@(s) sscanf(s, '%d', 1), names);
[~, order] = sort(num);
for i = order
    addpath(fullfile(root, names{i}));
end

end
