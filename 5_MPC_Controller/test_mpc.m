clear;
clc;
close all;

%% Paths: works with any current folder (the repo is found from this file)
root = repo_root();
addpath(root); setup_paths();

%% Load identified model
model = load(fullfile(root,'1_ARX_identification','ARX1.mat')); % Change this to which model you want to test (ARX1 or ARX2 or ARX3)

A = model.A;
B = model.B;
C = model.C;
D = model.D;
Ts = model.Ts;

%% State initialization
nx = size(A,1);

%% Create MPC controller

mpcobj = create_mpc(A, B, C, D, Ts);

% Initialize MPC state
xmpc = mpcstate(mpcobj);

%% Simulation settings

Tsim = 20;
t = 0:Ts:Tsim;
N = length(t);

%
%r = deg2rad(10) * ones(1, N); Reference angle: 10 degrees

% Sinusoidal reference angle
amplitude = deg2rad(2);
frequency = 0.2; % Hz
r = amplitude*sin(2*pi*frequency*t);

% Initial state
x = zeros(nx,1);

% Store simulation results
y = zeros(1, N);
u = zeros(1, N);

%% Closed-loop simulation

for k = 1:N

    % Calculate system output
    y(k) = C*x;

    % Provide current state to MPC
    xmpc.Plant = x;

    % Calculate optimal control input
    u(k) = mpcmove(mpcobj, xmpc, [], r(k));

    % Update system state
    x = A*x + B*u(k);

end

%% Plot results

figure;

subplot(2,1,1);

plot(t, rad2deg(r), 'k--', 'LineWidth', 1.5);
hold on;
plot(t, rad2deg(y), 'b', 'LineWidth', 1.5);

xlabel('Time [s]');
ylabel('Angle [deg]');
title('MPC reference tracking');
legend('Reference', 'System response');
grid on;

subplot(2,1,2);

plot(t, u, 'LineWidth', 1.5);
hold on;

%yline(1, 'r--');
%yline(-1, 'r--');
yline(7, 'r--');
yline(-7, 'r--');

xlabel('Time [s]');
ylabel('Control input');
title('MPC control effort');
grid on;


%% Local functions
function root = repo_root()
% Repo root: the folder that holds setup_paths.m and 1_ARX_identification/.
% Looked for from this file's folder, then the file open in the editor,
% then the current folder, so the script runs with any current folder
% (Run button, Run Section or typed in the Command Window).
    starts = {fileparts(mfilename('fullpath'))};
    try
        starts{end+1} = fileparts(matlab.desktop.editor.getActiveFilename);
    catch
    end
    starts{end+1} = pwd;
    for i = 1:numel(starts)
        d = starts{i};
        for up = 0:2
            if ~isempty(d) && isfile(fullfile(d, 'setup_paths.m')) ...
                    && isfolder(fullfile(d, '1_ARX_identification'))
                root = d;
                return
            end
            d = fileparts(d);
        end
    end
    error(['Cannot find the repo (the folder with setup_paths.m). Open the ' ...
        'script from the repo, or make the repo root the current folder.']);
end
