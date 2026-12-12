%% MAE 453 MATLAB Assignment 3
% Jaden Herman
% McDonnell Douglas DC-8 at sea level

clear;
clc;
close all;

%% A. Aircraft parameters and longitudinal derivatives
Mach = 0.218;
U1 = 243;         % trim airspeed, ft/s
W = 190000;       % lbf
S = 2600.0;       % ft^2
b = 142.3;        % ft
cbar = 23.0;      % ft
xbar_cg = 0.15;   % CG location as a fraction of cbar
alpha_trim = 10.36; % deg
Ixx = 3.16e6;     % Stability-axis inertias, slug*ft^2
Iyy = 2.94e6;
Izz = 5.51e6;
Ixz = -4.14e5;
g = 32.2;         % ft/s^2

X_u = -0.0291;
X_alpha = 15.32;
Z_u = -0.251;
Z_alpha = -152.8;
M_u = 0.0000;
M_alpha = -2.118;
M_alphadot = -0.260;
M_q = -0.792;
X_de = 0.0;
Z_de = -10.17;
M_de = -1.351;

Z_alphadot = 0;
Z_q = 0;

%% B. Save .mat 
scriptFolder = fileparts(mfilename('fullpath'));
dataFile = fullfile(scriptFolder, 'DC8_SeaLevel.mat');
save(dataFile, 'Mach', 'U1', 'W', 'S', 'b', 'cbar', 'xbar_cg', ...
    'alpha_trim', 'Ixx', 'Iyy', 'Izz', 'Ixz', 'g', ...
    'X_u', 'X_alpha', 'Z_u', 'Z_alpha', 'Z_alphadot', 'Z_q', ...
    'M_u', 'M_alpha', 'M_alphadot', 'M_q', 'X_de', 'Z_de', 'M_de');

%% C. Call function and compute + plot
longitudinal_dynamics(dataFile, 'McDonnell Douglas DC-8 at Sea Level');
