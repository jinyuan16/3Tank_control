function [InitialObservation, LoggedSignals] = resetFunction()

%% ========================================
% Real calibrated parameters
% =========================================

az = [0.4191 0.7860 0.4639];

%% ========================================
% Random initial state
%
% Requirements:
%   10 <= h2 < h3 < h1 <= 50
%   h1 - h2 <= 10
% =========================================

h2 = 10 + 30*rand;

gapH = 2 + 8*rand;

fractionH = 0.2 + 0.6*rand;

h3 = h2 + fractionH*gapH;
h1 = h2 + gapH;

x0 = [
    h1;
    h2;
    h3
];

%% ========================================
% Random physically feasible reference
%
% r1 and r2 are randomly generated.
% r3 is calculated from the steady-state
% flow balance of tank 3.
% =========================================

r2 = 10 + 30*rand;

gapR = 2 + 8*rand;

r1 = r2 + gapR;

%% Steady-state equilibrium of tank 3

r3 = (az(1)^2*r1 + az(3)^2*r2) ...
   / (az(1)^2 + az(3)^2);

ref = [
    r1;
    r2;
    r3
];

%% ========================================
% Store
% =========================================

LoggedSignals.State = x0;

LoggedSignals.Reference = ref;

%% ========================================
% Initial tracking error
% =========================================

e0 = ref - x0;

%% ========================================
% Observation
% =========================================

InitialObservation = [
    x0/60;
    e0/30
];

end