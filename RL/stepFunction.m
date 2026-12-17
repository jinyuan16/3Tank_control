function [NextObservation, Reward, IsDone, LoggedSignals] = ...
    stepFunction(Action, LoggedSignals)

%% ========================================
% Real calibrated parameters
% =========================================

az = [0.4191 0.7860 0.4639];

Qmax = 85.0;

%% ========================================
% Timing
% =========================================

TsPlant = 0.05;
TsAgent = 2.0;

Nsub = round(TsAgent/TsPlant);

%% ========================================
% Current state and reference
% =========================================

x = LoggedSignals.State;

ref = LoggedSignals.Reference;

%% ========================================
% Current tracking error BEFORE action
% =========================================

eOld = ref - x;

%% ========================================
% 1. SAC normalized action
% =========================================

a = double(Action(:));

a = min(max(a,-1),1);

%% ========================================
% 2. Convert normalized action to pump flow
% =========================================

u = (Qmax/2)*(a + 1);

%% ========================================
% 3. Simulate tank for one RL step
% =========================================

xNext = x;

for i = 1:Nsub

    xNext = tankEnvironment(xNext,u,az);

end

%% ========================================
% 4. New tracking error
% =========================================

eNew = ref - xNext;

%% ========================================
% 5. Normalized errors
% =========================================

errorScale = 20;

alpha = 1.0;

eOldNorm = eOld/errorScale;
eNewNorm = eNew/errorScale;

%% ========================================
% 6. Combined tracking cost
%
% Quadratic error + absolute error
% =========================================

oldCost = sum(eOldNorm.^2 ...
            + alpha*abs(eOldNorm));

newCost = sum(eNewNorm.^2 ...
            + alpha*abs(eNewNorm));

trackingCost = newCost;

%% ========================================
% 7. Progress reward
% =========================================

progressReward = oldCost - newCost;

%% ========================================
% 8. Multi-level target bonus
% =========================================

maxError = max(abs(eNew));

if maxError < 0.3

    targetBonus = 7.0;

elseif maxError < 0.5

    targetBonus = 4.0;

elseif maxError < 1.0

    targetBonus = 2.0;

elseif maxError < 2.0

    targetBonus = 1.0;

else

    targetBonus = 0;

end

%% ========================================
% 9. Total reward
%
% Tracking + Progress + Multi-level bonus
% NO pump penalty
% NO delta-u penalty
% =========================================

lambdaTracking = 10;
lambdaProgress = 50;

Reward = ...
    -lambdaTracking * trackingCost ...
    +lambdaProgress * progressReward ...
    +targetBonus;

%% ========================================
% 10. Next observation
% =========================================

NextObservation = [
    xNext/60;
    eNew/30
];

%% ========================================
% 11. Save new state
% =========================================

LoggedSignals.State = xNext;

LoggedSignals.PreviousAction = u;

%% ========================================
% 12. Safety termination
% =========================================

IsDone = ...
       any(xNext > 60) ...
    || any(xNext < 0) ...
    || any(~isfinite(xNext));

end