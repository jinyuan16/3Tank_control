function [NextObservation, Reward, IsDone, LoggedSignals] = ...
    stepFunction(Action, LoggedSignals)

%% System parameters

az = [0.4191 0.7860 0.4639];

Qmax = 85.0;

TsPlant = 0.05;
TsAgent = 2.0;

Nsub = round(TsAgent/TsPlant);

%% Current state and reference

x = LoggedSignals.State;
ref = LoggedSignals.Reference;

eOld = ref - x;

%% Convert normalized action to pump flow

a = double(Action(:));
a = min(max(a,-1),1);

u = (Qmax/2)*(a + 1);

%% Simulate the three-tank system

xNext = x;

for i = 1:Nsub
    xNext = tankEnvironment(xNext,u,az);
end

eNew = ref - xNext;

%% Tracking cost

errorScale = 20;

oldCost = sum((eOld/errorScale).^2);
newCost = sum((eNew/errorScale).^2);

trackingCost = newCost;

%% Progress reward

progressReward = oldCost - newCost;

%% Target bonus

%% Tracking cost

errorScale = 20;

eOldNorm = eOld/errorScale;
eNewNorm = eNew/errorScale;

oldCost = sum(eOldNorm.^2);
newCost = sum(eNewNorm.^2);

trackingCost = newCost;

%% Progress reward

progressReward = oldCost - newCost;

%% Target bonus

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

%% Reward weights

lambdaTracking = 10;
lambdaProgress = 50;

%% Total reward

Reward = -lambdaTracking * trackingCost ...
         +lambdaProgress * progressReward ...
         +targetBonus;

%% Reward weights

lambdaTracking = 10;
lambdaProgress = 50;

%% Total reward

Reward = -lambdaTracking * trackingCost ...
         +lambdaProgress * progressReward ...
         +targetBonus;

%% Next observation

NextObservation = [xNext/60; eNew/30];

%% Update logged signals

LoggedSignals.State = xNext;
LoggedSignals.PreviousAction = u;

%% Termination condition

IsDone = any(xNext > 60) || ...
         any(xNext < 0) || ...
         any(~isfinite(xNext));

end