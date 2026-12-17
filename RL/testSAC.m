clear;
clc;
close all;

%% ========================================
% Load trained SAC
% ========================================

load("trainedSAC.mat", "agent");

agent.UseExplorationPolicy = false;

%% ========================================
% Real calibrated parameters
% ========================================

az = [0.4191 0.7860 0.4639];

Qmax = 85.0;

%% ========================================
% Timing
% ========================================

TsPlant = 0.05;
TsAgent = 2;
Tf = 250;

N = round(Tf/TsPlant);
Nhold = round(TsAgent/TsPlant);

%% ========================================
% Initial condition and reference
% =========================================

x = [35;25;30];

r1 = 25;
r2 = 15;

r3 = (az(1)^2*r1 + az(3)^2*r2) ...
   / (az(1)^2 + az(3)^2);

ref = [
    r1;
    r2;
    r3
];
%% ========================================
% Reward parameters
% Same as stepFunction.m
% ========================================

errorScale = 20;

lambdaTracking = 10;
lambdaProgress = 50;

%% ========================================
% Storage
% ========================================

X = zeros(3,N);
U = zeros(2,N);
E = zeros(3,N);

rewardTracking = [];
rewardProgress = [];
rewardBonus = [];
rewardTime = [];

xOld = x;

u = [0;0];

%% ========================================
% Simulation
% ========================================

for k = 1:N

    %% Save current state

    X(:,k) = x;

    e = ref - x;

    E(:,k) = e;

    %% SAC update every 2 s

    if mod(k-1,Nhold) == 0

        obs = [x/60; e/30];

        action = getAction(agent,{obs});

        if iscell(action)
            a = action{1};
        else
            a = action;
        end

        a = double(a(:));

        a = min(max(a,-1),1);

        u = (Qmax/2)*(a + 1);

    end

    %% Save control

    U(:,k) = u;

    %% Plant simulation

    x = tankEnvironment(x,u,az);

    %% ====================================
    % Reward calculation every 2 s
    % =====================================

    if mod(k,Nhold) == 0

        eOld = ref - xOld;
        eNew = ref - x;

        oldCost = sum((eOld/errorScale).^2);
        newCost = sum((eNew/errorScale).^2);

        % 1. Tracking reward

        rTracking = -lambdaTracking * newCost;

        % 2. Progress reward

        rProgress = lambdaProgress * ...
            (oldCost - newCost);

        % 3. Target bonus

        rBonus = 0;

        if all(abs(eNew) < 1.0)
            rBonus = 2;
        end

        if all(abs(eNew) < 0.25)
            rBonus = rBonus + 5;
        end

        % Store reward components

        rewardTracking(end+1) = rTracking;
        rewardProgress(end+1) = rProgress;
        rewardBonus(end+1) = rBonus;

        rewardTime(end+1) = k * TsPlant;

        % Update previous state

        xOld = x;

    end

end

%% ========================================
% Time vector
% ========================================

t = (0:N-1)*TsPlant;

%% ========================================
% Plot 1: Water levels
% ========================================

figure('Name','Water Levels');

plot(t,X(1,:),'LineWidth',1.3);
hold on;
plot(t,X(2,:),'LineWidth',1.3);
plot(t,X(3,:),'LineWidth',1.3);

yline(ref(1),'--','r1');
yline(ref(2),'--','r2');
yline(ref(3),'--','r3');

xlabel('Time [s]');
ylabel('Water level [cm]');
title('SAC Water Level Control');

legend('h1','h2','h3','Location','best');

grid on;

%% ========================================
% Plot 2: Pump commands
% ========================================

figure('Name','Pump Commands');

stairs(t,U(1,:),'LineWidth',1.3);
hold on;
stairs(t,U(2,:),'LineWidth',1.3);

xlabel('Time [s]');
ylabel('Pump flow [ml/s]');
title('SAC Pump Commands');

legend('Q1','Q2');

ylim([0 90]);

grid on;

%% ========================================
% Plot 3: Pump-rate changes
% ========================================

dU = diff(U,1,2);

tdU = t(2:end);

figure('Name','Pump Command Changes');

plot(tdU,dU(1,:),'LineWidth',1.2);
hold on;
plot(tdU,dU(2,:),'LineWidth',1.2);

xlabel('Time [s]');
ylabel('\Delta Q [ml/s]');
title('Pump Command Changes');

legend('\Delta Q1','\Delta Q2');

grid on;

%% ========================================
% Plot 4: Reward components
% ========================================

rewardTotal = rewardTracking ...
            + rewardProgress ...
            + rewardBonus;

figure('Name','Reward Components');

subplot(4,1,1);

stairs(rewardTime,rewardTracking,...
    'LineWidth',1.5);

ylabel('Tracking');
title('Tracking Reward');

grid on;

subplot(4,1,2);

stairs(rewardTime,rewardProgress,...
    'LineWidth',1.5);

yline(0,'--');

ylabel('Progress');
title('Progress Reward');

grid on;

subplot(4,1,3);

stairs(rewardTime,rewardBonus,...
    'LineWidth',1.5);

ylabel('Bonus');
title('Target Bonus');

yticks([0 2 7]);
ylim([-0.5 7.5]);

grid on;

subplot(4,1,4);

stairs(rewardTime,rewardTotal,...
    'LineWidth',1.5);

ylabel('Total Reward');
xlabel('Time [s]');
title('Total Reward');

grid on;

sgtitle('Reward Function Analysis');

%% ========================================
% Final values
% ========================================

fprintf('\n===== Final result =====\n');

fprintf('Final h1 = %.3f cm, reference = %.3f cm\n',...
    x(1),ref(1));

fprintf('Final h2 = %.3f cm, reference = %.3f cm\n',...
    x(2),ref(2));

fprintf('Final h3 = %.3f cm, reference = %.3f cm\n',...
    x(3),ref(3));

fprintf('\n');

fprintf('Final Q1 = %.3f ml/s\n',U(1,end));
fprintf('Final Q2 = %.3f ml/s\n',U(2,end));

fprintf('\n');

fprintf('Maximum |Delta Q1| = %.3f ml/s\n',...
    max(abs(dU(1,:))));

fprintf('Maximum |Delta Q2| = %.3f ml/s\n',...
    max(abs(dU(2,:))));

%% ========================================
% Tracking performance
% ========================================

finalError = abs(ref - x);

RMSE = sqrt(mean(E.^2,2));

fprintf('\n===== Tracking Performance =====\n');

fprintf('Final absolute error h1: %.3f cm\n',...
    finalError(1));

fprintf('Final absolute error h2: %.3f cm\n',...
    finalError(2));

fprintf('Final absolute error h3: %.3f cm\n',...
    finalError(3));

fprintf('\n');

fprintf('RMSE h1: %.3f cm\n',RMSE(1));
fprintf('RMSE h2: %.3f cm\n',RMSE(2));
fprintf('RMSE h3: %.3f cm\n',RMSE(3));

fprintf('Overall RMSE: %.3f cm\n',...
    sqrt(mean(E(:).^2)));

%% ========================================
% Reward statistics
% ========================================

fprintf('\n===== Reward Analysis =====\n');

fprintf('Number of RL steps: %d\n',...
    numel(rewardTime));

fprintf('Total tracking reward: %.3f\n',...
    sum(rewardTracking));

fprintf('Total progress reward: %.3f\n',...
    sum(rewardProgress));

fprintf('Total bonus reward: %.3f\n',...
    sum(rewardBonus));

fprintf('Total test reward: %.3f\n',...
    sum(rewardTotal));

%% ========================================
% Progress statistics
% ========================================

fprintf('\n===== Progress Statistics =====\n');

fprintf('Positive progress: %d steps\n',...
    sum(rewardProgress > 0));

fprintf('Negative progress: %d steps\n',...
    sum(rewardProgress < 0));

%% ========================================
% Bonus statistics
% ========================================

fprintf('\n===== Bonus Statistics =====\n');

fprintf('Bonus = 0: %d steps\n',...
    sum(rewardBonus == 0));

fprintf('Bonus = 2: %d steps\n',...
    sum(rewardBonus == 2));

fprintf('Bonus = 7: %d steps\n',...
    sum(rewardBonus == 7));

fprintf('Bonus activation rate: %.2f %%\n',...
    100 * mean(rewardBonus > 0));

fprintf('Full bonus activation rate: %.2f %%\n',...
    100 * mean(rewardBonus == 7));