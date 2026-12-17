clear;
clc;
close all;

%% ========================================
% Observation space
% =========================================

obsInfo = rlNumericSpec([6 1]);

obsInfo.Name = ...
    "Normalized tank states and tracking errors";

%% ========================================
% Action space
% =========================================

actInfo = rlNumericSpec([2 1], ...
    LowerLimit=[-1;-1], ...
    UpperLimit=[1;1]);

actInfo.Name = "Normalized pump commands";

%% ========================================
% Create RL environment
% =========================================

env = rlFunctionEnv( ...
    obsInfo, ...
    actInfo, ...
    @stepFunction, ...
    @resetFunction);

disp("RL environment created.");

validateEnvironment(env);

disp("Environment validation successful.");

%% ========================================
% Create SAC agent
% =========================================

agent = rlSACAgent(obsInfo,actInfo);

disp("New SAC agent created.");

%% ========================================
% Timing
% =========================================

TsAgent = 2;

Tf = 200;

maxSteps = round(Tf/TsAgent);

agent.AgentOptions.SampleTime = TsAgent;

fprintf("Episode duration: %.1f s\n",Tf);

fprintf("RL sample time: %.2f s\n",TsAgent);

fprintf("Steps per episode: %d\n",maxSteps);

%% ========================================
% Training options
% =========================================

trainOpts = rlTrainingOptions( ...
    MaxEpisodes=300, ...
    MaxStepsPerEpisode=maxSteps, ...
    ScoreAveragingWindowLength=20, ...
    Verbose=true, ...
    Plots="training-progress");

%% ========================================
% Train SAC agent
% =========================================

trainingStats = train(agent,env,trainOpts);

%% ========================================
% Disable exploration for deployment
% =========================================

agent.UseExplorationPolicy = false;

%% ========================================
% Save trained agent
% =========================================

save("trainedSAC.mat","agent","trainingStats");

disp("Training finished.");

disp("Saved as trainedSAC.mat");