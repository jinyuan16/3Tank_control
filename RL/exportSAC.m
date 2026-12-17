function exportSAC()

clc;

%% ========================================
% Locate folders and trained agent
% =========================================

rlFolder = fileparts(mfilename('fullpath'));
mainFolder = fileparts(rlFolder);

agentFile = fullfile(rlFolder, 'trainedSAC.mat');

assert(isfile(agentFile), ...
    'Trained SAC agent not found.');

%% ========================================
% Load trained agent
% =========================================

data = load(agentFile, 'agent');

agent = data.agent;
agent.UseExplorationPolicy = false;

obsInfo = getObservationInfo(agent);
actInfo = getActionInfo(agent);

assert(isequal(obsInfo.Dimension, [6 1]), ...
    'Expected 6 observations.');

assert(isequal(actInfo.Dimension, [2 1]), ...
    'Expected 2 actions.');

%% ========================================
% Generate policy in temporary folder
% =========================================

oldFolder = pwd;

tempFolder = tempname;
mkdir(tempFolder);

cleanupObj = onCleanup(@() cd(oldFolder));

cd(tempFolder);

clear tankSACPolicy

generatePolicyFunction(agent, ...
    FunctionName="tankSACPolicy", ...
    MATFileName="tankSACPolicyData");

rehash;

%% ========================================
% Verify exported policy
% =========================================

X = [40 30 20;
     20 10 16;
     30 15 18];

R = [30 20 20;
     10 16 16;
     20 18 18];

for k = 1:size(X,2)

    x = X(:,k);
    ref = R(:,k);

    obs = [x/60; (ref-x)/30];

    a1 = getAction(agent, {obs});

    if iscell(a1)
        a1 = a1{1};
    end

    a2 = tankSACPolicy(obs);

    a1 = double(a1(:));
    a2 = double(a2(:));

    assert(numel(a2)==2 && all(isfinite(a2)), ...
        'Invalid policy output.');

    assert(max(abs(a1-a2)) < 1e-5, ...
        'Exported policy does not match agent.');

end

disp("Policy verification passed.");

%% ========================================
% Create numbered archive folder
% =========================================

saveRoot = fullfile(rlFolder, 'SavedPolicies');

if ~isfolder(saveRoot)
    mkdir(saveRoot);
end

policyNumber = 1;

while isfolder(fullfile(saveRoot, ...
        sprintf('Policy_%02d', policyNumber)))

    policyNumber = policyNumber + 1;

end

policyName = sprintf('Policy_%02d', policyNumber);

saveFolder = fullfile(saveRoot, policyName);

mkdir(saveFolder);

%% ========================================
% Archive policy and training files
% =========================================

files = {
    'tankSACPolicy.m';
    'tankSACPolicyData.mat'
};

for k = 1:numel(files)

    copyfile(fullfile(tempFolder, files{k}), ...
        saveFolder);

end

copyfile(agentFile, saveFolder);

copyfile(fullfile(rlFolder, ...
    'stepFunction.m'), saveFolder);

%% ========================================
% Backup previous active policy
% =========================================

backupFolder = fullfile(mainFolder, ...
    'policy_backup', ...
    char(datetime('now', ...
    'Format','yyyyMMdd_HHmmss_SSS')));

mkdir(backupFolder);

for k = 1:numel(files)

    oldFile = fullfile(mainFolder, files{k});

    if isfile(oldFile)
        copyfile(oldFile, backupFolder);
    end

end

%% ========================================
% Update active policy in main folder
% =========================================

clear tankSACPolicy

for k = 1:numel(files)

    copyfile(fullfile(saveFolder, files{k}), ...
        fullfile(mainFolder, files{k}), 'f');

end

cd(mainFolder);

clear tankSACPolicy
rehash;

%% ========================================
% Display results
% =========================================

disp("================================");
disp("SAC policy exported successfully.");
disp("================================");

disp("Archived policy: " + string(policyName));
disp("Saved to: " + string(saveFolder));

disp("Active policy updated in main folder.");

disp("================================");
disp("Verify the controller in simulation");
disp("before operating the real system.");
disp("================================");

clear cleanupObj

rmdir(tempFolder, 's');

end
