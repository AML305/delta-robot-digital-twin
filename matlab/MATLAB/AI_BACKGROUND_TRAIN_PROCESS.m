function AI_BACKGROUND_TRAIN_PROCESS()
% Separate MATLAB process. Does not touch the running Simulink process.

cfg = AI_CONTINUOUS_CONFIG();

if ~exist(cfg.modelDir,'dir'), mkdir(cfg.modelDir); end
if ~exist(cfg.resultDir,'dir'), mkdir(cfg.resultDir); end

lockFile = fullfile(cfg.modelDir,'AI_TRAINING.lock');
statusFile = fullfile(cfg.modelDir,'AI_BACKGROUND_STATUS.mat');

if isfile(lockFile)
    return;
end

fid=fopen(lockFile,'w');
if fid<0
    error('Cannot create training lock.');
end
fprintf(fid,'%s\n',char(datetime('now')));
fclose(fid);
cleanupObj=onCleanup(@()releaseLock(lockFile)); %#ok<NASGU>

Status=struct();
Status.timestamp=char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
Status.state='RUNNING';
save(statusFile,'Status');

Dataset=AI_BUILD_CYCLE_DATASET();
Result=AI_TRAIN_CYCLE_TCN(Dataset);

activeFile=fullfile(cfg.projectDir,'AI_Error_Model.mat');
pending=false;
activeVal=NaN;
activeTest=NaN;

if isfile(activeFile)
    try
        V=AI_EVALUATE_ACTIVE_MODEL(activeFile,Dataset,'val');
        T=AI_EVALUATE_ACTIVE_MODEL(activeFile,Dataset,'test');
        activeVal=V.meanResidualNorm;
        activeTest=T.meanResidualNorm;

        betterVal = Result.val.meanResidualNorm < activeVal;
        degradationPct = 100*(Result.test.meanResidualNorm-activeTest)/activeTest;
        acceptableTest = degradationPct <= cfg.maxAllowedTestDegradationPct;

        if cfg.requireValidationImprovement
            pending = betterVal && acceptableTest;
        else
            pending = acceptableTest;
        end
    catch ME
        warning('Active model comparison unavailable: %s',ME.message);
        % Never auto-promote if compatibility cannot be established.
        pending=false;
    end
else
    pending=true;
end

AI_Error_Model=struct();
AI_Error_Model.modelType='TCN';
AI_Error_Model.model=Result.net;
AI_Error_Model.featureNames=Dataset.featureNames;
AI_Error_Model.windowLen=Dataset.windowLen;
AI_Error_Model.horizonLen=Dataset.horizonLen;
AI_Error_Model.medianDt=Dataset.medianDt;
AI_Error_Model.errorConvention='e_xyz = xyz_cmd - xyz_actual';
AI_Error_Model.compensationSign='xyz_corrected = xyz_desired + predicted_error';
AI_Error_Model.physicalEnable=false;
AI_Error_Model.trainingCycleCount=Dataset.cycleCount;
AI_Error_Model.trainingWindowCount=Dataset.windowCount;
AI_Error_Model.createdAt=Result.createdAt;

stamp=char(datetime('now','Format','yyyyMMdd_HHmmss'));
runDir=fullfile(cfg.resultDir,['Train_' stamp]);
mkdir(runDir);

candidateFile=fullfile(cfg.modelDir,['AI_Error_Model_CANDIDATE_' stamp '.mat']);
save(candidateFile,'AI_Error_Model','Result','Dataset','-v7.3');

if pending
    pendingFile=fullfile(cfg.projectDir,'AI_Error_Model_PENDING.mat');
    save(pendingFile,'AI_Error_Model','-v7.3');
end

% ---------------- Plots ----------------
try
    makePlots(runDir,Dataset,Result,activeVal,activeTest);
catch ME
    warning('Plot generation failed: %s',ME.message);
end

% ---------------- Text report ----------------
reportFile=fullfile(runDir,'TRAINING_REPORT.txt');
fid=fopen(reportFile,'w');
fprintf(fid,'ROBOT DELTA CONTINUOUS CYCLE TCN TRAINING\n');
fprintf(fid,'Cycles: %d\n',Dataset.cycleCount);
fprintf(fid,'Windows: %d\n',Dataset.windowCount);
fprintf(fid,'Sample dt: %.6f s\n',Dataset.medianDt);
fprintf(fid,'Window: %d samples\n',Dataset.windowLen);
fprintf(fid,'Horizon: %d samples\n',Dataset.horizonLen);
fprintf(fid,'Candidate validation residual: %.6f mm\n',Result.val.meanResidualNorm);
fprintf(fid,'Candidate test residual: %.6f mm\n',Result.test.meanResidualNorm);
fprintf(fid,'Candidate test improvement: %.2f %%\n',Result.test.improvementPct);
fprintf(fid,'Candidate RMSE xyz: %.6f %.6f %.6f mm\n',Result.test.rmse);
fprintf(fid,'Candidate R2 xyz: %.6f %.6f %.6f\n',Result.test.r2);
fprintf(fid,'Active validation residual: %.6f mm\n',activeVal);
fprintf(fid,'Active test residual: %.6f mm\n',activeTest);
fprintf(fid,'Pending promotion: %d\n',pending);
fprintf(fid,'Physical correction: OFF\n');
fclose(fid);

Status.timestamp=char(datetime('now','Format','yyyy-MM-dd HH:mm:ss'));
Status.state='COMPLETE';
Status.cycles=Dataset.cycleCount;
Status.windows=Dataset.windowCount;
Status.candidateValResidual=Result.val.meanResidualNorm;
Status.candidateTestResidual=Result.test.meanResidualNorm;
Status.pendingPromotion=logical(pending);
Status.resultDir=runDir;
save(statusFile,'Status');

end

function releaseLock(lockFile)
if isfile(lockFile)
    delete(lockFile);
end
end

function makePlots(runDir,D,R,activeVal,activeTest)
% Training history
if isfield(R.info,'TrainingLoss')
    f=figure('Visible','off','Name','Training history');
    plot(R.info.TrainingLoss,'LineWidth',1.2); hold on;
    if isfield(R.info,'ValidationLoss')
        plot(R.info.ValidationLoss,'LineWidth',1.2);
        legend('Training loss','Validation loss','Location','best');
    end
    grid on; xlabel('Iteration'); ylabel('Loss');
    title('TCN training history');
    exportgraphics(f,fullfile(runDir,'01_Training_History.png'),'Resolution',180);
    close(f);
end

% Test measured vs predicted
names={'e_x','e_y','e_z'};
f=figure('Visible','off','Name','Test prediction');
tiledlayout(3,1,'TileSpacing','compact');
for k=1:3
    nexttile;
    plot(D.YTest(:,k),'LineWidth',1.0); hold on;
    plot(R.predTest(:,k),'--','LineWidth',1.0);
    grid on; ylabel([names{k} ' (mm)']);
    if k==1
        title('Whole-cycle TEST: measured vs TCN predicted future error');
        legend('Measured','TCN','Location','best');
    end
end
xlabel('Test window');
exportgraphics(f,fullfile(runDir,'02_Test_Measured_vs_TCN.png'),'Resolution',180);
close(f);

raw=mean(vecnorm(D.YTest,2,2));
cand=R.test.meanResidualNorm;

f=figure('Visible','off','Name','Model comparison');
vals=[raw cand];
labels={'No compensation','Candidate TCN'};
if isfinite(activeTest)
    vals=[raw activeTest cand];
    labels={'No compensation','Active TCN','Candidate TCN'};
end
bar(vals); grid on;
set(gca,'XTick',1:numel(labels),'XTickLabel',labels);
ylabel('Mean Cartesian residual norm (mm)');
title('Whole-cycle TEST comparison');
exportgraphics(f,fullfile(runDir,'03_Model_Comparison.png'),'Resolution',180);
close(f);

% Workspace command coverage from last sample of every sequence
xyz=D.XLastAll(:,4:6);
f=figure('Visible','off','Name','Workspace coverage');
scatter3(xyz(:,1),xyz(:,2),xyz(:,3),8,'.');
grid on; xlabel('X cmd (mm)'); ylabel('Y cmd (mm)'); zlabel('Z cmd (mm)');
title('Training-data Cartesian command coverage');
exportgraphics(f,fullfile(runDir,'04_Workspace_Coverage.png'),'Resolution',180);
close(f);

% Command Cartesian speed coverage
v=D.XLastAll(:,10:12);
speed=vecnorm(v,2,2);
f=figure('Visible','off','Name','Speed coverage');
histogram(speed,30); grid on;
xlabel('|v_{cmd}| (mm/s)'); ylabel('Window count');
title('Training-data command speed coverage');
exportgraphics(f,fullfile(runDir,'05_Speed_Coverage.png'),'Resolution',180);
close(f);

end
