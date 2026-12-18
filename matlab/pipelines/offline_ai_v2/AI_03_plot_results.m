function AI_03_plot_results(Dataset,Results)
% AI_03_plot_results - create thesis/report-ready figures from held-out TEST data.

if nargin < 1 || isempty(Dataset)
    S=load('AI_Sequence_Dataset.mat','Dataset'); Dataset=S.Dataset;
end
if nargin < 2 || isempty(Results)
    S=load('AI_Training_Results.mat','Results'); Results=S.Results;
end

outDir='AI_RESULTS';
if ~exist(outDir,'dir'), mkdir(outDir); end

Y=Dataset.YTest;
t=Dataset.TargetTimeTest;
P=Results.championPredTest;
R=Y-P;

% Figure 1: actual future error vs AI prediction
f=figure('Name','AI predicted vs measured Cartesian error','Color','w');
tl=tiledlayout(3,1,'TileSpacing','compact','Padding','compact');
labels={'e_x (mm)','e_y (mm)','e_z (mm)'};
for k=1:3
    nexttile;
    plot(t,Y(:,k),'LineWidth',1.1); hold on;
    plot(t,P(:,k),'--','LineWidth',1.1);
    grid on; ylabel(labels{k});
    if k==1, legend('Measured','AI predicted','Location','best'); end
end
xlabel(tl,'MCU synchronized time (s)');
title(tl,sprintf('Test set: measured vs %s prediction',Results.champion));
exportgraphics(f,fullfile(outDir,'01_AI_predicted_vs_measured.png'),'Resolution',180);

% Figure 2: raw error norm vs residual after AI compensation
f=figure('Name','AI compensation residual','Color','w');
rawNorm=vecnorm(Y,2,2);
resNorm=vecnorm(R,2,2);
plot(t,rawNorm,'LineWidth',1.1); hold on;
plot(t,resNorm,'LineWidth',1.1);
grid on; xlabel('MCU synchronized time (s)'); ylabel('Cartesian error norm (mm)');
legend('No compensation','Predicted residual after AI compensation','Location','best');
title(sprintf('%s compensation - held-out test Moves',Results.champion));
exportgraphics(f,fullfile(outDir,'02_AI_residual_norm.png'),'Resolution',180);

% Figure 3: mean residual comparison
names={'No compensation'};
vals=mean(rawNorm);
if Results.LUT.available
    names{end+1}='Per-step LUT';
    vals(end+1)=Results.LUT.test.meanResidualNorm;
end
if Results.Ensemble.available
    names{end+1}='Gradient Boosting';
    vals(end+1)=Results.Ensemble.test.meanResidualNorm;
end
if Results.TCN.available
    names{end+1}='TCN';
    vals(end+1)=Results.TCN.test.meanResidualNorm;
end
f=figure('Name','Model comparison','Color','w');
bar(categorical(names),vals); grid on;
ylabel('Mean Cartesian residual norm (mm)');
title('Held-out test Moves: compensation comparison');
exportgraphics(f,fullfile(outDir,'03_model_comparison.png'),'Resolution',180);

% Figure 4: predicted vs measured scatter
f=figure('Name','Prediction scatter','Color','w');
tl=tiledlayout(1,3,'TileSpacing','compact','Padding','compact');
axesChars='xyz';
for k=1:3
    nexttile;
    scatter(Y(:,k),P(:,k),14,'filled'); hold on;
    lo=min([Y(:,k);P(:,k)]); hi=max([Y(:,k);P(:,k)]);
    plot([lo hi],[lo hi],'k--'); grid on; axis equal;
    xlabel(sprintf('Measured e_%s (mm)',axesChars(k)));
    ylabel(sprintf('Predicted e_%s (mm)',axesChars(k)));
end
title(tl,sprintf('%s prediction on held-out test Moves',Results.champion));
exportgraphics(f,fullfile(outDir,'04_prediction_scatter.png'),'Resolution',180);

fprintf('\nPlots saved in folder: %s\n',fullfile(pwd,outDir));
end
