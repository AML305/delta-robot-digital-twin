function Result = AI_TRAIN_CYCLE_TCN(Dataset)
% Train a candidate TCN on cumulative completed-cycle data.

rng(42,'twister');
nFeatures = numel(Dataset.featureNames);

layers = [ ...
    sequenceInputLayer(nFeatures,'Normalization','zscore','Name','input')
    convolution1dLayer(3,64,'Padding','causal','DilationFactor',1,'Name','conv_d1')
    layerNormalizationLayer('Name','ln1')
    reluLayer('Name','relu1')
    dropoutLayer(0.10,'Name','drop1')
    convolution1dLayer(3,64,'Padding','causal','DilationFactor',2,'Name','conv_d2')
    layerNormalizationLayer('Name','ln2')
    reluLayer('Name','relu2')
    dropoutLayer(0.10,'Name','drop2')
    convolution1dLayer(3,64,'Padding','causal','DilationFactor',4,'Name','conv_d4')
    layerNormalizationLayer('Name','ln3')
    reluLayer('Name','relu3')
    globalAveragePooling1dLayer('Name','gap')
    fullyConnectedLayer(32,'Name','fc1')
    reluLayer('Name','relu4')
    fullyConnectedLayer(3,'Name','xyz_error')
    regressionLayer('Name','regression')];

miniBatch = min(64,max(8,floor(numel(Dataset.XTrain)/10)));
valFreq = max(1,floor(numel(Dataset.XTrain)/miniBatch));

options = trainingOptions('adam', ...
    'MaxEpochs',80, ...
    'MiniBatchSize',miniBatch, ...
    'InitialLearnRate',1e-3, ...
    'GradientThreshold',5, ...
    'Shuffle','every-epoch', ...
    'ValidationData',{Dataset.XVal,Dataset.YVal}, ...
    'ValidationFrequency',valFreq, ...
    'Verbose',false, ...
    'Plots','none');

[net,info] = trainNetwork(Dataset.XTrain,Dataset.YTrain,layers,options);

predVal = double(predict(net,Dataset.XVal,'MiniBatchSize',miniBatch));
predTest = double(predict(net,Dataset.XTest,'MiniBatchSize',miniBatch));

Result = struct();
Result.net = net;
Result.info = info;
Result.predVal = predVal;
Result.predTest = predTest;
Result.val = metrics(Dataset.YVal,predVal);
Result.test = metrics(Dataset.YTest,predTest);
Result.createdAt = datetime('now');

end

function M = metrics(Y,P)
R = Y-P;
M.rmse = sqrt(mean(R.^2,1));
M.mae = mean(abs(R),1);
M.r2 = NaN(1,3);
for k=1:3
    den=sum((Y(:,k)-mean(Y(:,k))).^2);
    if den>0
        M.r2(k)=1-sum(R(:,k).^2)/den;
    end
end
M.meanRawNorm = mean(vecnorm(Y,2,2));
M.meanResidualNorm = mean(vecnorm(R,2,2));
M.improvementPct = 100*(M.meanRawNorm-M.meanResidualNorm)/M.meanRawNorm;
end
