function M = AI_EVALUATE_ACTIVE_MODEL(modelFile,Dataset,splitName)
S = load(modelFile,'AI_Error_Model');
A = S.AI_Error_Model;

assert(strcmpi(A.modelType,'TCN'),'Active model is not TCN.');
assert(A.windowLen==Dataset.windowLen && A.horizonLen==Dataset.horizonLen, ...
    'Active TCN temporal definition differs from current dataset.');
assert(isequal(A.featureNames,Dataset.featureNames), ...
    'Active TCN feature definition differs from current dataset.');

if strcmpi(splitName,'val')
    X=Dataset.XVal; Y=Dataset.YVal;
elseif strcmpi(splitName,'test')
    X=Dataset.XTest; Y=Dataset.YTest;
else
    error('splitName must be val or test.');
end

P=double(predict(A.model,X,'MiniBatchSize',min(64,max(8,floor(numel(X)/10)))));
R=Y-P;
M.meanRawNorm=mean(vecnorm(Y,2,2));
M.meanResidualNorm=mean(vecnorm(R,2,2));
M.improvementPct=100*(M.meanRawNorm-M.meanResidualNorm)/M.meanRawNorm;
M.rmse=sqrt(mean(R.^2,1));
end
