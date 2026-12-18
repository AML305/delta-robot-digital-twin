function helix_initialize(mdl)
% InitFcn entry point: the saved SLX retains its own timeseries and smiData.
folder=fileparts(get_param(mdl,'FileName'));
addpath(folder);
data=load(fullfile(folder,'helix_inputs.mat'),'H');
H=data.H;
mw=get_param(mdl,'ModelWorkspace');
mw.DataSource='Model File';
assignin(mw,'smiData',H.smiData);
for k=1:3
    assignin(mw,sprintf('q%d_helix',k),timeseries(H.inputJoint_rad(:,k),H.time_s));
end
assignin(mw,'ee_reference',timeseries(H.referenceWorld_mm,H.time_s));
end
