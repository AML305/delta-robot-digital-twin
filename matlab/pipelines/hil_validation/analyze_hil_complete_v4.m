%% ROBOT DELTA - HIL ANALYZER V4 (robust overlap)
% Does NOT clear workspace.
% Uses double MCU timestamps (safe here: timestamp_us is ~1e8, far below 2^53).

HIL_DIR = getenv('ROBOTDELTA_HIL_DIR');
if isempty(HIL_DIR), HIL_DIR = fileparts(mfilename('fullpath')); end
rosDTFile = fullfile(HIL_DIR,'ros_dt.csv');
rosJSFile = fullfile(HIL_DIR,'ros_joint.csv');

assert(isfile(rosDTFile), 'Cannot find %s', rosDTFile);
assert(isfile(rosJSFile), 'Cannot find %s', rosJSFile);
assert(exist('HIL_DT_TIMESTAMP_RAW','var') == 1, ...
    'Missing HIL_DT_TIMESTAMP_RAW in MATLAB workspace.');

R = readtable(rosDTFile);
J = readtable(rosJSFile);

tsdata = @(x) double(squeeze(x.Data));
tstime = @(x) double(x.Time(:));

fprintf('\n============================================================\n');
fprintf('ROBOT DELTA - HIL ANALYZER V4\n');
fprintf('============================================================\n');

%% 1) ROS / STM32
rosTs = double(R.timestamp_us(:));
rosTs = rosTs(isfinite(rosTs) & rosTs > 0);
rosTs = rosTs([true; diff(rosTs) ~= 0]);

fprintf('\n[1] ROS / STM32 SOURCE\n');
fprintf('ROS unique frames       = %d\n', numel(rosTs));
fprintf('ROS first timestamp_us  = %.0f\n', rosTs(1));
fprintf('ROS last  timestamp_us  = %.0f\n', rosTs(end));

if numel(rosTs) > 1
    d = diff(rosTs)/1000;
    fprintf('Median MCU dt           = %.3f ms\n', median(d));
    fprintf('Min MCU dt              = %.3f ms\n', min(d));
    fprintf('Max MCU dt              = %.3f ms\n', max(d));
    fprintf('Gaps >20 ms             = %d\n', sum(d > 20));
end

%% 2) ROS bridge consistency
fprintf('\n[2] ROS BRIDGE: JOINTSTATE VS DIGITALTWINSTATE\n');

[commonHeader, iDT, iJS] = intersect( ...
    uint64(R.ros_header_ns), uint64(J.ros_header_ns), 'stable');

fprintf('DT rows                  = %d\n', height(R));
fprintf('JointState rows          = %d\n', height(J));
fprintf('Exact shared ROS headers = %d\n', numel(commonHeader));

if ~isempty(commonHeader)
    dtAng = [R.angle1_rad(iDT), R.angle2_rad(iDT), R.angle3_rad(iDT)];
    jsAng = [J.position1(iJS), J.position2(iJS), J.position3(iJS)];
    E = abs(jsAng - dtAng);
    fprintf('Max |JS-DT| CH1          = %.9g rad\n', max(E(:,1)));
    fprintf('Max |JS-DT| CH2          = %.9g rad\n', max(E(:,2)));
    fprintf('Max |JS-DT| CH3          = %.9g rad\n', max(E(:,3)));
end

%% 3) ROS -> Simulink raw capture
fprintf('\n[3] ROS -> SIMULINK RAW DIGITAL TWIN\n');

simTs = tsdata(HIL_DT_TIMESTAMP_RAW);
simTs = simTs(:);
simTs = simTs(isfinite(simTs) & simTs > 0);
simTs = simTs([true; diff(simTs) ~= 0]);

assert(~isempty(simTs), 'No valid HIL_DT_TIMESTAMP_RAW samples.');

fprintf('Sim unique frames       = %d\n', numel(simTs));
fprintf('Sim first timestamp_us  = %.0f\n', simTs(1));
fprintf('Sim last  timestamp_us  = %.0f\n', simTs(end));

if numel(simTs) > 1
    d = diff(simTs)/1000;
    fprintf('Sim median MCU dt       = %.3f ms\n', median(d));
    fprintf('Sim max MCU dt          = %.3f ms\n', max(d));
    fprintf('Sim gaps >20 ms         = %d\n', sum(d > 20));
end

overlapLo = max(rosTs(1), simTs(1));
overlapHi = min(rosTs(end), simTs(end));
overlap_s = (overlapHi - overlapLo)/1e6;

fprintf('\nOverlap start timestamp = %.0f\n', overlapLo);
fprintf('Overlap end timestamp   = %.0f\n', overlapHi);
fprintf('TRUE common MCU interval= %.3f s\n', overlap_s);

validOverlap = overlapHi > overlapLo && overlap_s >= 5;

if validOverlap
    rosWin = rosTs(rosTs >= overlapLo & rosTs <= overlapHi);
    simWin = simTs(simTs >= overlapLo & simTs <= overlapHi);

    % Exact equality is valid because both come from the same integer MCU timestamp,
    % represented exactly as double at these magnitudes.
    exactPresent = ismember(rosWin, simWin);

    fprintf('ROS frames in overlap   = %d\n', numel(rosWin));
    fprintf('Sim frames in overlap   = %d\n', numel(simWin));
    fprintf('Exact captured frames   = %d\n', sum(exactPresent));
    fprintf('Missing in Simulink     = %d\n', sum(~exactPresent));
    fprintf('Exact capture ratio     = %.2f %%\n', ...
        100*sum(exactPresent)/max(numel(rosWin),1));
else
    fprintf('*** INVALID OVERLAP: repeat synchronized capture ***\n');
end

if exist('HIL_DT_ISNEW','var') == 1
    inew = logical(tsdata(HIL_DT_ISNEW));
    fprintf('ISNEW true samples      = %d\n', nnz(inew));
end

%% 4) Actual <-> command mapping
fprintf('\n[4] RAW ACTUAL <-> COMMAND MAPPING\n');

if exist('HIL_DT_ACTUAL_CH_RAW','var') == 1 && ...
   exist('HIL_DT_QCMD_RAW','var') == 1

    A = squeeze(tsdata(HIL_DT_ACTUAL_CH_RAW));
    C = squeeze(tsdata(HIL_DT_QCMD_RAW));

    if size(A,1)==3 && size(A,2)~=3, A=A.'; end
    if size(C,1)==3 && size(C,2)~=3, C=C.'; end

    n = min(size(A,1), size(C,1));
    A = A(1:n,1:3);
    C = C(1:n,1:3);

    Qactual = [-A(:,3), -A(:,1), -A(:,2)];
    Eq = C - Qactual;

    fprintf('Map under test: q=[-CH3 -CH1 -CH2]\n');
    fprintf('Median |qcmd-qactual| = [%.6f %.6f %.6f] rad\n', ...
        median(abs(Eq(:,1))), median(abs(Eq(:,2))), median(abs(Eq(:,3))));
    fprintf('Max    |qcmd-qactual| = [%.6f %.6f %.6f] rad\n', ...
        max(abs(Eq(:,1))), max(abs(Eq(:,2))), max(abs(Eq(:,3))));
else
    fprintf('Skipped: raw actual/command HIL variables missing.\n');
end

%% 5) Unified message synchronization
fprintf('\n[5] DIGITAL TWIN ACTUAL/CMD SYNCHRONIZATION\n');

if exist('DT_tActual','var')==1 && exist('DT_tCmd','var')==1
    ta=tsdata(DT_tActual); ta=ta(:);
    tc=tsdata(DT_tCmd); tc=tc(:);
    n=min(numel(ta),numel(tc));
    fprintf('Max |tActual-tCmd|       = %.12g s\n', max(abs(ta(1:n)-tc(1:n))));
end

if exist('DT_dt_us','var')==1
    du=tsdata(DT_dt_us); du=du(:);
    fprintf('Max |dt_us|              = %.6f us\n', max(abs(du)));
end

if exist('DT_syncValid','var')==1
    sv=logical(tsdata(DT_syncValid));
    fprintf('syncValid true samples   = %d\n', nnz(sv));
end

%% 6) JointState -> Simscape
fprintf('\n[6] JOINTSTATE -> SIMSCAPE\n');

need = {'theta1_real','theta2_real','theta3_real', ...
        'theta1_sim','theta2_sim','theta3_sim'};
missing = {};

for k=1:numel(need)
    if exist(need{k},'var')~=1
        missing{end+1}=need{k}; %#ok<AGROW>
    end
end

if ~isempty(missing)
    fprintf('Skipped. Missing:\n');
    fprintf('  %s\n', missing{:});
else
    realTS={theta1_real,theta2_real,theta3_real};
    simTS ={theta1_sim,theta2_sim,theta3_sim};

    for k=1:3
        tr=tstime(realTS{k}); yr=tsdata(realTS{k}); yr=yr(:);
        ts=tstime(simTS{k});  ys=tsdata(simTS{k});  ys=ys(:);

        gr=isfinite(tr)&isfinite(yr);
        gs=isfinite(ts)&isfinite(ys);
        tr=tr(gr); yr=yr(gr);
        ts=ts(gs); ys=ys(gs);

        [tr,ir]=unique(tr,'stable'); yr=yr(ir);
        [ts,is]=unique(ts,'stable'); ys=ys(is);

        expectedDeg = -yr*180/pi;
        ysAtR = interp1(ts,ys,tr,'linear','extrap');
        e = ysAtR - expectedDeg;

        fprintf('CH%d median |sim-expected| = %.6f deg\n',k,median(abs(e)));
        fprintf('CH%d max    |sim-expected| = %.6f deg\n',k,max(abs(e)));
    end
end

fprintf('\n============================================================\n');
fprintf('SUMMARY\n');
fprintf('============================================================\n');
fprintf('Overlap valid = %d\n', validOverlap);
