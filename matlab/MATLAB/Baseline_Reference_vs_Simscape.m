DT_Baseline.q1.MAX  = rad2deg(MAX1);
DT_Baseline.q2.MAX  = rad2deg(MAX2);
DT_Baseline.q3.MAX  = rad2deg(MAX3);

DT_Baseline.q1.MAE  = rad2deg(MAE1);
DT_Baseline.q2.MAE  = rad2deg(MAE2);
DT_Baseline.q3.MAE  = rad2deg(MAE3);

DT_Baseline.q1.RMSE = rad2deg(RMSE1);
DT_Baseline.q2.RMSE = rad2deg(RMSE2);
DT_Baseline.q3.RMSE = rad2deg(RMSE3);

DT_Baseline.T  = q1_ref.Time(end);
DT_Baseline.Ts = mean(diff(q1_ref.Time));

save('DT_Baseline_Reference_Simscape.mat', ...
     'DT_Baseline');