function AI_00_plot_stream_errors(AI_Stream_Log)
% Live-run postprocessing plots before AI training.
if nargin<1
    AI_Stream_Log=evalin('base','AI_Stream_Log');
end
A=double(AI_Stream_Log); sz=size(A);
if ndims(A)==3 && sz(1)==1 && sz(2)==47
    A=reshape(permute(A,[3 2 1]),sz(3),47);
elseif size(A,2)~=47 && size(A,1)==47
    A=A.';
end
assert(size(A,2)==47,'Expected 47 AI stream columns.');
A=A(all(isfinite(A(:,1:21)),2),:);
t=A(:,1);

figure('Name','Robot Delta synchronized tracking error','Color','w');
tl=tiledlayout(3,1,'TileSpacing','compact','Padding','compact');
nexttile; plot(t,A(:,14:16),'LineWidth',1); grid on; ylabel('e_q (rad)'); legend('q1','q2','q3');
nexttile; plot(t,A(:,17:19),'LineWidth',1); grid on; ylabel('e_{xyz} (mm)'); legend('x','y','z');
nexttile; plot(t,A(:,21),'LineWidth',1); grid on; ylabel('||e_{xyz}|| (mm)'); xlabel('MCU synchronized time (s)');
title(tl,'Measured synchronized tracking errors');
end
