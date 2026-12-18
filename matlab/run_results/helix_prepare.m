function H=helix_prepare()
% Build a sampled helix and inverse-kinematic joint inputs, offline only.
folder=fileparts(mfilename('fullpath'));
root=fileparts(folder);
project=fullfile(root,'Delta_Robot_matlab+ros2+stm32','Code matlab','RobotDelta_FINAL_20261012_APP_TEACH_RECIPE_V1','RobotDelta_FINAL_20261003');
addpath(fullfile(project,'MATLAB'));
S=load(fullfile(project,'SIMULINK','banDiChuyen_tichhop1_smiData.mat'),'smiData');
H.smiData=S.smiData;
H.cfg=HELIX_CONFIG(); c=H.cfg;
assert(c.radius_mm>0 && c.turns>0 && c.helix_s>0 && c.approach_s>0 && c.dt_s>0);
% Center of the six platform ball-joint attachment points (not the CAD origin
% or the mass center). RT 26/30 belong to physical arm 1.
ids=[26 30 28 36 32 34];
B=vertcat(S.smiData.RigidTransform(ids).translation);
H.centerLocal_mm=mean(B,1);
tangent=(B(2,:)-B(1,:)); tangent=tangent/norm(tangent);
radial=mean(B(1:2,:),1)-H.centerLocal_mm; radial=radial/norm(radial);
normal=cross(radial,tangent); normal=normal/norm(normal);
H.platformToWorld=[tangent;normal;radial];
assert(norm(H.platformToWorld*H.platformToWorld'-eye(3),'fro')<1e-8);
% This CAD assembly has world +Y along robot +Z, and world +Z along robot -Y.
H.taskToWorld=[1 0 0;0 0 1;0 -1 0];
H.worldOrigin_mm=S.smiData.RigidTransform(39).translation;
[hx,hy,hz]=Delta_Forward_Kinematics(0,0,0);
H.homeTask_mm=[hx hy hz];
total=c.approach_s+c.helix_s+c.settle_s;
t=(0:c.dt_s:total)';
xyz=zeros(numel(t),3);
start=[c.radius_mm 0 c.start_z_mm];
phase=zeros(size(t));
for k=1:numel(t)
    if t(k)<c.approach_s
        s=smoothstep(t(k)/c.approach_s);
        xyz(k,:)=H.homeTask_mm+s*(start-H.homeTask_mm);
    else
        u=min(1,(t(k)-c.approach_s)/c.helix_s);
        s=smoothstep(u); phi=2*pi*c.turns*s;
        xyz(k,:)=[c.radius_mm*cos(phi),c.radius_mm*sin(phi),c.start_z_mm-c.pitch_mm*c.turns*s];
        phase(k)=1+(u>=1);
    end
end
q=zeros(size(xyz)); fkError=zeros(size(t));
for k=1:numel(t)
    [q(k,1),q(k,2),q(k,3)]=Delta_Inverse_Kinematics(xyz(k,1),xyz(k,2),xyz(k,3));
    assert(isreal(q(k,:)) && all(isfinite(q(k,:))),'Helix outside IK workspace at %.4f s',t(k));
    [x,y,z]=Delta_Forward_Kinematics(q(k,1),q(k,2),q(k,3));
    fkError(k)=norm([x y z]-xyz(k,:));
end
assert(max(fkError)<1e-6,'IK/FK inconsistency');
assert(all(q(:)>-45 & q(:)<30),'Trajectory exceeds model joint limits');
H.time_s=t; H.referenceTask_mm=xyz;
H.referenceWorld_mm=xyz*H.taskToWorld'+H.worldOrigin_mm;
H.mathJoint_rad=deg2rad(q);
% The existing plant multiplies each input by -1 before the revolute joint.
H.inputJoint_rad=-H.mathJoint_rad;
H.phase=phase;
H.maxIKError_mm=max(fkError);
fprintf('Helix: R %.1f mm, %.1f turns, pitch %.1f mm, %d samples, %.1f s\n',c.radius_mm,c.turns,c.pitch_mm,numel(t),total);
fprintf('IK/FK maximum error %.3g mm; joint range %.3f to %.3f deg\n',max(fkError),min(q(:)),max(q(:)));
end
function s=smoothstep(u)
s=10*u.^3-15*u.^4+6*u.^5;
end
