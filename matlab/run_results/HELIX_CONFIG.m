function cfg=HELIX_CONFIG()
% Geometric platform center; robot/task XYZ in millimetres and seconds.
cfg.radius_mm=25;
cfg.turns=3;
cfg.pitch_mm=20;
cfg.start_z_mm=-290;
cfg.approach_s=2;
cfg.helix_s=12;
cfg.settle_s=1;
cfg.dt_s=0.005;
end
