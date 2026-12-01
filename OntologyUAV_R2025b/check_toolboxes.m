function check_toolboxes
% Check MATLAB release and relevant products.
fprintf('\n=== MATLAB Environment ===\n');
disp(version);
v = ver;
names = string({v.Name});
targets = ["UAV Toolbox","Simulink","Simulink 3D Animation", ...
    "Reinforcement Learning Toolbox","Deep Learning Toolbox", ...
    "Navigation Toolbox","Sensor Fusion and Tracking Toolbox", ...
    "Computer Vision Toolbox","Lidar Toolbox","Robotics System Toolbox", ...
    "Aerospace Toolbox","Aerospace Blockset","Parallel Computing Toolbox"];

fprintf('\n=== Toolbox Availability ===\n');
for k = 1:numel(targets)
    fprintf('%-42s : %s\n', targets(k), string(any(contains(names,targets(k),'IgnoreCase',true))));
end
fprintf('\nBase MATLAB simulation does not require all listed products.\n');
fprintf('Landing policy training (ontology-structured PPO): Deep Learning Toolbox;\n');
fprintf('  Parallel Computing Toolbox speeds up episode collection.\n');
fprintf('PPO skill training: Reinforcement Learning Toolbox + Deep Learning Toolbox.\n');
fprintf('R-GAT training: Deep Learning Toolbox.\n');
fprintf('UAV Scenario visualization: UAV Toolbox.\n');
fprintf('Photorealistic Unreal co-simulation: Simulink + UAV Toolbox + Simulink 3D Animation.\n');
end
