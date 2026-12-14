function p = acc_parameters
% Yu et al. DOI 10.1109/TTE.2023.3340670, Tables I-II and equation (13).
p.mass=1200; p.gravity=9.81; p.drag=0.34; p.roll=0.01;
p.driveMax=3500; p.regenMin=-3500; p.frictionMin=-4300;
p.batteryFit=[6.31e-5 1.046 115.2]; % battery energy / distance (J/m)
p.ds=3; p.gapMin=1; p.gapMax=8; p.gap0=3; p.vMin=0.1;
% Course route and tuning. SI units except kinetic energy (kJ) and MPC force (kN).
p.vLimit=18; p.length=1200; p.horizon=40;
p.wE=0.0008; p.wTime=3; p.wGapStage=1; p.wGap=30;
p.energyWeights=[0.05 1]; % tracking-priority, energy-priority
end
