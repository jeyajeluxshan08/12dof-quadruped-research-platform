%%  Preliminary gait study using REAL URDF geometry
% STUDY TYPE: simplified sagittal-plane (X-Z) 2-link inverse kinematics.
% This is NOT a dynamic walking simulation and NOT a full URDF solver.
% The four-bar/linkage-driven physical knee, hip-roll actuation, servo
% encoder-zero offsets, foot-ground friction and body stabilization are
% deliberately NOT modelled. Do not use the angles as direct servo commands.
%
% URDF ZERO-POSE geometry used below (metres, rounded):
%   hip-pitch pivot -> knee pivot:  [-0.03870, -0.12411] in the X-Z plane
%   knee pivot -> foot-tip:        [+0.12810, -0.05170] in the X-Z plane
%   effective link lengths:        0.13000 m and 0.13814 m
%   front/rear hip-pitch X:         +0.095405 / -0.126195 m
%   left/right hip-pitch Y:         approx +/-0.1127 m
%   zero-pose hip-to-ground:        0.17581 m (based on foot-tip origin)
%   zero-pose foot X from hip:     +0.08940 m
%
% The original manuscript's ~140 mm nominal link description is therefore
% NOT identical to the URDF pivot-to-pivot lengths. Confirm against CAD.
%
% NEW ILLUSTRATIVE GAIT CHOICES (not measured on physical robot):
%   step length 0.040 m and peak swing clearance 0.020 m
%   all 4 hip-roll angles fixed at zero, stationary body in visualization
%
% Outputs: (1) 3D side-view walking-pattern visualization;
%          (2) foot path, (3) equivalent joint-angle offsets,
%          (4) theoretical 2-link reachability plot.
% Each plot is saved as a PNG. Base MATLAB only; no toolboxes required.

clear; clc; close all;

%% 1. Geometry derived from the user's URDF (units: metres)
v1 = [-0.03870, -0.12411];   % [X Z] hip-pitch -> knee at URDF zero
v2 = [+0.12810, -0.05170];   % [X Z] knee -> foot tip at URDF zero
L1 = hypot(v1(1),v1(2));
L2 = hypot(v2(1),v2(2));

% Reference angles ensure the nominal URDF zero-pose foot corresponds to
% a 0-degree mathematical offset, NOT an actual STS3215 encoder zero.
alpha_ref = atan2(v1(2),v1(1));
beta_ref  = atan2(v2(2),v2(1));
delta_ref = beta_ref - alpha_ref;

hipX = [+0.095405, +0.095405, -0.126195, -0.126195]; % FR FL BR BL
hipY = [-0.11270, +0.11270, -0.11270, +0.11270];
legNames = {'Front Right','Front Left','Back Right','Back Left'};

neutralFootX = v1(1) + v2(1);   % +0.08940 relative to hip
hipHeight = -(v1(2) + v2(2));  %  0.17581 above ground in zero pose
hipZ = repmat(hipHeight,1,4);

% Rendering is schematic: the main-body STL and other joints are not loaded.
bodyBaseZ = hipHeight - 0.012615;  % approximate URDF base_link height

%% 2. Gait parameters -- selected illustrative values, NOT experiment data
stepLength = 0.040;        % 40 mm; much smaller than previous 300 mm
swingPeak  = 0.020;        % 20 mm actual peak foot clearance
samplesPerPhase = 50;
numberOfCycles = 3;
showAnimation = true;
saveFigures = true;

% The specific cubic Bezier chosen here reaches 3/4 of its CONTROL POINT
% height at mid-swing. Choose control height to get desired actual peak.
swingControlHeight = swingPeak/(0.75);

t = linspace(0,1,samplesPerPhase)';
P0 = [neutralFootX-stepLength/2, 0];  % [relative X, above-ground Z]
P3 = [neutralFootX+stepLength/2, 0];
P1 = P0 + [stepLength/4, swingControlHeight];
P2 = P0 + [3*stepLength/4, swingControlHeight];

% n-by-2 planar paths: [relative foot X, foot height ABOVE ground].
swing = ((1-t).^3)*P0 + (3*((1-t).^2).*t)*P1 + ...
        (3*(1-t).*(t.^2))*P2 + (t.^3)*P3;
stance = [linspace(P3(1),P0(1),samplesPerPhase)', ...
          zeros(samplesPerPhase,1)];

% Two alternating diagonal pairs: FR+BL, FL+BR.
numSamples = 2*samplesPerPhase;
footPlan = zeros(numSamples,2,4);
for leg = 1:4
    if leg == 1 || leg == 4
        footPlan(:,:,leg) = [swing; stance];
    else
        footPlan(:,:,leg) = [stance; swing];
    end
end

%% 3. Solve two-link IK using the URDF reference geometry
hipOffsetDeg = zeros(numSamples,4);
kneeOffsetDeg = zeros(numSamples,4);
kneeWorld = zeros(numSamples,3,4);
footWorld = zeros(numSamples,3,4);
allReach = zeros(numSamples,4);

for leg = 1:4
    for k = 1:numSamples
        footRelX = footPlan(k,1,leg);
        footZ = footPlan(k,2,leg);     % ground is Z=0
        dx = footRelX;
        dz = footZ - hipHeight;        % foot relative to hip
        d = hypot(dx,dz);
        allReach(k,leg) = d;

        if d > L1+L2+1e-9 || d < abs(L1-L2)-1e-9
            error('Unreachable foot target at leg %d sample %d: %.4f m', ...
                  leg,k,d);
        end
        c = (dx^2 + dz^2 - L1^2 - L2^2)/(2*L1*L2);
        c = max(-1,min(1,c));          % floating-point tolerance
        delta = acos(c);               % same knee branch as URDF zero
        alpha = atan2(dz,dx) - atan2(L2*sin(delta),L1+L2*cos(delta));

        hipOffsetDeg(k,leg) = (alpha-alpha_ref)*180/pi;
        kneeOffsetDeg(k,leg) = (delta-delta_ref)*180/pi;

        kneeWorld(k,:,leg) = [hipX(leg)+L1*cos(alpha), hipY(leg), ...
                               hipHeight+L1*sin(alpha)];
        footWorld(k,:,leg) = [hipX(leg)+dx, hipY(leg), footZ];

        % Verify that computed IK reconstructs the target foot position.
        xcheck = L1*cos(alpha)+L2*cos(alpha+delta);
        zcheck = L1*sin(alpha)+L2*sin(alpha+delta);
        if hypot(xcheck-dx,zcheck-dz) > 1e-8
            error('IK verification failure: leg %d sample %d',leg,k);
        end
    end
end

%% 4. Animation: schematic fixed-body leg motion; not physical locomotion
if showAnimation
    fig1 = figure('Color','w','Name','URDF-scale gait visualization');
    for frame = 1:(numberOfCycles*numSamples)
        k = mod(frame-1,numSamples)+1;
        clf(fig1); hold on; grid on; axis equal;
        % Fixed ground level and schematic body frame.
        plot3([-0.30,0.35],[0,0],[0,0],'-', ...
              'Color',[0.5 0.5 0.5],'LineWidth',2);
        plot3([min(hipX),max(hipX)],[0,0], ...
              [bodyBaseZ,bodyBaseZ],'k-','LineWidth',6);
        for leg=1:4
            H=[hipX(leg),hipY(leg),hipHeight];
            K=reshape(kneeWorld(k,:,leg),1,3);
            F=reshape(footWorld(k,:,leg),1,3);
            if leg==1 || leg==4
                c=[0.80 0.18 0.12];
            else
                c=[0.18 0.35 0.75];
            end
            plot3([H(1),K(1),F(1)],[H(2),K(2),F(2)], ...
                  [H(3),K(3),F(3)],'-o','Color',c,'LineWidth',3, ...
                  'MarkerFaceColor',c,'MarkerSize',4);
        end
        xlabel('Forward X (m)'); ylabel('Lateral Y (m)');
        zlabel('Height Z (m)');
        title(sprintf('URDF-scale gait pattern (illustrative) | cycle %d/%d', ...
               ceil(frame/numSamples),numberOfCycles));
        xlim([-0.27,0.32]); ylim([-0.18,0.18]); zlim([-0.02,0.30]);
        view(0,0); drawnow;
        pause(0.01);
    end
end

%% 5. Figure: swing and stance path for one foot
fig2 = figure('Color','w','Name','Gait foot trajectory, URDF scale');
plot(1000*(swing(:,1)-neutralFootX),1000*swing(:,2),'LineWidth',2);
hold on;
plot(1000*(stance(:,1)-neutralFootX),1000*stance(:,2),'--','LineWidth',2);
grid on; axis equal;
xlabel('Fore-aft foot displacement from neutral (mm)');
ylabel('Foot clearance above ground (mm)');
title('Nominal swing / stance trajectory (simplified, URDF-scale)');
legend('Cubic Bezier swing','Linear stance','Location','best');

%% 6. Figure: one leg's equivalent joint-angle offsets
fig3 = figure('Color','w','Name','Equivalent joint offsets, URDF scale');
cyclePercent = 100*(0:numSamples-1)/(numSamples-1);
plot(cyclePercent,hipOffsetDeg(:,1),'LineWidth',2);
hold on;
plot(cyclePercent,kneeOffsetDeg(:,1),'LineWidth',2);
grid on;
xlabel('Nominal simulated gait cycle (%)');
ylabel('Angle offset relative to URDF zero pose (degrees)');
title('Front right: simplified two-link IK angle offsets');
legend('Hip-pitch offset','Equivalent knee-joint offset','Location','best');

%% 7. Figure: ideal two-link reachability bounds
% The annular workspace ignores finite URDF joint limits, linkage-specific
% clearance, collisions and orientation of the real hip-roll joint.
fig4 = figure('Color','w','Name','Idealized planar workspace');
th=linspace(0,2*pi,500);
rmax=L1+L2; rmin=abs(L1-L2);
plot(1000*rmax*cos(th),1000*rmax*sin(th),'k--','LineWidth',1.5);
hold on;
plot(1000*rmin*cos(th),1000*rmin*sin(th),'k:','LineWidth',1.5);
plot(1000*swing(:,1),1000*(swing(:,2)-hipHeight),'LineWidth',2);
plot(1000*stance(:,1),1000*(stance(:,2)-hipHeight),'LineWidth',2);
plot(0,0,'ko','MarkerFaceColor','k');
grid on; axis equal;
xlabel('Foot X relative to hip pitch (mm)');
ylabel('Foot Z relative to hip pitch (mm)');
title('Ideal planar 2-link reachability; joint limits not applied');
legend('Outer reach boundary','Inner reach boundary','Swing path', ...
       'Stance path','Hip pitch','Location','best');

%% 8. Save and summarize
if saveFigures
    saveas(fig2,'TIDAC_actual_foot_trajectory.png');
    saveas(fig3,'TIDAC_actual_joint_angles.png');
    saveas(fig4,'TIDAC_actual_workspace.png');
end
fprintf('\n=== TIDAC 2026 preliminary, URDF-scale gait study ===\n');
fprintf('URDF hip-to-knee effective length: %.2f mm\n',1000*L1);
fprintf('URDF knee-to-foot effective length: %.2f mm\n',1000*L2);
fprintf('Hip pitch reference height: %.2f mm\n',1000*hipHeight);
fprintf('Front/rear hip-pitch spacing: %.2f mm\n',1000*(hipX(1)-hipX(3)));
fprintf('Left/right hip-pitch spacing: %.2f mm\n',1000*(hipY(2)-hipY(1)));
fprintf('ILLUSTRATIVE step length: %.1f mm\n',1000*stepLength);
fprintf('ILLUSTRATIVE peak swing clearance: %.1f mm\n',1000*max(swing(:,2)));
fprintf('IK foot distance range: %.1f - %.1f mm; max reach %.1f mm\n', ...
    1000*min(allReach(:)),1000*max(allReach(:)),1000*rmax);
fprintf('FR hip angle offset min/max: %.1f / %.1f deg\n', ...
    min(hipOffsetDeg(:,1)),max(hipOffsetDeg(:,1)));
fprintf('FR equivalent knee offset min/max: %.1f / %.1f deg\n', ...
    min(kneeOffsetDeg(:,1)),max(kneeOffsetDeg(:,1)));
fprintf('NOTE: NOT physical servo commands, speed, body stability or torque.\n');
fprintf('Figures saved to MATLAB current working directory.\n');
