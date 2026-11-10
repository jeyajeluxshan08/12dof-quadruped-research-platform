%%Preliminary Quadruped Gait Study (reconstructed)
% Reconstructed from the MATLAB code visible in the supplied screenshot.
% This is a simplified, SCALE-MODEL 2-link kinematic study, NOT a model
% of the complete physical robot or a dynamic/stability validation.
%
% No Robotics System Toolbox is required.
% Outputs:
%   - Figure 1: animated side-view trot-like gait (4 cycles)
%   - Figure 2: nominal foot trajectory (swing and stance)
%   - Figure 3: model hip and knee angles over one cycle
%   - MATLAB_foot_trajectory.png and MATLAB_joint_angles.png
%
% IMPORTANT: These dimensions are the ORIGINAL MATLAB STUDY scale.
% Your actual robot uses approximately 0.14 m upper and lower links.
% Do NOT change a1/a2 to 0.14 without also revising body height,
% step length and trajectory reachability.

clear; clc; close all;

%% Parameters from the supplied screenshot (metres)
a1 = 0.40;                % simplified upper leg length
a2 = 0.40;                % simplified lower leg length
body_length = 0.80;
body_width  = 0.40;       % leg separation (Y); inferred from +/-0.20
body_height = 0.60;
step_length = 0.30;
swing_control_height = 0.15;
num_steps = 50;          % samples per swing/stance phase
num_cycles = 4;
show_animation = true;
save_figures = true;

% Joint origin positions in world coordinates: [X, Y, Z]
% Order: front-right, front-left, back-right, back-left
base_rel = [ body_length/2, -body_width/2, body_height; ...
             body_length/2,  body_width/2, body_height; ...
            -body_length/2, -body_width/2, body_height; ...
            -body_length/2,  body_width/2, body_height ];
leg_names = {'Front Right','Front Left','Back Right','Back Left'};

%% Construct foot path (cubic Bezier swing, linear stance)
t = linspace(0,1,num_steps)';
foot_phase = cell(4,2); % (leg, 1=swing / 2=stance)

for i = 1:4
    base = base_rel(i,:);
    P0 = [base(1) - step_length/2, base(2), 0];
    P3 = [base(1) + step_length/2, base(2), 0];
    P1 = P0 + [step_length/4,   0, swing_control_height];
    P2 = P0 + [3*step_length/4, 0, swing_control_height];

    foot_phase{i,1} = ((1-t).^3)*P0 + ...
        (3*((1-t).^2).*t)*P1 + ...
        (3*(1-t).*(t.^2))*P2 + (t.^3)*P3;

    % Foot travels backward with respect to the body during stance.
    foot_phase{i,2} = [linspace(P3(1),P0(1),num_steps)', ...
                       repmat(base(2),num_steps,1), ...
                       zeros(num_steps,1)];
end

%% Build a complete nominal cycle and solve planar inverse kinematics
n_per_cycle = 2*num_steps;
foot_cycle   = cell(4,1);
knee_cycle   = cell(4,1);
hip_angle    = zeros(n_per_cycle,4); % rad, mathematical hip-pitch angle
knee_angle   = zeros(n_per_cycle,4); % rad, equivalent knee-joint angle

for i = 1:4
    % Diagonal pair: FR and BL swing first, FL and BR stance first.
    if (i == 1 || i == 4)
        foot_cycle{i} = [foot_phase{i,1}; foot_phase{i,2}];
    else
        foot_cycle{i} = [foot_phase{i,2}; foot_phase{i,1}];
    end

    base = base_rel(i,:);
    knee_cycle{i} = zeros(n_per_cycle,3);
    for k = 1:n_per_cycle
        foot = foot_cycle{i}(k,:);
        dx = foot(1) - base(1);
        dz = foot(3) - base(3);
        d = hypot(dx,dz);
        if d > a1+a2+1e-10 || d < abs(a1-a2)-1e-10
            error('Foot trajectory unreachable: leg %d, sample %d, distance %.4f m.',i,k,d);
        end

        c2 = (dx*dx+dz*dz-a1*a1-a2*a2)/(2*a1*a2);
        c2 = max(-1,min(1,c2)); % only protect against floating rounding
        q2 = acos(c2);          % chosen elbow configuration
        q1 = atan2(dz,dx)-atan2(a2*sin(q2),a1+a2*cos(q2));

        hip_angle(k,i)  = q1;
        knee_angle(k,i) = q2;
        knee_cycle{i}(k,:) = base + [a1*cos(q1),0,a1*sin(q1)];
    end
end

%% Figure 1: side-view animation (not full-body dynamics)
if show_animation
    fig1 = figure('Color','w','Name','Simplified quadruped gait animation');
    for frame = 1:(num_cycles*n_per_cycle)
        k = mod(frame-1,n_per_cycle)+1;
        clf(fig1);
        hold on; grid on; axis equal;
        % ground
        plot3([-1.5,1.5],[0,0],[0,0],'-','Color',[0.55 0.55 0.55], 'LineWidth',2);
        % body centerline at hip level (stylized, not actual body CAD)
        plot3([-body_length/2,body_length/2],[0,0], ...
              [body_height,body_height],'k-','LineWidth',5);
        for i=1:4
            base=base_rel(i,:);
            knee=knee_cycle{i}(k,:);
            foot=foot_cycle{i}(k,:);
            if mod(i,2)==0
                leg_color=[0.45,0.13,0.13];
            else
                leg_color=[0.85,0.15,0.15];
            end
            plot3([base(1),knee(1),foot(1)], ...
                  [base(2),knee(2),foot(2)], ...
                  [base(3),knee(3),foot(3)],'-o', ...
                  'Color',leg_color,'LineWidth',3,'MarkerFaceColor',leg_color);
        end
        xlabel('X (forward), m'); ylabel('Y (lateral), m'); zlabel('Z (height), m');
        title(sprintf('Simplified 2-link quadruped gait: cycle %d / %d', ...
              ceil(frame/n_per_cycle),num_cycles));
        xlim([-1.1,1.1]); ylim([-0.5,0.5]); zlim([-0.1,0.8]);
        view(0,0); % side view along Y axis
        drawnow;
        pause(0.01);
    end
end

%% Figure 2: nominal foot trajectory, relative to the front-right hip
fig2 = figure('Color','w','Name','Model foot trajectory');
swing_path = foot_phase{1,1};
stance_path= foot_phase{1,2};
x_hip = base_rel(1,1);
plot(swing_path(:,1)-x_hip,swing_path(:,3),'LineWidth',2);
hold on;
plot(stance_path(:,1)-x_hip,stance_path(:,3),'--','LineWidth',2);
grid on; axis equal;
xlabel('Foot X relative to hip (m)');
ylabel('Foot height above nominal ground (m)');
title('Preliminary gait: cubic Bezier swing and linear stance');
legend('Swing','Stance','Location','best');

%% Figure 3: nominal equivalent hip/knee joint-angle trajectories
fig3 = figure('Color','w','Name','Model joint-angle profiles');
cycle_pct=100*(0:n_per_cycle-1)/(n_per_cycle-1);
plot(cycle_pct,hip_angle(:,1)*180/pi,'LineWidth',2);
hold on;
plot(cycle_pct,knee_angle(:,1)*180/pi,'LineWidth',2);
grid on;
xlabel('Nominal gait cycle (%)');
ylabel('Mathematical joint angle (degrees)');
title('Front-right leg: 2-link IK joint-angle profiles');
legend('Hip pitch angle','Equivalent knee angle','Location','best');

if save_figures
    saveas(fig2,'MATLAB_foot_trajectory.png');
    saveas(fig3,'MATLAB_joint_angles.png');
end

% The cubic Bezier peak height with P1_z=P2_z=h, P0_z=P3_z=0 is 0.75*h.
fprintf('Model link lengths: %.3f m and %.3f m\n',a1,a2);
fprintf('Model step length: %.3f m\n',step_length);
fprintf('Model maximum swing height: %.4f m (not the 0.15 m control-point height)\n', ...
        max(foot_phase{1,1}(:,3)));
fprintf('Generated figures: MATLAB_foot_trajectory.png and MATLAB_joint_angles.png\n');
fprintf('NOTE: Kinematic visualization only; no dynamics, contact validation, or physical walking data.\n');
