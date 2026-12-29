% Trajectory - Design of the piece 
clear all;
clc;
close all;

% Parameters
f  = 20;           
Ts = 1/f;
Tf = 1.5;           
t  = 0:Ts:Tf;
n  = length(t);

% Reference points from the figure 
A = [0, 0];      B = [2, 0];      C = [6.5, 0];    D = [8.5, 0];
E = [10, 1.5];   F = [10, 3.5];   G = [10, 8];     H = [10, 10];
I = [8.5, 11.5]; J = [6.5, 11.5]; K = [2, 11.5];   L = [0, 11.5];
M = [-1.5, 10];  N = [-1.5, 8];   O = [-1.5, 3.5]; P = [-1.5, 1.5];
Q = [0, 0];

R_arc = 2.25;

% We define all the segments 
segments = {
    'line', A,            B,   [];
    'arc',  [4.25, 0],    pi,  0;        % B -> C
    'line', C,            D,   [];
    'line', D,            E,   [];
    'line', E,            F,   [];
    'arc',  [10, 5.75],  -pi/2, -3*pi/2; % F -> G
    'line', G,            H,   [];
    'line', H,            I,   [];
    'line', I,            J,   [];
    'arc',  [4.25, 11.5], 0,  -pi;       % J -> K
    'line', K,            L,   [];
    'line', L,            M,   [];
    'line', M,            N,   [];
    'arc',  [-1.5, 5.75], pi/2, -pi/2;   % N -> O
    'line', O,            P,   [];
    'line', P,            Q,   [];
    };

% Calculation of the trajectories using the 5 degree polynomial
X  = []; Y  = [];
Xd = []; Yd = [];

for k = 1:size(segments, 1)
    seg_type = segments{k,1};
    X_seg  = zeros(1, n); Y_seg  = zeros(1, n);
    Xd_seg = zeros(1, n); Yd_seg = zeros(1, n);

    for i = 1:n
        tau = t(i)/Tf;
        s   = 10*tau^3 - 15*tau^4 + 6*tau^5;
        ds  = (30*tau^2 - 60*tau^3 + 30*tau^4) / Tf;

        if strcmp(seg_type, 'line')
            P1 = segments{k,2};
            P2 = segments{k,3};
            X_seg(i)  = P1(1) + (P2(1) - P1(1))*s;
            Y_seg(i)  = P1(2) + (P2(2) - P1(2))*s;
            Xd_seg(i) = (P2(1) - P1(1))*ds;
            Yd_seg(i) = (P2(2) - P1(2))*ds;
        else
            Cc    = segments{k,2};
            phi_s = segments{k,3};
            phi_e = segments{k,4};
            phi   = phi_s + (phi_e - phi_s)*s;
            phid  = (phi_e - phi_s)*ds;

            X_seg(i)  = Cc(1) + R_arc*cos(phi);
            Y_seg(i)  = Cc(2) + R_arc*sin(phi);
            Xd_seg(i) = -R_arc*sin(phi)*phid;
            Yd_seg(i) =  R_arc*cos(phi)*phid;
        end
    end

    X  = [X,  X_seg];
    Y  = [Y,  Y_seg];
    Xd = [Xd, Xd_seg];
    Yd = [Yd, Yd_seg];
end

t_total = (0:length(X)-1) * Ts;
V_norm  = sqrt(Xd.^2 + Yd.^2);

% Speed & Position plotting 
figure('Color', 'w', 'Name', 'Speed & Position profiles');

subplot(3,2,1);
plot(t_total, X, 'b-', 'LineWidth', 1.5);
grid on; ylabel('X (cm)');
title('Position X(t)');

subplot(3,2,2);
plot(t_total, Xd, 'r-', 'LineWidth', 1.5);
grid on; ylabel('dX/dt (cm/s)');
title('Speed dX/dt');

subplot(3,2,3);
plot(t_total, Y, 'b-', 'LineWidth', 1.5);
grid on; ylabel('Y (cm)');
title('Position Y(t)');

subplot(3,2,4);
plot(t_total, Yd, 'r-', 'LineWidth', 1.5);
grid on; ylabel('dY/dt (cm/s)');
title('Speed dY/dt');

subplot(3,2,[5 6]);
plot(t_total, V_norm, 'g-', 'LineWidth', 1.5);
grid on; xlabel('Temps (s)'); ylabel('||V|| (cm/s)');
title('Speed Norm of the end effector');

sgtitle('Speed & Position profiles');

% Plotting 
figure('Color', 'w', 'Name', 'Animation 2D End-Effector');
h_line = plot(NaN, NaN, 'b-', 'LineWidth', 2); hold on;
h_ee   = plot(NaN, NaN, 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 9);

grid on;
axis equal;
xlim([-3 12]);
ylim([-1.5 13]);
xlabel('X (cm)');
ylabel('Y (cm)');
title('3D-printing trajectory');

for i = 1:length(X)
    set(h_line, 'XData', X(1:i), 'YData', Y(1:i)); 
    set(h_ee,   'XData', X(i),   'YData', Y(i));   % Actual end-effector position
    drawnow;
    pause(0.01);
end

%% ==================== 6-AXIS INVERSE KINEMATICS (IKP) ====================
% Robot geometric parameters (matching your kinematic schema, in cm)
r1 = 45;    % Base height
d3 = 25;    % Shoulder-to-elbow link length (L1)
r4 = 55;    % Elbow-to-wrist link length (L2)
r7 = 55;    % Wrist-to-end-effector length (tool offset)

% Place the 2D part contour comfortably inside the reachable workspace
x_off = 40;     % cm along base X
y_off = -5;     % cm along base Y
z_ee  = 10;     % cm constant printing height (Z)

N = length(X);
q = zeros(6, N);    % Joint positions [rad]

for i = 1:N
    % 1. End-effector target position in base frame
    px = X(i) + x_off;
    py = Y(i) + y_off;
    pz = z_ee;

    % 2. Spherical wrist center (for a vertical downward tool: z_ee = [0; 0; -1])
    wx = px;
    wy = py;
    wz = pz + r7;

    % 3. Position IKP (theta_1, theta_2, theta_3)
    q1 = atan2(wy, wx);

    r  = sqrt(wx^2 + wy^2);
    dz = wz - r1;
    D  = (r^2 + dz^2 - d3^2 - r4^2) / (2 * d3 * r4);
    D  = max(min(D, 1), -1);            % Clamp for numerical safety

    % Elbow-up solution (use +sqrt for elbow-down)
    q3 = atan2(-sqrt(1 - D^2), D);
    q2 = atan2(dz, r) - atan2(r4 * sin(q3), d3 + r4 * cos(q3));

    % 4. Orientation IKP (theta_4, theta_5, theta_6)
    % Keeps the tool pointing straight down: R06 = diag(1, -1, -1)
    q4 = 0;
    q5 = -(pi/2) - (q2 + q3);
    q6 = -q1;

    q(:, i) = [q1; q2; q3; q4; q5; q6];
end

% Unwrap angles to avoid +/- 180 deg jumps and convert to degrees
q_deg  = rad2deg(unwrap(q, [], 2));

% Compute joint velocities [deg/s]
qd_deg = zeros(size(q_deg));
for j = 1:6
    qd_deg(j, :) = gradient(q_deg(j, :), Ts);
end

%% ==================== PAGE 1: 2D TRACE ====================
fig_2d = figure('Color', 'w', 'Name', '2D End-Effector Trace', 'Units', 'normalized', 'Position', [0.1 0.1 0.7 0.7]);
plot(X, Y, 'b-', 'LineWidth', 2); hold on;
plot(X(1), Y(1), 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 8, 'DisplayName', 'Start (A / Q)');
plot(X, Y, 'r.', 'MarkerSize', 4, 'DisplayName', 'Sampled points');
grid on;
axis equal;
xlim([-3 12]);
ylim([-1.5 13]);
xlabel('X (cm)');
ylabel('Y (cm)');
title('2D End-Effector Trajectory Trace');
legend('Trajectory', 'Start (A / Q)', 'Sampled points', 'Location', 'best');

%% ==================== PAGE 2: JOINT POSITIONS ====================
fig_pos = figure('Color', 'w', 'Name', 'Joint Positions', 'Units', 'normalized', 'Position', [0.1 0.1 0.8 0.8]);
joint_labels = {'\theta_1', '\theta_2', '\theta_3', '\theta_4', '\theta_5', '\theta_6'};

for j = 1:6
    subplot(3, 2, j);
    plot(t_total, q_deg(j, :), 'b-', 'LineWidth', 1.4);
    grid on;
    ylabel([joint_labels{j}, ' (deg)']);
    title(['Joint ', num2str(j), ' Position ', joint_labels{j}, '(t)']);
    if j >= 5
        xlabel('Time (s)');
    end
end
sgtitle('Joint Positions for each joint', 'FontWeight', 'bold');

%% ==================== PAGE 3: JOINT VELOCITIES ====================
fig_vel = figure('Color', 'w', 'Name', 'Joint Velocities', 'Units', 'normalized', 'Position', [0.15 0.1 0.8 0.8]);

for j = 1:6
    subplot(3, 2, j);
    plot(t_total, qd_deg(j, :), 'r-', 'LineWidth', 1.4);
    grid on;
    ylabel(['d', joint_labels{j}, '/dt (deg/s)']);
    title(['Joint ', num2str(j), ' Velocity d', joint_labels{j}, '/dt']);
    if j >= 5
        xlabel('Time (s)');
    end
end
sgtitle('Joint Velocities for each joint ', 'FontWeight', 'bold');

