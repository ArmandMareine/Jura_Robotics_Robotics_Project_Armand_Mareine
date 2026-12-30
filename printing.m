% 6-Axis Collaborative 3D Printing
% Full Simulation: Approach (joint space) -> Printing (task space) -> Return (joint space)
% Usage:  printing                      -> project contour (lines + arcs)
%         printing([0 0; 8 0; 8 8; 0 8]) -> custom N x 2 waypoints (cm, straight lines)
function printing(custom_waypoints)
clc;
close all;

% 1. PARAMETERS & GEOMETRY (cm)
r1 = 45;  d3 = 25;  r4 = 55;  r7 = 55;
P0 = [69, -5, 0];                % Part origin (keeps all joints within limits)
a_tool  = [0; 0; -1];            % Nozzle pointing straight down
R06_des = [1  0  0;
           0 -1  0;
           0  0 -1];

N  = 3;                          % Sampling frequency (Hz), same as Part 1
Ts = 1/N;
Tf_app = 3.0;  t_app = 0:Ts:Tf_app;
Tf_seg = 3.0;  t_seg = 0:Ts:Tf_seg;

% Joint limits (rad)
q_min = [-pi; -2*pi/3; -5*pi/12; -2*pi; -2*pi/3; -2*pi];
q_max = [ pi;    pi/4;     pi/2;  2*pi;  2*pi/3;  2*pi];

% Waypoints (local part frame, cm)
A = [0, 0];      B = [2, 0];      C = [6.5, 0];    D = [8.5, 0];
E = [10, 1.5];   F = [10, 3.5];   G = [10, 8];     H = [10, 10];
I = [8.5, 11.5]; J = [6.5, 11.5]; K = [2, 11.5];   L = [0, 11.5];
M = [-1.5, 10];  N_pt = [-1.5, 8]; O = [-1.5, 3.5]; P = [-1.5, 1.5];
Q = [0, 0];
R_arc = 2.25;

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
    'line', M,            N_pt,[];
    'arc',  [-1.5, 5.75], pi/2, -pi/2;   % N -> O
    'line', O,            P,   [];
    'line', P,            Q,   [];
};

% Human-Robot Interaction: operator-defined waypoints replace the contour
if nargin > 0
    assert(size(custom_waypoints,2) == 2 && size(custom_waypoints,1) >= 2, ...
        'Waypoints must be an N x 2 matrix with N >= 2');
    W = custom_waypoints;
    if any(W(end,:) ~= W(1,:)), W = [W; W(1,:)]; end   % close the contour
    segments = cell(size(W,1)-1, 4);
    for k = 1:size(W,1)-1
        segments(k,:) = {'line', W(k,:), W(k+1,:), []};
    end
end

%% 2. BUILD PRINTING TRAJECTORY (TASK SPACE) & SOLVE IKP
X_p = []; Y_p = []; Z_p = [];
for k = 1:size(segments,1)
    for i = 1:length(t_seg)
        tau = t_seg(i) / Tf_seg;
        s   = 10*tau^3 - 15*tau^4 + 6*tau^5;
        if strcmp(segments{k,1}, 'line')
            P1 = segments{k,2}; P2 = segments{k,3};
            x = P1(1) + (P2(1)-P1(1))*s;
            y = P1(2) + (P2(2)-P1(2))*s;
        else
            Cc = segments{k,2}; phi = segments{k,3} + (segments{k,4}-segments{k,3})*s;
            x = Cc(1) + R_arc*cos(phi);
            y = Cc(2) + R_arc*sin(phi);
        end
        if k > 1 && i == 1, continue; end
        X_p(end+1) = P0(1) + x;
        Y_p(end+1) = P0(2) + y;
        Z_p(end+1) = P0(3);
    end
end

q_print = zeros(6, length(X_p));
for i = 1:length(X_p)
    q_print(:,i) = solve_ikp([X_p(i); Y_p(i); Z_p(i)], R06_des, a_tool, r1, d3, r4, r7);
end
q_print = unwrap(q_print, [], 2);

%% 3. APPROACH & RETURN (JOINT SPACE)
q_home = deg2rad([0; -30; 60; 0; 110; 0]);
q_start = q_print(:,1);
q_end   = q_print(:,end);

s_app = 10*(t_app/Tf_app).^3 - 15*(t_app/Tf_app).^4 + 6*(t_app/Tf_app).^5;
q_app = q_home + (q_start - q_home) * s_app;
q_ret = q_end  + (q_home  - q_end)  * s_app;

q_total = [q_app, q_print(:,2:end), q_ret(:,2:end)];
t_total = (0:size(q_total,2)-1) * Ts;

%% VALIDATION: IKP -> DKP, and joint limits
err = zeros(1,numel(X_p));
for i = 1:numel(X_p)
    pts = fk_points(q_print(:,i), r1, d3, r4, r7);
    err(i) = norm(pts(:,8) - [X_p(i); Y_p(i); Z_p(i)]);
end
fprintf('Max position error: %.2e cm\n', max(err));
fprintf('q at first contour point (deg): '); fprintf('%.2f  ', rad2deg(q_print(:,1))); fprintf('\n');
assert(max(err) < 1e-6, 'Point out of reach');
assert(all(all(q_total >= q_min & q_total <= q_max)), 'Joint limit violated');

% 4. 3D SIMULATION 
fig = figure('Color','w','Name','6-Axis Robot Simulation (6 Distinct Joint Nodes)');
light_theme(fig);
Xee = zeros(1, size(q_total,2));
Yee = zeros(1, size(q_total,2));

idx_print_start = size(q_app, 2);
idx_print_end   = idx_print_start + size(q_print, 2) - 1;

joint_names = {'Base','J1','J2','J3','J4','J5','J6','EE'};
node_colors = [0.20 0.20 0.20;  % Base
    0.00 0.45 0.74;  % J1
    0.00 0.70 0.90;  % J2
    0.10 0.75 0.45;  % J3
    0.93 0.69 0.13;  % J4
    0.85 0.33 0.10;  % J5
    0.49 0.18 0.56;  % J6
    0.90 0.00 0.00]; % EE

for i = 1:size(q_total,2)
    pts = fk_points(q_total(:,i), r1, d3, r4, r7);
    Xee(i) = pts(1, end);
    Yee(i) = pts(2, end);


    % --- Display-only node positions so all 6 joints are separated ---
    p_draw = pts;
    % Separate J1 from J2 (place J1 lower on the base column)
    p_draw(:,2) = pts(:,1) + 0.55 * (pts(:,2) - pts(:,1));

    % Separate J4, J5, J6 around the spherical wrist center (pts(:,5))
    u_forearm = pts(:,5) - pts(:,4);
    u_forearm = u_forearm / max(norm(u_forearm), 1e-6);
    u_tool = pts(:,8) - pts(:,7);
    u_tool = u_tool / max(norm(u_tool), 1e-6);

    p_draw(:,5) = pts(:,5) - 10 * u_forearm; 
    p_draw(:,6) = pts(:,6);                  
    p_draw(:,7) = pts(:,7) + 12 * u_tool;    

    clf;
    ax = axes('Color','w','XColor','k','YColor','k','ZColor','k');
    hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
    view(ax, 38, 25);
    xlim(ax, [-30 120]); ylim(ax, [-50 50]); zlim(ax, [-15 130]);
    xlabel(ax,'X (cm)'); ylabel(ax,'Y (cm)'); zlabel(ax,'Z (cm)');

    % Robot links
    plot3(ax, p_draw(1,:), p_draw(2,:), p_draw(3,:), '-', ...
        'Color', [0.1 0.25 0.5], 'LineWidth', 3);

    % Draw every node individually (Base, J1..J6, EE)
    for k = 1:8
        msize = 8;
        if k == 1 || k == 8, msize = 9; end
        plot3(ax, p_draw(1,k), p_draw(2,k), p_draw(3,k), 'o', ...
            'MarkerSize', msize, 'MarkerEdgeColor', 'k', ...
            'MarkerFaceColor', node_colors(k,:));
        text(ax, p_draw(1,k)+3, p_draw(2,k)+2, p_draw(3,k)+2, ...
            joint_names{k}, 'FontWeight', 'bold', 'FontSize', 9, 'Color', 'k');
    end

    % Draw printed contour so far
    if i >= idx_print_start
        p_end = min(i, idx_print_end);
        plot3(ax, Xee(idx_print_start:p_end), Yee(idx_print_start:p_end), ...
            zeros(1, p_end-idx_print_start+1), 'r-', 'LineWidth', 2.2);
    end

    if i < idx_print_start
        phase = 'Approach (Joint Space)';
    elseif i <= idx_print_end
        phase = 'Printing (Task Space)';
    else
        phase = 'Return (Joint Space)';
    end
    title(ax, sprintf('%s | t = %.2f s', phase, t_total(i)), 'Color', 'k');
    drawnow;
    pause(0.05);
end
% 5. PAGE 1: JOINT POSITIONS 
q_deg  = rad2deg(q_total);
qd_deg = zeros(size(q_deg));
for j = 1:6
    qd_deg(j,:) = gradient(q_deg(j,:), Ts);
end

fig = figure('Color','w','Name','Joint Positions (Page 1)');
light_theme(fig);
for j = 1:6
    subplot(3,2,j);
    plot(t_total, q_deg(j,:), 'b-', 'LineWidth', 1.4); hold on;
    yline(rad2deg(q_min(j)), 'r--', 'LineWidth', 1.2);
    yline(rad2deg(q_max(j)), 'r--', 'LineWidth', 1.2);
    margin = 0.1 * rad2deg(q_max(j) - q_min(j));
    ylim([rad2deg(q_min(j)) - margin, rad2deg(q_max(j)) + margin]);
    grid on;
    title(sprintf('Joint %d', j));
    ylabel(sprintf('\\theta_%d (deg)', j));
    if j >= 5, xlabel('Time (s)'); end
end
sgtitle('Joint Positions: Approach, Printing & Return');

% 6. PAGE 2: JOINT VELOCITIES 
fig = figure('Color','w','Name','Joint Velocities (Page 2)');
light_theme(fig);
for j = 1:6
    subplot(3,2,j);
    plot(t_total, qd_deg(j,:), 'r-', 'LineWidth', 1.4);
    grid on;
    title(sprintf('Joint %d', j));
    ylabel(sprintf('d\\theta_%d/dt (deg/s)', j));
    if j >= 5, xlabel('Time (s)'); end
end
sgtitle('Joint Velocities: Approach, Printing & Return');

% 7. COMPLETE XY END-EFFECTOR TRAJECTORY
fig = figure('Color','w','Name','XY Trajectory');
light_theme(fig);
plot(Xee, Yee, 'LineWidth', 1.5);
axis equal; grid on;
xlabel('X (cm)'); ylabel('Y (cm)');
title('Complete End-Effector XY Trajectory');

% 8. END-EFFECTOR SPEED NORM
Zee = zeros(1, size(q_total,2));
for i = 1:size(q_total,2)
    pts = fk_points(q_total(:,i), r1, d3, r4, r7);
    Zee(i) = pts(3, end);
end
speed = sqrt(gradient(Xee,Ts).^2 + gradient(Yee,Ts).^2 + gradient(Zee,Ts).^2);

fig = figure('Color','w','Name','Speed Norm');
light_theme(fig);
plot(t_total, speed, 'LineWidth', 1.4); grid on;
xlabel('Time (s)'); ylabel('Speed (cm/s)');
title('End-Effector Speed Norm');
end

% ==================== HELPER FUNCTIONS ====================
function light_theme(fig)
    % Forces white plots when MATLAB uses a dark theme (R2025a and later)
    try
        theme(fig, 'light');
    catch
    end
end

function pts = fk_points(q, r1, d3, r4, r7)
    % Returns 3x8 matrix: [Base, J1, J2, J3, J4, J5, J6, EE]
    T01 = dh_num(0,     0,  q(1),        r1);
    T12 = dh_num(pi/2,  0,  q(2),        0);
    T23 = dh_num(0,     d3, q(3) + pi/2, 0);
    T34 = dh_num(pi/2,  0,  q(4),        r4);
    T45 = dh_num(pi/2,  0,  q(5),        0);
    T56 = dh_num(-pi/2, 0,  q(6),        0);
    T67 = dh_num(0,     0,  0,           r7);

    T02 = T01*T12;  T03 = T02*T23;  T04 = T03*T34;
    T05 = T04*T45;  T06 = T05*T56;  T07 = T06*T67;

    pts = [[0;0;0], T01(1:3,4), T02(1:3,4), T03(1:3,4), ...
           T04(1:3,4), T05(1:3,4), T06(1:3,4), T07(1:3,4)];
end

function q = solve_ikp(P, R06, a_tool, r1, d3, r4, r7)
    A_w = P - r7 * a_tool;
    q1  = atan2(A_w(2), A_w(1));
    rho = sqrt(A_w(1)^2 + A_w(2)^2);
    dz  = A_w(3) - r1;
    D   = max(min((rho^2 + dz^2 - d3^2 - r4^2)/(2*d3*r4), 1), -1);
    q3 = atan2(+sqrt(1 - D^2), D);
    q2  = atan2(dz, rho) - atan2(r4*sin(q3), d3 + r4*cos(q3));

    R03 = dh_num(0,0,q1,r1) * dh_num(pi/2,0,q2,0) * dh_num(0,d3,q3+pi/2,0);
    R36 = R03(1:3,1:3)' * R06;

    q5 = atan2(sqrt(R36(2,1)^2 + R36(2,2)^2), -R36(2,3));
    if abs(sin(q5)) > 1e-6
        q4 = atan2(-R36(3,3), -R36(1,3));
        q6 = atan2(-R36(1,2), R36(1,1)) - q4;
    else
        q4 = 0;
        q6 = atan2(R36(1,2), R36(1,1));
    end
    q = [q1; q2; q3; q4; q5; q6];
end

function T = dh_num(alpha, d, theta, r)
    Ct = cos(theta); St = sin(theta);
    Ca = cos(alpha); Sa = sin(alpha);
    T = [Ct, -St, 0, d; Ca*St, Ca*Ct, -Sa, -r*Sa; Sa*St, Sa*Ct, Ca, r*Ca; 0, 0, 0, 1];
end