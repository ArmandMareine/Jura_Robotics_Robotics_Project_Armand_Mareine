% Question 6 - Joint space simulation
clear all;
clc;
clf;

% Controller frequency (Hz)
f = 3;
Ts = 1/f;

% Final simulation time (s)
Tf = 15;

% Time vector
t = 0:Ts:Tf;

% Number of simulation points
n = length(t);

% Initial position :
q0 = [0, 0, 0, 0, 0, 0];

% Final configuration :
qf = [pi/2, -pi/3, pi/3, pi/2, pi/3, pi];

% Joint limits
q_min = [-pi, -2*pi/3, -5*pi/12, -2*pi, -2*pi/3, -2*pi];
q_max = [ pi,  pi/4,     pi/2,    2*pi,  2*pi/3,  2*pi];

% Check initial and final configurations (added to ensure that there is no
% violation of the joints limits)
if any(q0 < q_min) || any(q0 > q_max) || any(qf < q_min) || any(qf > q_max)
    error('The initial or final configuration violates joint limits.');
end

% Trajectory matrices initialization :
q = zeros(n,6);
q_dot = zeros(n,6);
q_ddot = zeros(n,6);

for i = 1:n
    r = 10*(t(i)/Tf)^3 - 15*(t(i)/Tf)^4 + 6*(t(i)/Tf)^5;
    dr = 30*t(i)^2/Tf^3 - 60*t(i)^3/Tf^4 + 30*t(i)^4/Tf^5;
    ddr = 60*t(i)/Tf^3 - 180*t(i)^2/Tf^4 + 120*t(i)^3/Tf^5;

    % Calculate position, velocity and acceleration
    for j = 1:6
        delta_q = qf(j) - q0(j);
        q(i,j) = q0(j) + delta_q*r;
        q_dot(i,j) = delta_q*dr;
        q_ddot(i,j) = delta_q*ddr;
    end
end

% Animation (sixaxis.m draws in figure 2)
for i = 1:n
    figure(2);
    clf;
    sixaxis(q(i,1), q(i,2), q(i,3), q(i,4), q(i,5), q(i,6));
    title(sprintf('Joint-space simulation - t = %.2f s',t(i)));
    drawnow limitrate
end

% Plot joint positions
figure(3);
clf;
for j = 1:6
    subplot(2,3,j);
    plot(t,q(:,j),'b','LineWidth',1.5);
    grid on;
    xlabel('Time (s)');
    ylabel('Joint position (rad)');
    title(sprintf('Joint %d position',j));
end
sgtitle('Joint positions');

% Plot joint velocities
figure(4);
clf;
for j = 1:6
    subplot(2,3,j);
    plot(t,q_dot(:,j),'r','LineWidth',1.5);
    grid on;
    xlabel('Time (s)');
    ylabel('Joint velocity (rad/s)');
    title(sprintf('Joint %d velocity',j));
end
sgtitle('Joint velocities');

% Plot joint accelerations
figure(5);
clf;
for j = 1:6
    subplot(2,3,j);
    plot(t,q_ddot(:,j),'m','LineWidth',1.5);
    grid on;
    xlabel('Time (s)');
    ylabel('Joint acceleration (rad/s^2)');
    title(sprintf('Joint %d acceleration',j));
end
sgtitle('Joint accelerations');