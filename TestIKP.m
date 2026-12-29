% Question 4
clear all;
clc;
close all;

% 1. Joint configuration
theta = [0; 0; 0; 0; 0; 0;0];
th1 = theta(1);
th2 = theta(2);
th3 = theta(3);
th4 = theta(4);
th5 = theta(5);
th6 = theta(6);
th7 = theta(7);

% DH parameters
alpha = [  0;  pi/2;  0;   pi/2; pi/2; -pi/2; 0];
d     = [  0;  0;     25;  0;    0;    0 ;0   ];
r     = [ 45;  0;     0;   55;   0;    0 ; 55 ];

% 3. Direct kinematics using DH  
theta_DH = theta;
theta_DH(3) = theta_DH(3) + pi/2;
% Conversion from symbolic to numeric values (better for a test
% configuration)
evalc('[T0Tn, entities] = DenaHart(sym(alpha), sym(d), sym(theta_DH), sym(r));');
T0Tn = double(T0Tn);                      

% 4. Display final transformation matrix
disp('FINAL DH TRANSFORMATION MATRIX');
disp(T0Tn);

% 5. End-effector position 
Position = T0Tn(1:3,4);
disp('END-EFFECTOR POSITION (DH)');
disp(Position);
E_DH = double(entities(3).ele(1:3,4));     
K_DH = double(entities(4).ele(1:3,4));    

syms th1 th2 th3 th4 th5 th6 real
% 6. End-effector position from sixaxis model 
Rx = @(t) [1 0 0; 0 cos(t) -sin(t); 0 sin(t) cos(t)];
Ry = @(t) [cos(t) 0 sin(t); 0 1 0; -sin(t) 0 cos(t)];
Rz = @(t) [cos(t) -sin(t) 0; sin(t) cos(t) 0; 0 0 1];

R1 = Rz(th1)*Rx(pi/2);
R2 = R1*Rz(th2)*Ry(pi/2);
R3 = R2*Ry(pi/2)*Rz(-th3)*Ry(-pi/2);
R4 = R3*Rz(th4);
R5 = R4*Ry(pi/2)*Rz(th5)*Ry(-pi/2);
R6 = R5*Rz(th6);


R36_sym = simplify(R3.' * R6, 'Steps', 100, 'IgnoreAnalyticConstraints', true);
disp(R36_sym);
% 6b. Matrice de rotation R36 (R03^-1 * R06)
R36 = R3' * R6;          % Pour une matrice de rotation, l'inverse vaut la transposée (R3' == inv(R3))
disp('ROTATION MATRIX R36 (sixaxis)');
disp(R36);

O = [0; 0; 0];
A = O + [0; 0; 45];
E = A + R2*[0; 0; 25];
J = E + R3*[0; 0; 35];
K = J + R4*[0; 0; 20];
P = K + R5*[0; 0; 20];    
L = P + R5*[0; 0; 15];
M = L + R6*[0; 0; 20];    
Position_sixaxis = M;
disp('END-EFFECTOR POSITION (sixaxis)');
disp(Position_sixaxis);

% 7. Display robot configuration + superposition des reperes DH
sixaxis(th1, th2, th3, th4, th5, th6);     % (sixaxis ouvre la figure 2)
hold on;
for i = 1:6
    o = double(entities(i).ele(1:3,4));
    plot3(o(1),o(2),o(3),'ko','MarkerSize',9,'LineWidth',1.5);
    text(o(1),o(2),o(3)+6,sprintf('F%d',i),'FontSize',14);
end
plot3(Position(1),Position(2),Position(3),'kp','MarkerSize',16,'MarkerFaceColor','y');