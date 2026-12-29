% Question 4
clear all;
clc;
close all;

% 1. Joint configuration (numerical test)
theta = [0; 0; 0; 0; 0; 0];
th1 = theta(1);
th2 = theta(2);
th3 = theta(3);
th4 = theta(4);
th5 = theta(5);
th6 = theta(6);

% 2. Symbolic DH parameters (7-row table : rows 1-6 = joints, row 7 = tool)
syms q1 q2 q3 q4 q5 q6 r1 d1 r4 r7 real
alpha     = sym([0; pi/2; 0; pi/2; pi/2; -pi/2; 0]);   % sym : cos(pi/2) = 0 exactly
d         = [0; 0; d1; 0; 0; 0; 0];
r         = [r1; 0; 0; r4; 0; 0; r7];
theta_sym = [q1; q2; q3+pi/2; q4; q5; q6; 0];

% 3. Direct kinematics using DH : symbolic matrix T0Tn
%    (evalc hides the displays of DenaHart)
evalc('[T0Tn, entities] = DenaHart(alpha, d, theta_sym, r);');

disp('SYMBOLIC DH TRANSFORMATION MATRIX (T0Tn)');
disp(T0Tn);

% End-effector position (symbolic), useful for the report
Px = T0Tn(1,4);
Py = T0Tn(2,4);
Pz = T0Tn(3,4);

% 4. Numerical matrix : the symbols are replaced by the configuration and
%    by the lengths (r1 = 45, d1 = 25, r4 = 55, r7 = 55)
vars = [q1 q2 q3 q4 q5 q6 r1 d1 r4 r7];
vals = [theta.' 45 25 55 55];
Tnum = double(subs(T0Tn, vars, vals));
% 4b. Final rotation matrix R36 = (R03)' * R06
%     R03 = rotation of frame 3 (depends on q1,q2,q3)
%     R06 = rotation of frame 6, which is the rotation of the tool (row 7 is a pure translation)
R03_sym = entities(3).ele(1:3,1:3);
R06_sym = entities(6).ele(1:3,1:3);
R36_sym = simplify(R03_sym.' * R06_sym);      % depends only on q4, q5, q6

disp('SYMBOLIC R36 (R_3^6)');
disp(R36_sym);

% Numerical R36 for the chosen configuration
R36_num = double(subs(R36_sym, vars, vals));
disp('NUMERICAL R36 (R_3^6)');
disp(R36_num);

% Check 1 : same result computed from the numerical matrices, as in the IKP (M = R03' * R)
R_num     = Tnum(1:3,1:3);                          % rotation of the end-effector
R03_num   = double(subs(R03_sym, vars, vals));
R36_check = R03_num.' * R_num;
fprintf('Check R03''*R : %.2e\n', norm(R36_num - R36_check));

% Check 2 : same result with DenaHart applied to rows 4 to 6 only (T_3^6)
evalc('[T36, ~] = DenaHart(alpha(4:6), d(4:6), theta_sym(4:6), r(4:6));');
R36_dh = T36(1:3,1:3);
fprintf('Check DenaHart rows 4-6 : %.2e\n', norm(double(subs(R36_dh - R36_sym, vars, vals))));

% Check 3 : closed-form matrix given in the report
R36_formula = [ cos(q4)*cos(q5)*cos(q6)-sin(q4)*sin(q6), -cos(q4)*cos(q5)*sin(q6)-sin(q4)*cos(q6), -cos(q4)*sin(q5);
    -sin(q5)*cos(q6),                           sin(q5)*sin(q6),                          -cos(q5);
    sin(q4)*cos(q5)*cos(q6)+cos(q4)*sin(q6), -sin(q4)*cos(q5)*sin(q6)+cos(q4)*cos(q6), -sin(q4)*sin(q5) ];
fprintf('Check closed-form matrix : %.2e\n', norm(double(subs(R36_formula - R36_sym, vars, vals))));

disp('NUMERICAL DH TRANSFORMATION MATRIX (Tnum)');
disp(Tnum);

% 5. End-effector position
Position = Tnum(1:3,4);
disp('END-EFFECTOR POSITION (DH)');
disp(Position);
E_DH = double(subs(entities(3).ele(1:3,4), vars, vals));
K_DH = double(subs(entities(4).ele(1:3,4), vars, vals));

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
fprintf('Difference DH / sixaxis : %.2e\n', norm(Position - Position_sixaxis));

% 7. Display robot configuration + superposition of the DH frames
sixaxis(th1, th2, th3, th4, th5, th6);     % (sixaxis opens figure 2)
hold on;
for i = 1:6
    o = double(subs(entities(i).ele(1:3,4), vars, vals));
    plot3(o(1),o(2),o(3),'ko','MarkerSize',9,'LineWidth',1.5);
    text(o(1),o(2),o(3)+6,sprintf('F%d',i),'FontSize',14);
end
plot3(Position(1),Position(2),Position(3),'kp','MarkerSize',16,'MarkerFaceColor','y');