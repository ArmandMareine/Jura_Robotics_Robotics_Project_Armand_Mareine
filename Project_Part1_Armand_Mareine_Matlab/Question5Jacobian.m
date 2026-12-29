% QUESTION 5 - JACOBIAN MATRIX
clear all;
clc;

% 1. Symbolic joint variables
syms q1 q2 q3 q4 q5 q6 real
q = [q1, q2, q3, q4, q5, q6];

% 2. DH parameters 
alpha = sym([0, pi/2, 0,  pi/2, pi/2, -pi/2, 0]);   
d     = [0, 0, 25, 0,  0, 0, 0];
r     = [45, 0, 0, 55, 0, 0, 55];
theta = [q1, q2, q3+pi/2, q4, q5, q6, 0];

% 3. Direct kinematics with the course function
%    (evalc hides the displays of DenaHart)
evalc('[T0Tn, entities] = DenaHart(alpha, d, theta, r);');

% 4. Linear part : derivative of the end-effector position
Px = T0Tn(1,4);
Py = T0Tn(2,4);
Pz = T0Tn(3,4);
Jv = jacobian([Px; Py; Pz], q);

% 5. Angular part : axis z_j of joint j = 3rd column of T_0^j (j = 1 to 6)
Jw = sym(zeros(3,6));
for j = 1:6
    Jw(:,j) = entities(j).ele(1:3,3);
end

% 6. Full Jacobian (6x6)
J = simplify([Jv; Jw]);
disp('SYMBOLIC JACOBIAN MATRIX:');
disp(J);

% 7. Numerical evaluation (here at q = 0)
J_num = double(subs(J, q, zeros(1,6)));
disp('NUMERICAL JACOBIAN MATRIX:');
disp(J_num);
disp('JACOBIAN DIMENSIONS:');   disp(size(J_num));
disp('JACOBIAN RANK:');         disp(rank(J_num));
disp('SINGULAR VALUES:');       disp(svd(J_num));