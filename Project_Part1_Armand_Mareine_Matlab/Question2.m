clc;
clear;
close all;

% Initial joint configuration ( we choose 0)
theta1 = pi;
theta2 = pi/6;
theta3 = pi/6;
theta4 = pi/4;
theta5 = pi/6;
theta6 = -pi/4;
% Display robot
sixaxis(theta1, theta2, theta3, theta4, theta5, theta6);