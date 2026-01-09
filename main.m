% Control System Design for Robots, CBL project.
% This project is for control and 2DoF manipulator for the sake of the cbl,
% The design has two links and two revolut joints and one end effector at the end of the link two
% which is modeled as a point mass.
clear; clc; close all;
% Physical Parameters:
 % Inertias:
 param.I1=3; param.I2=3;
 % Masses: [kg]
 param.m1=0.5; param.m2=0.5; param.me=1;
 % Lengths: [m]
 param.l1=0.5; param.l2=0.5; param.l1c=param.l1/2; param.l2c=param.l2/2;
 % Others: 
 param.g=9.81;
 % Maximum input:
 param.umax=[10;10];
% Control Parameters:
 % Initial Conditions:
   qo=[0; 5*pi/6]; dqo=[0; 0]; ddqo=[0; 0];
   %Step-Ramp function parameters:
   ti=[0;0]; % time to initialise the ramp
   a=20; % Slope of the ramp
 % Reference values:
   qd=[pi/3; pi/2]; err_dis=[0.5; 0.5]; 
 % Control Values:
 Kp_min=minimumKp(qo,qd,err_dis,param); % find an approximate kp values from the gravity compensation
 Kp=eye(2,2)*Kp_min*1.5; 
 Kd=eye(2,2)*20; % find a function that calculate Kd values like the Kp 

% Run the sim: 
sim("CBLSim.slx");

% Plot trajectory from the MDK function.
q2=squeeze(qTrajectory);
q2=q2';
EE_trajectory=robot(q2,param);


function [Kp_dis]=minimumKp(qo,qd,err_dis,param)
% The propotionsl gain Kp is calculated from the desired error and the
% difference between the gravity compensation of the intial and desired
% condition.

% Dynamic Equations:
    % Calcuate the minimum value of the Kp using the norm theorem from Lec07_JS s.49 
    % Physical Parameters:
     % Inertias:
     I1 = param.I1; I2 = param.I2;
     % Masses: [kg]
     m1 = param.m1; m2 = param.m2; me = param.me;
     % Lengths: [m]
     l1 = param.l1; l2 = param.l2; l1c = param.l1c; l2c = param.l2c;
     % Others: 
     g = param.g;
    
    % Mass Matrix:
    
    M11 =@(q) I1+I2 + l1c^2*m1 + (l1^2+l2c^2+2*l1*l2c*cos(q(2)))*m2 + (l1^2+l2^2+2*l1*l2*cos(q(2)))*me;
    M12 =@(q) I2 + (l2c^2+l1*l2c*cos(q(2)))*m2 + (l2^2+l1*l2*cos(q(2)))*me; 
    M21 =@(q) M12(q);
    M22 =@(q) I2 + l2c^2*m2 + l2^2*me; 
    M   =@(q) [M11(q) M12(q);
               M21(q) M22(q)];
    M_inv =@(q) inv(M(q));
    
    % Coriollis Matrix:
    C11 =@(q,dq) -dq(2)*sin(q(2))*(2*dq(1)+dq(2))*(l1*l2c*m2 + l1*l2*me);
    C21 =@(q,dq) dq(1)^2*sin(q(2))*(l1*l2c*m2+l1*l2*me);
    C   =@(q,dq) [C11(q,dq); C21(q,dq)];
    
    % Gravity Matrix:
    G11 =@(q) -g*sin(q(1))*(l1*m2+l1c*m1+l1*me)-g*sin(q(1)+q(2))*(l2c*m2+l2*me);
    G21 =@(q) -g*sin(q(1)+q(2))*(l2c*m2+l2*me);
    G   =@(q) [G11(q); G21(q)];

% Kp minimum:
    dif=G(qo)-G(qd);
    % Kp_min=norm(dif)/norm(qo-qd)*eye(2,2);
    % err=inv(Kp_min)*(dif);

    % Optimal Kp value with 0.5 error tollerance.    
    Kp_dis=norm(dif)/norm(err_dis)*eye(2,2);
    %Kp_dis=err_dis*dif'%*eye(2,2);
end


% %% Run Simulation:
% addpath("D:\UTwente\04_Quartile\Control System Design for Robotics\Project\")
% open("CBLSim.slx");
% sim("CBLSim.slx");
% 
% %% Plot trajectory from qo to qd:
% % This section runs the direct kinematics from the MDK part to visualise
% % the movement and the configuration of the manipulator after the
% % calculating the trajectory of the angle joints.
% 
% EE_trajectory=robot(q2,param);
%Absolute cordinates of the EndEffector from the Psi0
% PoEE=robot(qo,param) 
% PdEE=robot(qd,param)