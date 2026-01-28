%% Template Exam Modelling and Control of Manipulators
clc;
close all;
clear;
addpath('include'); % put relevant functions inside the /include folder 

%% Compute the geometric model for the given manipulator
disp('first test  -------------------')
iTj_0 = BuildTree();
disp('iTj_0')
disp(iTj_0);
jointType = [0 0 0 0 0 1 0]; % specify two possible link type: Rotational, Prismatic.
geometricModel = geometricModel(iTj_0,jointType);

%% Q1.3
disp('Q1.3  -------------------')
bTe = geometricModel.getTransformWrtBase(length(jointType));
disp('bTe')
disp(bTe);
bT2 = geometricModel.getTransformWrtBase(2);
bT6 = geometricModel.getTransformWrtBase(6);
i6Tj2 = bT6\bT2;
disp('6T2')
disp(i6Tj2)


%% Q1.4 Simulation
% Given the following configurations compute the Direct Geometry for the manipulator
disp('Q1.4  -------------------')
% Compute iTj : transformation between the base of the joint <i>
% and its end-effector taking into account the actual rotation/traslation of the joint
qi = [pi/4, -pi/4, 0, -pi/4, 0, 0.15, pi/4];
geometricModel.updateDirectGeometry(qi)
disp('iTj')
disp(geometricModel.iTj);

% Compute the transformation of the ee w.r.t. the robot base
bTe = geometricModel.getTransformWrtBase(length(jointType));  
disp('bTe')
disp(bTe)

% Show simulation ?
show_simulation = true;

% Set initial and final joint positions
qf = [5*pi/12, -pi/4, 0, -pi/4, 0, 0.18, pi/5];

%%%%%%%%%%%%% SIMULATION LOOP %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Simulation variables
% simulation time definition 
samples = 10;
t_start = 0.0;
t_end = 10.0;
dt = (t_end-t_start)/samples;
t = t_start:dt:t_end; 

pm = plotManipulators(show_simulation);
pm.initMotionPlot(t);

qSteps =[linspace(qi(1),qf(1),samples)', ...
    linspace(qi(2),qf(2),samples)', ...
    linspace(qi(3),qf(3),samples)', ...
    linspace(qi(4),qf(4),samples)', ...
    linspace(qi(5),qf(5),samples)', ...
    linspace(qi(6),qf(6),samples)', ...
    linspace(qi(7),qf(7),samples)'];

% LOOP 
for i = 1:samples

    brij= zeros(3,geometricModel.jointNumber);
    q = qSteps(i,1:geometricModel.jointNumber)';
    % Updating transformation matrices for the new configuration 
    geometricModel.updateDirectGeometry(q)
    % Get the transformation matrix from base to the tool
    bTe = geometricModel.getTransformWrtBase(length(jointType)); 

    %% ... Plot the motion of the robot 
    if (rem(i,0.1) == 0) % only every 0.1 sec
        for j=1:geometricModel.jointNumber
            bTi(:,:,j) = geometricModel.getTransformWrtBase(j); 
        end
        pm.plotIter(bTi)
    end

end

pm.plotFinalConfig(bTi)

%% Q1.5

disp('Q1.5  -------------------')

km = kinematicModel(geometricModel);
J_6 = km.getJacobianOfLinkWrtBase(6);
disp('J_6')
disp(J_6)

%% Q1.6
disp('Q1.6  -------------------')

 km.updateJacobian();
 disp(km.J)


%% Q1.7
disp('Q1.7 -------------------')

q_7 = [0.7; -0.1; 1; -1; 0; 0.03; 1.3]; % current configuration
geometricModel.updateDirectGeometry(q_7) % update geometric model with new configuration
km = kinematicModel(geometricModel); % new  kinematic model
km.updateJacobian(); % update jacobian
J = km.J;

dq_7 = [0.9; 0.1; -0.2; 0.3; -0.8; 0.5; 0]; % joint velocities

nu = km.J * dq_7;  
omega = nu(1:3);
v_linear = nu(4:6);

disp('omega')
disp(omega);
disp('v linear ')
disp(v_linear);

T0e = geometricModel.getTransformWrtBase(geometricModel.jointNumber); % getting transformation from base to end effector
R0e = T0e(1:3,1:3); % getting the corresponding rotational matrix

omega_e = R0e' * omega; % expressing omega with respect to end effector frame
v_linear_e = R0e' * v_linear; % expressing v linear with respect to end effector framw

disp('omega with respect to End Effector frame')
disp(omega_e);
disp('v linear  with respect to End Effector frame')
disp(v_linear_e);

omega_b_norm = norm(omega)
omega_e_norm = norm(omega_e)

linear_velocity_b_norm = norm(v_linear)
linear_velocity_e_norm = norm(v_linear_e)

