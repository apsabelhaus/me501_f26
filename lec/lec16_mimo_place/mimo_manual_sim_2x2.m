% mimo_manual_sim_2x2.m
% (C) Andrew Sabelhaus, 2026

clear all;
close all;
clc;

% This displays decimal points past four digits. Useful for assessing
% numerical accuracy.
format long g;

disp('Eigenvalue assignment (pole placement) for an example 2x2 LTI continuous time system.')

%% Setup: constants and initial conditions

% We examined this A and B:

A = [0 1;
     0 0];

B = [1 0;
     0 2];

% Choose an arbitrary initial condition (we should observe stability
% regardless of initial condition)
x0 = [1; 1];

%% Control gains 

% We chose, arbitrarily, these eigenvalues and eigenvectors for the
% closed-loop system:

lambda_bar = [-1; -2];
v1_bar = [1; 1];
v2_bar = [1; -1];

% Assemble as one matrix V, and we need its inverse:
V = [v1_bar v2_bar]; % should be nxn
Vinv = inv(V);

% we'll also need inverse of B, calculate it once only because inverses are
% computationally expensive:
Binv = inv(B);

% Calculation of input mode vector for mode 1:
g1 = Binv*(A - eye(2)*lambda_bar(1)) * v1_bar

% Calculation of input mode vector for mode 2:
g2 = Binv*(A - eye(2)*lambda_bar(2)) * v2_bar

% Assemble our gain matrix
G = [g1 g2];
K = G*Vinv

disp('Closed loop A_cl with calculated K:')
A_cl = A-B*K
[V, D] = eig(A_cl)


%% Simulate

% For now, we'll use Forward Euler, since you're more familiar with it,
% but we should also expect to try out the Zero Order Hold exact
% discretization for comparison.

tmax = 5;
dt = 0.01;
n = tmax/dt; % number of timesteps, for loop-ing
% somehow matlab doesn't round correctly. sometimes...
n = round(n);

% insert our initial condition as the 1st element in traj
% note that traj will have n+1 columns.
x_traj = zeros(size(x0,1), n+1);
x_traj(:,1) = x0;
% Let's also save the u trajectory that we calculate, for later evaluation.
m = size(B,2); % number of columns of B tells us the number of inputs
u_traj = zeros(m, n);

% actual simulation! Use Forward Euler for now.
for t=1:n
    % Calculate the control input at this time, u = -kx
    u_t = -K*x_traj(:,t);
    u_traj(:,t) = u_t; % save for plotting later
    %%%%% DYNAMICS
    bolddotx_t = A*x_traj(:,t) + B*u_t;
    % Forward Euler
    x_traj(:,t+1) = x_traj(:,t) + dt*bolddotx_t;
end

%% Plot

% We can also plot the time series trajectories of x and u
figure;
hold on;
t = [0:dt:tmax];
subplot(4,1,1);
sgtitle('Simulation, Example 2x2 system with 2 inputs');
% x1
plot(t, x_traj(1,:), 'r');
ylabel('x1');
% x2
subplot(4,1,2);
plot(t, x_traj(2,:), 'r');
ylabel('x2');
% u1
subplot(4,1,3);
plot(t(1:end-1), u_traj(1,:), 'r'); % there is one fewer control input than state, over time.
ylabel('u1');
% u2
subplot(4,1,4);
plot(t(1:end-1), u_traj(2,:), 'r'); % there is one fewer control input than state, over time.
ylabel('u2');
xlabel('time (sec)');










