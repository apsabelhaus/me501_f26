% hw5_me501_Q3b.m
% (C) Andrew Sabelhaus, 2026

clear all;
close all;
clc;

% This displays decimal points past four digits. Useful for assessing
% numerical accuracy.
format long g;

disp('ME 501 HW5 Q3b - simulating state observer.')

%% Setup: constants and initial conditions

% We examined this A and B, not in controllable canonical form:

A = FILL_THIS_IN;

B = FILL_THIS_IN;

C = FILL_THIS_IN;

% Choose an arbitrary initial condition (we should observe stability
% regardless of initial condition)
x0 = [1; 1; 1];

% initial condition of the observer:
xhat_0 = FILL_THIS_IN;

%% Control gains calculations

% the gain matrix via this method is therefore:
K = FILL_THIS_IN

disp('Closed loop A_cl:')
A_cl = A-B*K
[V_k, D_k] = eig(A_cl)


%% Observer gains calculations

% the gain matrix is:
L = FILL_THIS_IN

disp('Closed loop observer A_co:')
A_co = A-L*C
[V_o, D_o] = eig(A_co)


%% Simulate observer state feedback (compensator)

% For now, we'll use Forward Euler, since you're more familiar with it,
% but we should also expect to try out the Zero Order Hold exact
% discretization for comparison.

tmax = 10;
dt = 0.01;
n = tmax/dt; % number of timesteps, for loop-ing
% somehow matlab doesn't round correctly. sometimes...
n = round(n);

% insert our initial condition as the 1st element in traj
% note that traj will have n+1 columns.
x_traj = zeros(size(x0,1), n+1);
% Let's also save the u trajectory that we calculate, for later evaluation.
u_traj = zeros(1, n);
x_traj(:,1) = x0;
% we'll also save the trajectory of outputs, and the trajectory of
% estimated (observed) states.
xhat_traj = zeros(size(x0,1), n+1);
xhat_traj(:,1) = xhat_0;
y_traj = zeros(1, n);

% actual simulation! Use Forward Euler for now.
for t=1:n
    % % Calculate the control input at this time, u = -k xhat
    u_t = FILL_THIS_IN;
    u_traj(t) = u_t; % save for plotting later
    %%%%% DYNAMICS
    bolddotx_t = A*x_traj(:,t) + B*u_t;
    % Forward Euler
    x_traj(:,t+1) = x_traj(:,t) + dt*bolddotx_t;
    %%%%% OBSERVER
    % The output at this timestep is from the ground-truth states
    y_t = FILL_THIS_IN;
    y_traj(t) = y_t;
    % The observer dynamics are:
    bolddotxhat1_t = FILL_THIS_IN;
    % Forward Euler:
    xhat_traj(:,t+1) = xhat_traj(:,t) + dt*bolddotxhat1_t;
end

%% Plot

% We can also plot the three time series trajectories of x and u
figure;
hold on;
t = [0:dt:tmax];
subplot(5,1,1);
sgtitle('Simulation: Observer State Feedback');
% x1
hold on;
plot(t, x_traj(1,:), 'r');
plot(t, xhat_traj(1,:), 'b');
hold on;
ylabel('x1');
legend(["True", "Estimate"]);
% x2
subplot(5,1,2);
hold on;
plot(t, x_traj(2,:), 'r');
plot(t, xhat_traj(2,:), 'b');
ylabel('x2');
% x3
subplot(5,1,3);
hold on;
plot(t, x_traj(3,:), 'r');
plot(t, xhat_traj(3,:), 'b');
ylabel('x3');
% u
subplot(5,1,4);
hold on;
plot(t(1:end-1), u_traj(:), 'r'); % there is one fewer control input than state, over time.
ylabel('u');
% y
subplot(5,1,5);
hold on;
plot(t(1:end-1), y_traj(:), 'r'); % there is one fewer observation than state, over time.
ylabel('y');
xlabel('time (sec)');








