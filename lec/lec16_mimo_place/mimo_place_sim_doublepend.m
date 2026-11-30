% mimo_place_sim_doublepend.m
% (C) Andrew Sabelhaus, 2026

clear all;
close all;
clc;

% This displays decimal points past four digits. Useful for assessing
% numerical accuracy.
format long g;

disp('Eigenvalue assignment (pole placement) for a double pendulum, using place().')

%% Setup: constants and initial conditions

% We linearized to obtain this A and B:

A = [0 0 1 0;
     0 0 0 1;
     10 -10 0 0;
     -10 30 0 0];

B = [0 0;
     0 0;
     1 -2;
     -2 5];

% Choose an arbitrary initial condition (we should observe stability
% regardless of initial condition)
theta0 = [-pi/6; -pi/6];
dottheta0 = [0; 0];

x0 = [theta0; dottheta0];

%% Control gains 

% We chose, arbitrarily, these eigenvalues for Acl:
lambda_bar = [-1; -2; -3; -4];

% MATLAB has this function which implements the algorithm from:
% Kautsky, J., N.K. Nichols, and P. Van Dooren, "Robust Pole Assignment in Linear State Feedback," International Journal of Control, 41 (1985), pp. 1129-1155.
K = place(A, B, lambda_bar)

disp('Closed loop A_cl with calculated K:')
A_cl = A-B*K
[V, D] = eig(A_cl)


%% Simulate

% For now, we'll use Forward Euler, since we want to compare against the
% true nonlinear dynamics:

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
    % Note we're using the nonlinear system here, it's a "real" simulation!
    % Not the linearized version, which is an approximation!
    bolddotx_t = f_doublependulum(x_traj(:,t), u_t);
    % Forward Euler
    x_traj(:,t+1) = x_traj(:,t) + dt*bolddotx_t;
end

%% Plot

% We can also plot the time series trajectories of x and u
figure;
hold on;
t = [0:dt:tmax];
subplot(6,1,1);
sgtitle('Simulation, Double Pendulum with place()');
% x1
plot(t, x_traj(1,:), 'r');
ylabel('x1');
% x2
subplot(6,1,2);
plot(t, x_traj(2,:), 'r');
ylabel('x2');
% x3
subplot(6,1,3);
plot(t, x_traj(3,:), 'r');
ylabel('x3');
% x4
subplot(6,1,4);
plot(t, x_traj(4,:), 'r');
ylabel('x4');
% u1
subplot(6,1,5);
plot(t(1:end-1), u_traj(1,:), 'r'); % there is one fewer control input than state, over time.
ylabel('u1');
% u2
subplot(6,1,6);
plot(t(1:end-1), u_traj(2,:), 'r'); % there is one fewer control input than state, over time.
ylabel('u2');
xlabel('time (sec)');

%% Plot the double pendulum in motion

% Let's calculate the position of the masses corresponding to each theta.
% That will help with our plotting.

% "r" for me means "position of something in space." I reserve "x" for
% "system states."
r1_traj = zeros(2, n+1);
r2_traj = zeros(2, n+1);

% pendulum length
ell = 1;

for t=1:n+1
    r1_traj(:,t) = cyl_pol_coords(ell, x_traj(1,t)); % this is "(r, theta1)"
    r2_traj(:,t) = cyl_pol_coords(ell, x_traj(1,t)+x_traj(2,t)) + r1_traj(:,t); % this is "(r, theta2+theta1) + r1"
end

% We will skip by a certain number of steps in order for the visualization
% to go faster.
speedup = 1;
n_speedup = n/speedup;

% set up the figure
figure; hold on;
grid on;
title('Double Pendulum Simulation')
xlabel('x1 (meters)');
ylabel('x2 (meters)');
% set us up to see the limits of the particle's motion
% let's choose a square plot. Find the largest in each of the cartesian
% directions and use that.
% here's a trick: max/min over all the particle's positions
maxcoord = max([max(r2_traj), -min(r2_traj)]);
% put a fudge factor on the plot so we can see better
maxcoord = maxcoord *1.2;
limits = [-maxcoord, maxcoord];
xlim(limits);
ylim(limits);
axis square;
% Pendulum mass dot size
massdotsize = 200;

% plot some lines to visualize the x1, x2 axes
line(2*xlim, [0,0]);
line([0,0], 2*ylim);
% look at the plot from a nice angle
% for a view of the 2D plane E1-E2,
view(0, 90);

% Initialize the first point
r1_handle = scatter(r1_traj(1,1), r1_traj(2,1), massdotsize, "r", "filled");
r2_handle = scatter(r2_traj(1,1), r2_traj(2,1), massdotsize, "r", "filled");

% draw a line indicating a "massless" rigid rod connecting the first mass
% to the origin
rod1_handle = line([0; r1_traj(1,1)], [0; r1_traj(2,1)], "Color", 'b');
% a second line from the first mass to the second mass
rod2_handle = line([r1_traj(1,1); r2_traj(1,1)], [r1_traj(2,1); r2_traj(2,1)], "Color", 'b');

% force MATLAB to render the whole figure before moving forward - computers
% are funny
drawnow;

% plot over time - now, per speedup.
for j=2:n_speedup
    % take the frames only at a certain interval.
    i=j*speedup;
    % Update the location of the masses
    set(r1_handle, 'XData', r1_traj(1,i), 'YData', r1_traj(2,i));
    set(r2_handle, 'XData', r2_traj(1,i), 'YData', r2_traj(2,i));
    % Update the "massless rod" lines
    set(rod1_handle, 'XData', [0; r1_traj(1,i)], 'YData', [0; r1_traj(2,i)]);
    set(rod2_handle, 'XData', [r1_traj(1,i); r2_traj(1,i)], 'YData', [r1_traj(2,i); r2_traj(2,i)]);

    drawnow;
end










