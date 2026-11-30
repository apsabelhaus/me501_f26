function [bolddotx] = f_doublependulum(x, u)
%f_pendulum The dynamics function f(x), in state-space form, for a double
%inverted pendulum no damping and no spring.
%
%   This function implements the right-hand-side of the ordinary
%   differential equation \dot x = f(x)
%
%   Inputs:
%       x == state at time t, [theta; dottheta]
%       u == control input at time t, the motor torques [u1; u2]
%       constants are hard-coded here.
%
%   Outputs:
%       bolddotx = time derivative, \dot \mathbf{x}

% hard-code the constants

% pick out variables from x so we don't get confused (just for convenience)
theta = x(1:2);
dottheta = x(3:4);

% the mass matrix, which we will need to invert, is:
M = [3 + 2*cos(theta(2)),  1 + cos(theta(2));
     1 + cos(theta(2)),    1];

Minv = inv(M); % note, this is inefficient, generally you only want to invert numerically once rather than every iteration.

% The equations of motion are:
h = [-sin(theta(2))*(2*dottheta(1)*dottheta(2) + dottheta(2)^2);
     sin(theta(2))*dottheta(1)^2];
g = [-20*sin(theta(1)) - 10*sin(theta(1)+theta(2));
     -10*sin(theta(1)+theta(2))];

% Combined:
ddottheta = Minv*(-h-g+u);

% In state-space form:
bolddotx = [dottheta;
            ddottheta];

end