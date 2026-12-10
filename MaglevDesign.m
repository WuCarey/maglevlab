%% Magnetic Levitation Control Design
clear; close all; clc;
figCount = 0;

%% Model Parameters
m = 20e-3;                    % Mass, kg
g = 9.81;                       % Gravitational constant, m/s^2
alpha = 1.241578125e-3*m;       % Magnetic force constant, N*m^2/(A^2)

gamma = 143.48;                 % Sensor gain, V/m
s0 = 0.022;                     % Sensor offset, m

% parameters for the current saturation
umin = -5;                      % Minimum input, A
umax = 5;                       % Maximum input, A

%% Equilbrium Point
% FILL IN YOUR WORK BELOW
% Equilibrium height, current, and output.

% Equilibrium height and current
hbar = 0.009;   % from lab manual, m
ibar = hbar * sqrt(m * g / alpha);

% Equilbrium output
ybar = gamma * (hbar - s0);

% Set initial conditions for simulation (actually the integrators)
h0 = hbar;
hdot0 = 0;

% Simulate to final time Tf
Tf = 0.5;
sim('maglevOpenLoop',Tf);

% Plot Results: Measurement in V
figCount = figCount + 1;
figure(figCount);
plot(y.Time,y.Data);
grid on;
ylabel('Output y, V');

%% Linearization
H = tf(-2 * g / ibar, [1, 0, -2 * g / hbar]);
G = gamma .* H;

fprintf("Open loop poles: \n");
disp(pole(G));
fprintf("DC gain: %g\n", dcgain(G));

%% PID controller design
% Use `b / (a - s^2) convention from L20
b = -G.Numerator{1}(end);
a = -G.Denominator{1}(end);

% spec parsing
T_s = 3;   % settling time, s
Re_abs_min = 4 / T_s;   % absolute value of pole real parts
Re = -Re_abs_min * abs(input("Type in a factor applied to " + ...
    "the allowed minimum of pole real part absolute value, " + ...
    "for the pole real parts: "));
Im = abs(input("Type in absolute value of imaginary part of " + ...
    "desired poles: "));
p = -Re_abs_min * abs(input("Type in a factor applied to " + ...
    "the allowed minimum of pole real part absolute value, " + ...
    "for the additional real pole: "));
denom_goal = conv([1, -p], [1, -2 * Re, Re^2 + Im^2]);

% match coefficients to PID, with "s^3 - b K_d s^2 - (a + b K_p) s - b k_i"
Kd = -denom_goal(2) / b;
Kp = (-denom_goal(3) - a) / b;
Ki = -denom_goal(4) / b;
fprintf("K_p = %g, K_d = %g, K_i = %g\n", Kp, Kd, Ki);

s = tf('s');
tauD = 1e-3;   % derivative filter
C = Kp + Ki / s + Kd * s / (tauD * s + 1);
fprintf("Closed-loop poles of G * C:\n");
disp(pole(feedback(G * C, 1)));

% theoretical check of step response
figCount = figCount + 1;
tOut = 0:0.01:5;
figure(figCount);
ratios = [1, 0.5, 2];   % available ratios
for gainIndex = 1:3
    for ratioIndex = 1:3
        ratio = ratios(ratioIndex);
        active_gains = [Kp, Kd, Ki];
        active_gains(gainIndex) = active_gains(gainIndex) .* ratio;
        % recalculate C for variation
        C_active = active_gains * [1; s / (tauD * s + 1); 1 / s];
        [resp] = step(feedback(G * C_active, 1), tOut, ...
            RespConfig("Amplitude", 1.43));
        [i_resp] = step(feedback(C_active, G), tOut, ...
            RespConfig("Amplitude", 1.43));

        subplot(3, 3, (gainIndex - 1) * 3 + ratioIndex);
        plot(tOut, resp, "DisplayName", "Output y, V");
        hold on;
        plot(tOut, i_resp, "DisplayName", "Current i, A");
        plot(tOut, 1.43 .* ones(size(tOut)), "LineStyle", "--", ...
            "DisplayName", "Reference input, V");
        xlabel("Time t, s");
        legend("Location", "best");
        title(sprintf("Kp = %g, Kd = %g, Ki = %g", ...
            active_gains));
    end
end

%% Pre-filter to shape reference
choice = isequal(input("Apply prefilter? (y/n): ", "s"), "y");
if choice
    F_den = [Kd / Ki, Kp / Ki, 1];
else
    F_den = [0, 0, 1];
end
% My Simulink pre-filter uses F_den for denominator coefficients, using
% 1 / (c2 * s^2 + c1 * s + 1) convention
if F_den(end) == 0
    F_den(end) = 1;
else
    F_den = F_den ./ F_den(end);   % ensure last element being 1
end

F = tf(1, F_den);   % used by lab data generator

%% Stability Margins
L = C * G;
[Gm, Pm, Wcg, Wcp] = margin(L);
fprintf("GM = %g dB, PM = %g, Wcg = %g, Wcp = %g\n", ...
    mag2db(Gm), Pm, Wcg, Wcp);

% sensitivity investigation
figCount = figCount + 1;
figure(figCount);
ratios = [1, 0.5, 2];   % available ratios
for gainIndex = 1:3
    for ratioIndex = 1:3
        ratio = ratios(ratioIndex);
        active_gains = [Kp, Kd, Ki];
        active_gains(gainIndex) = active_gains(gainIndex) .* ratio;
        % recalculate C for variation
        C_active = active_gains * [1; s / (tauD * s + 1); 1 / s];

        subplot(3, 3, (gainIndex - 1) * 3 + ratioIndex);
        margin(C_active * G);
        title(sprintf("Kp = %g, Kd = %g, Ki = %g", ...
            active_gains));
    end
end

%% Nonlinear Simulation
% FILL IN YOUR WORK BELOW: Add your controller to Simulink diagram and 
% generate plots for various reference commands.

% Set Simulation Parameters
NoiseVariance = 5e-5;          % Sensor noise variance, m^2
StepValue     = 0.004*gamma;    % Magnitude of step, V  
StepTime      =    5;           % Time when step input occurs, sec
h0 = s0;                        % Initial ball position, m
hdot0 = 0;                      % Initial ball velocity, m/s

% Select reference signal: Step Input
%  RefSignal=1 for  step input
%  RefSignal=2 for  squarewave input
%  RefSignal=3 for  staircase input
Tfs = [15, 60, 60];   % simulation time for all cases
for RefSignal = 1:3   % Index used by Reference Selector block
    % Simulate
    Tf = Tfs(RefSignal);
    sim('maglevClosedLoop',Tf);
    
    % Plot Results: Measurement in V
    figCount = figCount + 1;
    figure(figCount);
    plot(y.Time,y.Data);
    grid on;
    ylabel('Output y, V');
end
