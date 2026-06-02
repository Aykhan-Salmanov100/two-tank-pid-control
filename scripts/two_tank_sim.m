% two_tank_sim.m
% ---------------------------------------------------------------------------
% Standalone reproduction of the nonlinear two-tank liquid-level model and its
% PID controller. This script does NOT require the Simulink models to run; it
% reimplements the same governing equations in plain MATLAB so the results are
% fully reproducible (also runs in GNU Octave).
%
% Plant (Torricelli / square-root outflow):
%   dh1/dt = ( Qin       - k1*sqrt(h1) ) / A1
%   dh2/dt = ( k1*sqrt(h1) - k2*sqrt(h2) ) / A2
%
% Run:  >> two_tank_sim
% ---------------------------------------------------------------------------

clear; clc; close all;

% ---- System parameters (match the Simulink models) ------------------------
p.A1 = 2.0;     % cross-sectional area of Tank 1 [m^2]
p.A2 = 1.5;     % cross-sectional area of Tank 2 [m^2]
p.k1 = 0.4;     % outflow coefficient of Tank 1
p.k2 = 0.3;     % outflow coefficient of Tank 2

% ---- Controller gains (final tuned values) --------------------------------
ctrl.Kp = 1.0;
ctrl.Ki = 0.5;
ctrl.Kd = 0.1;

setpoint = 1.0;     % desired level for Tank 1 [m]
Tend     = 60;      % simulation horizon [s]
dt       = 0.01;    % time step [s]

% ===========================================================================
% 1) Open-loop response to a constant inflow
% ===========================================================================
Qin_const = 0.6;
[t_ol, h_ol] = simulate(@(t,h) plant(t, h, Qin_const, p), [0 h0()], Tend, dt);

figure('Name','Open loop');
plot(t_ol, h_ol(:,1), 'LineWidth', 1.5); hold on;
plot(t_ol, h_ol(:,2), 'LineWidth', 1.5);
grid on; xlabel('Time [s]'); ylabel('Height [m]');
legend('h_1','h_2','Location','best');
title(sprintf('Open-loop response (constant Q_{in} = %.2f)', Qin_const));

% ===========================================================================
% 2) Closed-loop PID response
% ===========================================================================
[t_cl, h_cl, u_cl] = simulate_pid(p, ctrl, setpoint, Tend, dt);

figure('Name','Closed loop');
subplot(2,1,1);
plot(t_cl, h_cl(:,1), 'LineWidth', 1.5); hold on;
plot(t_cl, h_cl(:,2), 'LineWidth', 1.5);
yline(setpoint, '--', 'Set-point');
grid on; xlabel('Time [s]'); ylabel('Height [m]');
legend('h_1','h_2','Location','best');
title('PID-controlled response');
subplot(2,1,2);
plot(t_cl, u_cl, 'LineWidth', 1.5);
grid on; xlabel('Time [s]'); ylabel('Q_{in} (control effort)');
title('Control signal');

% ---- Simple performance metrics for Tank 1 --------------------------------
metrics = step_metrics(t_cl, h_cl(:,1), setpoint);
fprintf('\nTank 1 closed-loop performance:\n');
fprintf('  Overshoot     : %.1f %%\n', metrics.overshoot);
fprintf('  Settling time : %.1f s (2%% band)\n', metrics.settling);
fprintf('  Steady-state  : %.3f m (error %.3f m)\n', metrics.ss, setpoint - metrics.ss);

% ===========================================================================
% Local functions
% ===========================================================================
function h = h0()
    h = [0; 0];      % both tanks start empty
end

function dh = plant(~, h, Qin, p)
    h1 = max(h(1), 0); h2 = max(h(2), 0);   % guard sqrt of negatives
    dh = [ (Qin        - p.k1*sqrt(h1)) / p.A1;
           (p.k1*sqrt(h1) - p.k2*sqrt(h2)) / p.A2 ];
end

% Fixed-step RK4 integrator (no toolboxes required)
function [t, y] = simulate(odefun, y0row, Tend, dt)
    t = (0:dt:Tend)';
    y = zeros(numel(t), 2);
    y(1,:) = y0row(2:end);
    for i = 1:numel(t)-1
        yi = y(i,:)';
        k1 = odefun(t(i),        yi);
        k2 = odefun(t(i)+dt/2,   yi + dt/2*k1);
        k3 = odefun(t(i)+dt/2,   yi + dt/2*k2);
        k4 = odefun(t(i)+dt,     yi + dt*k3);
        y(i+1,:) = (yi + dt/6*(k1 + 2*k2 + 2*k3 + k4))';
    end
end

% Closed-loop simulation with a discrete PID controller
function [t, y, u] = simulate_pid(p, ctrl, setpoint, Tend, dt)
    t = (0:dt:Tend)';
    y = zeros(numel(t), 2);
    u = zeros(numel(t), 1);
    integ = 0; prev_e = setpoint - y(1,1);
    for i = 1:numel(t)-1
        e = setpoint - y(i,1);
        integ = integ + e*dt;
        deriv = (e - prev_e)/dt;
        Qin = ctrl.Kp*e + ctrl.Ki*integ + ctrl.Kd*deriv;
        Qin = max(Qin, 0);          % inflow cannot be negative
        u(i) = Qin;
        yi = y(i,:)';
        k1 = plant(t(i),      yi,            Qin, p);
        k2 = plant(t(i)+dt/2, yi + dt/2*k1,  Qin, p);
        k3 = plant(t(i)+dt/2, yi + dt/2*k2,  Qin, p);
        k4 = plant(t(i)+dt,   yi + dt*k3,    Qin, p);
        y(i+1,:) = (yi + dt/6*(k1 + 2*k2 + 2*k3 + k4))';
        prev_e = e;
    end
    u(end) = u(end-1);
end

function m = step_metrics(t, y, sp)
    m.ss = mean(y(t >= 0.9*t(end)));
    m.overshoot = max(0, (max(y) - sp)/sp*100);
    band = 0.02*sp;
    outside = find(abs(y - sp) > band, 1, 'last');
    if isempty(outside), m.settling = 0; else, m.settling = t(min(outside+1, numel(t))); end
end
