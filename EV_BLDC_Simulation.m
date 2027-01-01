%% EV Engineering Lab: Moving EV Car + Spinning BLDC Motor Live Animation
clear; clc; close all;

% 1. EV BLDC Motor Parameters (72V Light EV)
R = 0.25;         % Phase resistance (Ohms)
L = 0.0008;       % Phase inductance (Henry)
Ke = 0.12;        % Back-EMF constant (V/(rad/s))
Kt = 0.12;        % Torque constant (N.m/A)
J = 0.005;        % Inertia (kg.m^2)
B = 0.001;        % Friction (N.m.s/rad)
P = 4;            % Number of poles
Vdc = 72;         % EV Battery Voltage (V)

gear_ratio = 4.5;
wheel_radius = 0.25;

% 2. Simulation Settings
dt = 1e-5;
t_end = 1.0;
t = 0:dt:t_end;
N = length(t);

% 3. Drive Cycle (Reference Speed & Road Load)
w_ref_rpm = zeros(1, N);
w_ref_rpm(t < 0.6) = 2000;     % Acceleration
w_ref_rpm(t >= 0.6) = 1200;    % Cruising
w_ref = w_ref_rpm * (2*pi/60);

TL = zeros(1, N);
TL(t < 0.3) = 2.0;             % Flat road
TL(t >= 0.3 & t < 0.7) = 8.0;  % Uphill climb
TL(t >= 0.7) = 3.0;            % Normal cruising

% 4. PI Controller
Kp = 0.8; Ki = 15; int_err = 0;

% 5. Pre-allocate Arrays
ia = zeros(1, N); ib = zeros(1, N); ic = zeros(1, N);
wm = zeros(1, N); theta_e = zeros(1, N); theta_m = zeros(1, N);
Te = zeros(1, N); P_mech = zeros(1, N);
sector = zeros(1, N);

% 6. Physics Simulation Loop
for k = 1:N-1
    ang = mod(theta_e(k), 2*pi);
    
    ea_shape = trap_emf(ang);
    eb_shape = trap_emf(mod(ang - 2*pi/3, 2*pi));
    ec_shape = trap_emf(mod(ang + 2*pi/3, 2*pi));
    
    ea = Ke * wm(k) * ea_shape;
    eb = Ke * wm(k) * eb_shape;
    ec = Ke * wm(k) * ec_shape;
    
    err = w_ref(k) - wm(k);
    int_err = int_err + err * dt;
    V_ctrl = max(min(Kp * err + Ki * int_err, Vdc), 0);
    
    [va, vb, vc, sec] = six_step_voltage(ang, V_ctrl);
    sector(k) = sec;
    
    vn = ((va - ea) + (vb - eb) + (vc - ec)) / 3;
    
    ia(k+1) = ia(k) + ((va - vn - ea - R*ia(k)) / L) * dt;
    ib(k+1) = ib(k) + ((vb - vn - eb - R*ib(k)) / L) * dt;
    ic(k+1) = ic(k) + ((vc - vn - ec - R*ic(k)) / L) * dt;
    
    Te(k) = Kt * (ea_shape*ia(k) + eb_shape*ib(k) + ec_shape*ic(k));
    P_mech(k) = Te(k) * wm(k);
    
    wm(k+1) = wm(k) + ((Te(k) - TL(k) - B*wm(k)) / J) * dt;
    theta_m(k+1) = theta_m(k) + wm(k) * dt;
    theta_e(k+1) = theta_e(k) + (P/2) * wm(k) * dt;
end

sector(N) = sector(N-1);
Te(N) = Te(N-1);
motor_rpm = wm * (60 / (2*pi));
vehicle_kmh = (wm / gear_ratio) * wheel_radius * 3.6;

fprintf('--- EV BLDC Lab Results Summary ---\n');
fprintf('Peak Power : %.2f kW | Max Speed : %.1f km/h | Max RPM : %.1f\n', ...
    max(P_mech)/1000, max(vehicle_kmh), max(motor_rpm));

%% 7. Live Animation Dashboard (Full Moving EV Car + Spinning BLDC Motor)
fig = figure('Name', 'EV BLDC Live Moving Car Simulation', ...
             'Color', [0.08 0.09 0.12], 'Position', [70 50 1180 680]);

% --- Panel A: Spinning BLDC Motor ---
ax1 = subplot(2,2,1);
set(ax1, 'Color', [0.12 0.14 0.18], 'XColor', 'w', 'YColor', 'w');
axis(ax1, [-1.5 1.5 -1.5 1.5]); axis(ax1, 'equal'); hold(ax1, 'on');
title(ax1, '3-Phase BLDC Motor (6-Step Commutation)', 'Color', 'w', 'FontSize', 12);

th_ring = linspace(0, 2*pi, 100);
plot(ax1, 1.25*cos(th_ring), 1.25*sin(th_ring), 'Color', [0.6 0.6 0.6], 'LineWidth', 3);

ang_coil = [pi/2, pi/2 - 2*pi/3, pi/2 + 2*pi/3, pi/2 + pi, pi/2 - 2*pi/3 + pi, pi/2 + 2*pi/3 + pi];
lbl_coil = {'A+', 'B+', 'C+', 'A-', 'B-', 'C-'};
h_coils = gobjects(1, 6);
for c = 1:6
    h_coils(c) = plot(ax1, cos(ang_coil(c)), sin(ang_coil(c)), 'o', ...
        'MarkerSize', 18, 'MarkerFaceColor', [0.25 0.25 0.3], 'MarkerEdgeColor', 'w');
    text(ax1, 1.38*cos(ang_coil(c)), 1.38*sin(ang_coil(c)), lbl_coil{c}, ...
        'Color', 'w', 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
end

fill(ax1, 0.55*cos(th_ring), 0.55*sin(th_ring), [0.2 0.22 0.26], 'EdgeColor', 'w');
h_rotor_N = plot(ax1, [0 0], [0 0.55], 'r-', 'LineWidth', 6);
h_rotor_S = plot(ax1, [0 0], [0 -0.55], 'b-', 'LineWidth', 6);
plot(ax1, 0, 0, 'wo', 'MarkerSize', 8, 'MarkerFaceColor', 'w');

% --- Panel B: EV Car Actually Driving Left-to-Right ---
ax2 = subplot(2,2,2);
set(ax2, 'Color', [0.12 0.14 0.18], 'XColor', 'w', 'YColor', 'w');
road_len = 14;
axis(ax2, [0 road_len -0.6 3.8]); hold(ax2, 'on');
title(ax2, 'Live EV Car Driving Animation', 'Color', 'w', 'FontSize', 12);

% Road & Fixed Lane Markers
plot(ax2, [0 road_len], [0 0], 'Color', [0.55 0.55 0.55], 'LineWidth', 5);
plot(ax2, 0.5:1.5:road_len, zeros(1, length(0.5:1.5:road_len))-0.18, 'y_', 'MarkerSize', 18, 'LineWidth', 2);

% EV Car Parts (initialized at x = 0)
car_x = 0;
h_body = rectangle(ax2, 'Position', [car_x, 0.45, 3.0, 0.72], 'Curvature', 0.2, ...
    'FaceColor', [0.85 0.12 0.12], 'EdgeColor', 'w', 'LineWidth', 1.5);
h_cabin = rectangle(ax2, 'Position', [car_x+0.55, 1.12, 1.7, 0.52], 'Curvature', 0.3, ...
    'FaceColor', [0.2 0.6 0.9], 'EdgeColor', 'w', 'LineWidth', 1.2);
% Headlight beam
h_light = plot(ax2, [car_x+3.0, car_x+3.8], [0.85, 0.75], 'y-', 'LineWidth', 4);

w_r = 0.38;
h_w1 = plot(ax2, car_x+0.65 + w_r*cos(th_ring), w_r + w_r*sin(th_ring), 'w-', 'LineWidth', 3);
h_w2 = plot(ax2, car_x+2.35 + w_r*cos(th_ring), w_r + w_r*sin(th_ring), 'w-', 'LineWidth', 3);
h_spoke1 = plot(ax2, [0 0], [0 0], 'y-', 'LineWidth', 2);
h_spoke2 = plot(ax2, [0 0], [0 0], 'y-', 'LineWidth', 2);

h_txt = text(ax2, 0.3, 3.1, '', 'Color', 'c', 'FontSize', 11, 'FontWeight', 'bold');
h_road_txt = text(ax2, 8.2, 3.1, '', 'Color', 'g', 'FontSize', 11, 'FontWeight', 'bold');

% --- Panel C: Live Speed Graph ---
ax3 = subplot(2,2,3);
set(ax3, 'Color', [0.12 0.14 0.18], 'XColor', 'w', 'YColor', 'w', 'GridColor', [0.4 0.4 0.4]);
hold(ax3, 'on'); grid(ax3, 'on');
xlim(ax3, [0 t_end]); ylim(ax3, [0 2500]);
plot(ax3, t, w_ref_rpm, 'r--', 'LineWidth', 1.2);
h_spd_line = animatedline(ax3, 'Color', 'c', 'LineWidth', 1.8);
title(ax3, 'Motor Speed (RPM)', 'Color', 'w'); xlabel(ax3, 'Time (s)', 'Color', 'w'); ylabel(ax3, 'RPM', 'Color', 'w');

% --- Panel D: Live Torque Graph ---
ax4 = subplot(2,2,4);
set(ax4, 'Color', [0.12 0.14 0.18], 'XColor', 'w', 'YColor', 'w', 'GridColor', [0.4 0.4 0.4]);
hold(ax4, 'on'); grid(ax4, 'on');
xlim(ax4, [0 t_end]); ylim(ax4, [0 25]);
plot(ax4, t, TL, 'y--', 'LineWidth', 1.2);
h_trq_line = animatedline(ax4, 'Color', 'm', 'LineWidth', 1.8);
title(ax4, 'Torque (Te vs Road Load)', 'Color', 'w'); xlabel(ax4, 'Time (s)', 'Color', 'w'); ylabel(ax4, 'N.m', 'Color', 'w');

% --- Playback Loop ---
step = 600; % Smooth playback speed
dist = 0;
for k = 1:step:N
    if ~isvalid(fig), break; end
    
    % 1. Spin BLDC Rotor
    ang_r = theta_m(k) * 0.25;
    set(h_rotor_N, 'XData', [0 0.55*cos(ang_r)], 'YData', [0 0.55*sin(ang_r)]);
    set(h_rotor_S, 'XData', [0 -0.55*cos(ang_r)], 'YData', [0 -0.55*sin(ang_r)]);
    
    % 2. Energize Stator Coils (6-step commutation)
    for c = 1:6
        set(h_coils(c), 'MarkerFaceColor', [0.25 0.25 0.3]);
    end
    switch sector(k)
        case 1, set(h_coils(1), 'MarkerFaceColor', 'g'); set(h_coils(5), 'MarkerFaceColor', 'r');
        case 2, set(h_coils(1), 'MarkerFaceColor', 'g'); set(h_coils(6), 'MarkerFaceColor', 'r');
        case 3, set(h_coils(2), 'MarkerFaceColor', 'g'); set(h_coils(6), 'MarkerFaceColor', 'r');
        case 4, set(h_coils(2), 'MarkerFaceColor', 'g'); set(h_coils(4), 'MarkerFaceColor', 'r');
        case 5, set(h_coils(3), 'MarkerFaceColor', 'g'); set(h_coils(4), 'MarkerFaceColor', 'r');
        case 6, set(h_coils(3), 'MarkerFaceColor', 'g'); set(h_coils(5), 'MarkerFaceColor', 'r');
    end
    
    % 3. Move EV Car Forward (Left -> Right, loops smoothly)
    dist = dist + (vehicle_kmh(k) * 0.012);
    car_x = mod(dist, road_len + 3.0) - 3.0;
    
    set(h_body, 'Position', [car_x, 0.45, 3.0, 0.72]);
    set(h_cabin, 'Position', [car_x+0.55, 1.12, 1.7, 0.52]);
    set(h_light, 'XData', [car_x+3.0, car_x+3.8], 'YData', [0.85, 0.75]);
    
    w1_x = car_x + 0.65;
    w2_x = car_x + 2.35;
    set(h_w1, 'XData', w1_x + w_r*cos(th_ring), 'YData', w_r + w_r*sin(th_ring));
    set(h_w2, 'XData', w2_x + w_r*cos(th_ring), 'YData', w_r + w_r*sin(th_ring));
    
    ang_w = -dist * 2.6;
    set(h_spoke1, 'XData', [w1_x - 0.34*cos(ang_w), w1_x + 0.34*cos(ang_w)], ...
                  'YData', [w_r - 0.34*sin(ang_w), w_r + 0.34*sin(ang_w)]);
    set(h_spoke2, 'XData', [w2_x - 0.34*cos(ang_w), w2_x + 0.34*cos(ang_w)], ...
                  'YData', [w_r - 0.34*sin(ang_w), w_r + 0.34*sin(ang_w)]);
    
    % 4. Update HUD Text & Live Graphs
    set(h_txt, 'String', sprintf('Speed: %.1f km/h | %.0f RPM\nPower: %.2f kW | Time: %.2f s', ...
        vehicle_kmh(k), motor_rpm(k), P_mech(k)/1000, t(k)));
    
    if t(k) >= 0.3 && t(k) < 0.7
        set(h_road_txt, 'String', 'ROAD: UPHILL (8 N.m)', 'Color', 'r');
    else
        set(h_road_txt, 'String', 'ROAD: FLAT / NORMAL', 'Color', 'g');
    end
    
    addpoints(h_spd_line, t(k), motor_rpm(k));
    addpoints(h_trq_line, t(k), Te(k));
    
    drawnow limitrate;
end

%% --- Helper Functions ---
function s = trap_emf(ang)
    if ang < pi/6, s = ang / (pi/6);
    elseif ang < 5*pi/6, s = 1;
    elseif ang < 7*pi/6, s = 1 - 2*(ang - 5*pi/6)/(pi/3);
    elseif ang < 11*pi/6, s = -1;
    else, s = -1 + (ang - 11*pi/6)/(pi/6);
    end
end

function [va, vb, vc, sec] = six_step_voltage(ang, V)
    if ang < pi/3,         va = V;   vb = 0;   vc = V/2; sec = 1;
    elseif ang < 2*pi/3,   va = V;   vb = V/2; vc = 0;   sec = 2;
    elseif ang < pi,       va = V/2; vb = V;   vc = 0;   sec = 3;
    elseif ang < 4*pi/3,   va = 0;   vb = V;   vc = V/2; sec = 4;
    elseif ang < 5*pi/3,   va = 0;   vb = V/2; vc = V;   sec = 5;
    else,                  va = V/2; vb = 0;   vc = V;   sec = 6;
    end
end
