%% Offset-Pocket Bellow Actuator (17 Nm Target)
clear; clc; close all;

% --- parameters ---
N = 5;              % num cells
delta = 6e-3;       % pocket offset in m (6mm)
w = 40e-3;          % width (40mm)
h_def = 35e-3;      % deflated height
t_wall = 0.4e-3;    % wall thickness (TPU)
L_pitch = 55e-3;    % pitch along strip
r_arm = 30e-3;      % moment arm

E_tpu = 10e6;       % TPU youngs modulus 

% pressures
P_max = 5e5;        % max test pressure 5 bar
P_op = 3.5e5;       % operating pressure 3.5 bar

disp('Starting simulation for 17 Nm target...');
fprintf('Cells: %d | Op Pressure: %.1f bar\n\n', N, P_op/1e5);

%% Math & Kinematics
% sweep pressure up to operating
P_vec = linspace(0, P_op, 300);    

% stretch and geometry updates based on hoop stress
sigma_h = P_vec .* h_def ./ (2 * t_wall);
eps_h = sigma_h ./ E_tpu;
h_P = h_def .* (1 + eps_h);
delta_P = delta .* (1 + eps_h * 0.5);

% calc volume change
V0_cell = w * h_def * L_pitch;
V_cell = w .* h_P .* L_pitch;
DeltaV_total = N .* (V_cell - V0_cell); 

% angles
dtheta_P = atan2(delta_P, L_pitch);
theta_total = N .* dtheta_P;            
theta_deg = rad2deg(theta_total);     

% torque calc
A_eff_P = w .* (h_P + delta_P);
alpha_P = atan2(delta_P, h_P);
tau = P_vec .* A_eff_P .* r_arm .* N .* sin(alpha_P);

% disp(max(tau)); % debug check

%% 2x2 Performance Plots
fig1 = figure('Name', 'Actuator Perf', 'Color', 'w', 'Position', [50 50 1000 800]);
tiledlayout(2,2, 'TileSpacing', 'compact');

% 1. Torque vs Pressure
nexttile;
plot(P_vec/1e5, tau, 'b-', 'LineWidth', 2);
xlabel('Pressure [bar]'); ylabel('Torque [Nm]');
title('Torque vs Pressure'); grid on;
yline(17, '--r', 'Target (17 Nm)', 'LabelHorizontalAlignment', 'left');

% 2. Torque vs Volume
nexttile;
plot(DeltaV_total*1e6, tau, 'g-', 'LineWidth', 2);
xlabel('Total \Delta Volume [mL]'); ylabel('Torque [Nm]');
title('Torque vs Volume'); grid on;

% 3. Deflection vs Pressure
nexttile;
plot(P_vec/1e5, theta_deg, 'm-', 'LineWidth', 2);
xlabel('Pressure [bar]'); ylabel('Deflection Angle [deg]');
title('Deflection vs Pressure'); grid on;

% 4. Torque vs Angle
nexttile;
plot(theta_deg, tau, 'k-', 'LineWidth', 2);
xlabel('Deflection Angle [deg]'); ylabel('Torque [Nm]');
title('Torque vs Angle'); grid on;

%% Spatial Deflection Map (showing actual bending shape)
% plot a few pressure levels to see how it curves
P_levels = [0.5e5, 1e5, 2e5, 3.5e5];
colors = [0.8 0.8 1; 0.5 0.7 1; 0.2 0.5 1; 0 0.4 0.9];

fig2 = figure('Name', 'Bending Shape', 'Color', 'w', 'Position', [100 150 700 550]);
hold on; grid on; axis equal; box on;

for i = 1:length(P_levels)
    P_cur = P_levels(i);
    
    % recalculate shape for this specific pressure
    sig_cur = P_cur * h_def / (2*t_wall);
    eps_cur = sig_cur / E_tpu;
    delt_cur = delta * (1 + eps_cur*0.5);
    dtheta = atan2(delt_cur, L_pitch);
    
    x = zeros(1, N+1); y = zeros(1, N+1);
    theta_strip = 0;
    
    % build the curve cell by cell
    for j = 1:N
        theta_strip = theta_strip + dtheta;
        x(j+1) = x(j) + L_pitch * cos(theta_strip);
        y(j+1) = y(j) + L_pitch * sin(theta_strip);
    end
    
    lbl = sprintf('%.1f bar', P_cur/1e5);
    plot(x*1000, y*1000, 'o-', 'Color', colors(i,:), 'LineWidth', 2, ...
        'MarkerFaceColor', colors(i,:), 'DisplayName', lbl);
        
    text(x(end)*1000+5, y(end)*1000, sprintf('%.0f°', rad2deg(N*dtheta)), ...
        'Color', colors(i,:), 'FontWeight', 'bold');
end

% draw the moment arm ref
theta_ref = linspace(0, 2*pi, 100);
plot(r_arm*1000*cos(theta_ref), r_arm*1000*sin(theta_ref), 'k--', 'HandleVisibility', 'off');
scatter(0, 0, 100, 'k', 'filled', 'DisplayName', 'Elbow joint');
xlabel('x [mm]'); ylabel('y [mm]');
title('Strip Deflection Profile'); legend('Location', 'northwest'); xlim([-20 500]);

%% Animation Generation
% inflates to P_op, holds for a bit, then deflates
fig3 = figure('Name', 'Animation', 'Color', 'w', 'Position', [200 100 1400 600]);
cycle_P = [linspace(0, P_op, 30), ones(1,20)*P_op, linspace(P_op, 0, 30)];

torque_trace = zeros(1, length(cycle_P));
angle_trace = zeros(1, length(cycle_P));

gif_file = 'bellow_animation_17Nm.gif';
disp('Generating gif... this might take a second');

for f = 1:length(cycle_P)
    clf(fig3);
    tiledlayout(fig3, 1, 3, 'TileSpacing', 'compact');
    
    P_cur = cycle_P(f);
    
    % current state math
    sig_a = max(P_cur,0) * h_def / (2*t_wall);
    eps_a = sig_a / E_tpu;
    h_a = h_def * (1 + eps_a);
    delt_a = delta * (1 + eps_a*0.5);
    A_a = w * (h_a + delt_a);
    al_a = atan2(delt_a, h_a);
    
    torque_trace(f) = P_cur * A_a * r_arm * N * sin(al_a);
    dtheta_a = atan2(delt_a, L_pitch);
    angle_trace(f) = N * dtheta_a;
    
    % --- Left panel: Cross section ---
    ax1 = nexttile;
    bx = [-w*500, w*500, w*500, -w*500];
    by = [0, 0, h_a*1000, h_a*1000 + delt_a*1000];
    patch(ax1, bx, by, [0.5 0.7 1], 'EdgeColor', [0.1 0.3 0.8], 'LineWidth', 2, 'FaceAlpha', 0.6);
    hold(ax1,'on');
    line(ax1, [-w*500, w*500], [0, 0], 'Color', 'k', 'LineWidth', 2); % base
    line(ax1, [-w*500, w*500], [h_def*1000, h_def*1000], 'Color', [.5 .5 .5], 'LineStyle', '--');
    
    if P_cur > 0.1e5
        text(ax1, 5, h_a*500, sprintf('%.1f bar', P_cur/1e5), 'Color', 'r', 'FontWeight', 'bold');
    end
    xlabel('Width [mm]'); ylabel('Height [mm]');
    title(sprintf('Cross-Section (h=%.1fmm, \\delta=%.1fmm)', h_a*1000, delt_a*1000));
    axis(ax1, [-w*600 w*600+10 -5 80]); grid(ax1,'on'); box(ax1,'on');
    
    % --- Middle panel: Strip Bending ---
    ax2 = nexttile;
    xs = zeros(1, N+1); ys = zeros(1, N+1);
    theta_s = 0;
    for ci = 1:N
        theta_s = theta_s + dtheta_a;
        xs(ci+1) = xs(ci) + L_pitch*1000 * cos(theta_s);
        ys(ci+1) = ys(ci) + L_pitch*1000 * sin(theta_s);
    end
    plot(ax2, xs, ys, 'k-', 'LineWidth', 3); hold(ax2,'on');
    
    % color cells based on how close we are to target torque
    tau_frac = min((P_cur * A_a * r_arm * sin(al_a)) / 17, 1);
    c_color = [tau_frac*0.3, tau_frac*0.5, 1-tau_frac*0.3];
    
    for ci = 1:N
        xm = (xs(ci)+xs(ci+1))/2;
        ym = (ys(ci)+ys(ci+1))/2;
        scatter(ax2, xm, ym, 150, c_color, 'filled', 'MarkerEdgeColor', 'k');
    end
    
    % joint ref
    plot(ax2, r_arm*1000*cos(theta_ref), r_arm*1000*sin(theta_ref), 'k--');
    scatter(ax2, 0, 0, 100, 'k', 'filled');
    axis(ax2, 'equal'); xlim([-20, 500]); ylim([-20, 300]);
    xlabel('x [mm]'); ylabel('y [mm]');
    title(sprintf('Bending Profile (\\theta=%.1f°)', rad2deg(angle_trace(f)))); grid on;
    
    % --- Right panel: Torque tracker ---
    ax3 = nexttile;
    valid = angle_trace(1:f) > 0 | torque_trace(1:f) > 0;
    if sum(valid) > 1
        scatter(ax3, rad2deg(angle_trace(1:f)), torque_trace(1:f), 15, linspace(0,1,f)', 'filled', 'MarkerFaceAlpha', 0.5);
        colormap(ax3, 'cool');
    end
    hold(ax3,'on');
    scatter(ax3, rad2deg(angle_trace(f)), torque_trace(f), 100, 'r', 'filled');
    yline(ax3, 17, '--m', 'Target 17 Nm');
    xlabel('Angle [deg]'); ylabel('Torque [Nm]');
    title(sprintf('Torque Output: %.1f Nm', torque_trace(f)));
    xlim([0,100]); ylim([0,25]); grid on; box on;
    
    drawnow;
    
    % save frame
    frame = getframe(fig3);
    img = frame2im(frame);
    [imgI, imgCmap] = rgb2ind(img, 256);
    if f == 1
        imwrite(imgI, imgCmap, gif_file, 'gif', 'LoopCount', 0, 'DelayTime', 0.05);
    else
        imwrite(imgI, imgCmap, gif_file, 'gif', 'WriteMode', 'append', 'DelayTime', 0.05);
    end
end
disp('Done!');
