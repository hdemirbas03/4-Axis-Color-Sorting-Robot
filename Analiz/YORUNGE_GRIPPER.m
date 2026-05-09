% ---------------------------------------------------------
% ROBOT YÖRÜNGE İZİ (TRAJECTORY TRACE) ANALİZİ
% ---------------------------------------------------------
clc; clear; close all;

% Robot Parametreleri
global d1 a2 a3 a4
d1 = 43.0; a2 = 155.2; a3 = 128.2; a4 = 193.4;

% --- HEDEFLER ---
hedefler = {
    [219, 0, 55],    -50;  % Başlangıç
    [283, 0, -65],   -60;  % Hazne (AL)
    [219, 0, 55],    -50;  % Home
    [193, -88, -16], -75   % Kutu 1 (BIRAK)
};

% Veri toplama
path_x = []; path_y = []; path_z = [];

curr_pos = hedefler{1, 1};
curr_phi = hedefler{1, 2};

% --- SİMÜLASYON HESABI ---
for i = 2:size(hedefler, 1)
    target_pos = hedefler{i, 1};
    target_phi = hedefler{i, 2};
    
    steps = 50; % Çözünürlük
    
    % İnterpolasyon (Noktalar arası geçiş)
    X_traj = linspace(curr_pos(1), target_pos(1), steps);
    Y_traj = linspace(curr_pos(2), target_pos(2), steps);
    Z_traj = linspace(curr_pos(3), target_pos(3), steps);
    Phi_traj = linspace(curr_phi, target_phi, steps);
    
    for s = 1:steps
        [th1, th2, th3, success] = IK_Calculate(X_traj(s), Y_traj(s), Z_traj(s), Phi_traj(s));
        if success
            [~, ~, ~, ~, J4] = FK_Joints(th1, th2, th3, Phi_traj(s));
            path_x = [path_x, J4(1)];
            path_y = [path_y, J4(2)];
            path_z = [path_z, J4(3)];
        end
    end
    curr_pos = target_pos;
    curr_phi = target_phi;
end

% --- ÇİZİM ---
figure('Name', 'Yorunge Analizi', 'Color', 'white');
hold on; grid on; axis equal;
plot3(path_x, path_y, path_z, 'r-', 'LineWidth', 2.5); % Kırmızı İZ
plot3(path_x(1), path_y(1), path_z(1), 'go', 'MarkerSize', 10, 'LineWidth', 2); % Başlangıç
plot3(path_x(end), path_y(end), path_z(end), 'bs', 'MarkerSize', 10, 'LineWidth', 2); % Bitiş

% Zemin ve Referans
patch([-200 400 400 -200], [-300 -300 300 300], [-66 -66 -66 -66], [0.9 0.9 0.9], 'EdgeColor', 'none');
xlabel('X'); ylabel('Y'); zlabel('Z');
title('Uç İşlevci Hareket Yörüngesi (Trajectory)');
view(120, 30);
legend('Hareket Yörüngesi', 'Başlangıç', 'Hedef');

% --- YARDIMCI FONKSİYONLAR ---
function [theta1, theta2, theta3, success] = IK_Calculate(x, y, z, phi_deg)
    global d1 a2 a3 a4
    phi = deg2rad(phi_deg); success = true;
    theta1 = atan2(y, x);
    R = sqrt(x^2 + y^2);
    r_w = R - a4 * cos(phi); z_w = (z - d1) - a4 * sin(phi);
    C = sqrt(r_w^2 + z_w^2);
    if C > (a2 + a3), success = false; theta2=0; theta3=0; return; end
    cos_th3 = (a2^2 + a3^2 - C^2) / (2 * a2 * a3);
    theta3 = acos(max(-1, min(1, cos_th3)));
    alpha = atan2(z_w, r_w);
    cos_beta = (a2^2 + C^2 - a3^2) / (2 * a2 * C);
    theta2 = alpha + acos(max(-1, min(1, cos_beta)));
end

function [J0, J1, J2, J3, J4] = FK_Joints(th1, th2, th3, phi_deg)
    global d1 a2 a3 a4
    phi = deg2rad(phi_deg);
    J0=[0,0,0]; J1=[0,0,d1];
    r2=a2*cos(th2); z2=d1+a2*sin(th2); J2=[r2*cos(th1), r2*sin(th1), z2];
    el_ang = th2-(pi-th3);
    r3=r2+a3*cos(el_ang); z3=z2+a3*sin(el_ang); J3=[r3*cos(th1), r3*sin(th1), z3];
    r4=r3+a4*cos(phi); z4=z3+a4*sin(phi); J4=[r4*cos(th1), r4*sin(th1), z4];
end