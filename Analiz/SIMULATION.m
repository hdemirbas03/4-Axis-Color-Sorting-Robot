% ---------------------------------------------------------
% 4-Eksenli Robot Kolu Kinematik Simülasyonu (SONSUZ DÖNGÜ MODU)
% Hazırlayan: Hacının Yeri (AI Assistant)
% ---------------------------------------------------------
clc; clear; close all;

% --- 1. ROBOT PARAMETRELERİ (mm cinsinden) ---
global d1 a2 a3 a4
d1 = 43.0;    % Taban Yüksekliği
a2 = 155.2;   % Omuz
a3 = 128.2;   % Dirsek
a4 = 193.4;   % Gripper

% --- 2. HEDEF NOKTALAR VE SENARYO ---
hedefler = {
    'BAŞLANGIÇ', [219, 0, 55],    -50;
    
    % --- 1. TUR ---
    'HAZNE',     [283, 0, -65],   -60;  % Al
    'HOME',      [219, 0, 55],    -50;  % Yüksel
    'KUTU 1',    [193, -88, -16], -75;  % Bırak
    'HOME',      [219, 0, 55],    -50;  % Dön
    
    % --- 2. TUR ---
    'HAZNE',     [283, 0, -65],   -60;  
    'HOME',      [219, 0, 55],    -50;  
    'KUTU 2',    [193, 88, -16],  -75;  
    'HOME',      [219, 0, 55],    -50;  
    
    % --- 3. TUR ---
    'HAZNE',     [283, 0, -65],   -60;  
    'HOME',      [219, 0, 55],    -50;  
    'KUTU 3',    [93, 74, -16],   -90;  
    'HOME',      [219, 0, 55],    -50;  
    
    % --- 4. TUR ---
    'HAZNE',     [283, 0, -65],   -60;  
    'HOME',      [219, 0, 55],    -50;  
    'KUTU 4',    [93, -74, -16],  -90;  
    'HOME',      [219, 0, 55],    -50;  
};

% --- 3. SİMÜLASYON AYARLARI ---
f = figure('Name', 'Robot Fabrika Döngüsü (SONSUZ)', 'Color', 'white', 'Position', [100 100 1200 800]);
grid on; axis equal; hold on;
rotate3d on; 
view(135, 30); 

xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
xlim([-150 450]); ylim([-300 300]); zlim([-150 450]);

% Zemin ve Çevre
[X_grid, Y_grid] = meshgrid(-150:50:450, -300:50:300);
Z_grid = ones(size(X_grid)) * -66; 
mesh(X_grid, Y_grid, Z_grid, 'EdgeColor', [0.8 0.8 0.8], 'FaceAlpha', 0);
text(283, 0, -65, '  HAZNE', 'FontSize', 8, 'Color', 'b');
plot3([0,0], [0,0], [0, d1], 'k-', 'LineWidth', 8); 

% Kutular
for k = 1:size(hedefler, 1)
    if contains(hedefler{k,1}, 'KUTU')
        c = hedefler{k,2};
        plot3([c(1) c(1)], [c(2) c(2)], [-66 -16], 'r:', 'LineWidth', 2);
        plot3(c(1), c(2), -66, 'rs', 'MarkerSize', 10, 'LineWidth', 2);
    end
end

% --- ROBOT GRAFİK NESNELERİ ---
h_robot = plot3([0], [0], [0], 'b-o', 'LineWidth', 5, 'MarkerSize', 8, 'MarkerFaceColor', 'y');
h_shadow = plot3([0], [0], [0], 'Color', [0.7 0.7 0.7], 'LineWidth', 3);
h_path = plot3([0], [0], [0], 'm-', 'LineWidth', 1);
h_target = plot3([0], [0], [0], 'rp', 'MarkerSize', 12, 'MarkerFaceColor', 'r');
title_handle = title('');

% --- BAŞLANGIÇ AYARLARI ---
path_x = []; path_y = []; path_z = [];
current_pos = hedefler{1, 2};
current_phi = hedefler{1, 3};
[num_steps, ~] = size(hedefler);

fprintf('Simülasyon Başlatılıyor...\n');
fprintf('4 Saniye bekleniyor (Sunum Girişi İçin)...\n');
pause(4); % İlk açılışta bekler

cycle_count = 1;

% --- 4. SONSUZ DÖNGÜ (WHILE TRUE) ---
while true
    fprintf('>>> DÖNGÜ %d BAŞLIYOR <<<\n', cycle_count);
    
    for i = 1:num_steps
        % Eğer figür kapatılırsa döngüyü kır (Hata vermemesi için)
        if ~isvalid(f), break; end
        
        target_name = hedefler{i, 1};
        coords = hedefler{i, 2};
        phi_deg = hedefler{i, 3};
        
        steps = 40; % Hız ayarı (Düşürürsen hızlanır)
        
        % Yörünge Oluşturma
        X_traj = linspace(current_pos(1), coords(1), steps);
        Y_traj = linspace(current_pos(2), coords(2), steps);
        Z_traj = linspace(current_pos(3), coords(3), steps);
        Phi_traj = linspace(current_phi, phi_deg, steps);
        
        set(h_target, 'XData', coords(1), 'YData', coords(2), 'ZData', coords(3));
        
        for s = 1:steps
            if ~isvalid(f), break; end
            
            x = X_traj(s); y = Y_traj(s); z = Z_traj(s); phi = Phi_traj(s);
            set(title_handle, 'String', sprintf('Tur: %d\nHedef: %s\nKonum: [%.0f, %.0f, %.0f]', cycle_count, target_name, x, y, z));
            
            [th1, th2, th3, success] = IK_Calculate(x, y, z, phi);
            
            if success
                [J0, J1, J2, J3, J4] = FK_Joints(th1, th2, th3, phi);
                
                rx = [J0(1) J1(1) J2(1) J3(1) J4(1)];
                ry = [J0(2) J1(2) J2(2) J3(2) J4(2)];
                rz = [J0(3) J1(3) J2(3) J3(3) J4(3)];
                
                set(h_robot, 'XData', rx, 'YData', ry, 'ZData', rz);
                set(h_shadow, 'XData', rx, 'YData', ry, 'ZData', ones(size(rz))*-150);
                
                % İzi çok uzatmamak için son 500 noktayı tut (Performans için)
                path_x = [path_x, J4(1)]; path_y = [path_y, J4(2)]; path_z = [path_z, J4(3)];
                if length(path_x) > 500
                    path_x = path_x(end-500:end); 
                    path_y = path_y(end-500:end); 
                    path_z = path_z(end-500:end);
                end
                set(h_path, 'XData', path_x, 'YData', path_y, 'ZData', path_z);
                
                drawnow limitrate;
                pause(0.01);
            end
        end
        current_pos = coords;
        current_phi = phi_deg;
        pause(0.1); 
    end
    
    if ~isvalid(f), break; end
    cycle_count = cycle_count + 1;
    
    % Döngü bittiğinde yolu temizle (Yeni tur temiz başlasın)
    path_x = []; path_y = []; path_z = [];
    fprintf('Tur tamamlandı. Başa dönülüyor...\n');
    pause(1); % Tur bitince 1 saniye nefes al
end

% --- FONKSİYONLAR ---
function [theta1, theta2, theta3, success] = IK_Calculate(x, y, z, phi_deg)
    global d1 a2 a3 a4
    phi = deg2rad(phi_deg);
    success = true; theta1=0; theta2=0; theta3=0;
    
    theta1 = atan2(y, x);
    R = sqrt(x^2 + y^2);
    r_w = R - a4 * cos(phi);
    z_w = (z - d1) - a4 * sin(phi);
    C = sqrt(r_w^2 + z_w^2);
    
    if C > (a2 + a3), success = false; return; end
    
    cos_th3 = (a2^2 + a3^2 - C^2) / (2 * a2 * a3);
    cos_th3 = max(-1, min(1, cos_th3)); 
    theta3 = acos(cos_th3);
    
    alpha = atan2(z_w, r_w);
    cos_beta = (a2^2 + C^2 - a3^2) / (2 * a2 * C);
    cos_beta = max(-1, min(1, cos_beta));
    beta = acos(cos_beta);
    theta2 = alpha + beta; 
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