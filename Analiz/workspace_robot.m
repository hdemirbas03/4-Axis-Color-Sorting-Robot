% ---------------------------------------------------------
% ROBOT ÇALIŞMA UZAYI (WORKSPACE) ANALİZİ
% ---------------------------------------------------------
clc; clear; close all;

% --- 1. ROBOT PARAMETRELERİ (mm) ---
d1 = 43.0;
a2 = 155.2;
a3 = 128.2;
a4 = 193.4;

% --- 2. TARAMA ARALIKLARI (Derece) ---
% Robotun fiziksel limitlerine göre tarama yapıyoruz
th1_vals = linspace(-160, 160, 25); % Taban
th2_vals = linspace(0, 130, 15);    % Omuz
th3_vals = linspace(20, 160, 15);   % Dirsek
phi_vals = linspace(-90, 0, 5);     % Bilek

% Verileri tutacak diziler
X = []; Y = []; Z = [];

% --- 3. HESAPLAMA DÖNGÜSÜ ---
fprintf('Çalışma uzayı hesaplanıyor, lütfen bekleyin...\n');
for t1 = deg2rad(th1_vals)
    for t2 = deg2rad(th2_vals)
        for t3 = deg2rad(th3_vals)
            for p = deg2rad(phi_vals)
                % İleri Kinematik Hesabı
                r2 = a2 * cos(t2);
                z2 = d1 + a2 * sin(t2);
                
                el_ang = t2 - (pi - t3); % Dirsek açısı düzeltmesi
                r3 = r2 + a3 * cos(el_ang);
                z3 = z2 + a3 * sin(el_ang);
                
                r4 = r3 + a4 * cos(p);
                z4 = z3 + a4 * sin(p);
                
                x = r4 * cos(t1);
                y = r4 * sin(t1);
                z = z4;
                
                X = [X, x]; Y = [Y, y]; Z = [Z, z];
            end
        end
    end
end

% --- 4. GÖRSELLEŞTİRME ---
figure('Name', 'Robot Calisma Uzayi', 'Color', 'white');
scatter3(X, Y, Z, 5, Z, 'filled'); % Renk Z yüksekliğine göre değişir
colormap(jet);
colorbar;
axis equal; grid on; rotate3d on;
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('Robot 4-Eksen Çalışma Uzayı (Workspace)');
view(45, 30); % Güzel bir açıdan bakış