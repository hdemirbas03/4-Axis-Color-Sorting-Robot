% -------------------------------------------------------------------------
% ROBOT KOLU KİNEMATİK ANALİZ RAPORU
% Ters Kinematik Doğrulaması ve İleri Kinematik Sağlaması
% -------------------------------------------------------------------------

clear all; close all; clc;

%% 1. ROBOT PARAMETRELERİ (Denavit-Hartenberg)
% Birimler: mm, Derece
L_Base = 43.0;    % d1
L_Omuz = 155.2;   % a2
L_Dirsek = 128.2; % a3
L_Bilek = 193.4;  % a4

% d2 ve d3 ofsetleri birbirini götürdüğü için düzlemsel model kullanıyoruz.
fprintf('Robot Parametreleri Yüklendi.\n');
fprintf('Taban: %.1f, Omuz: %.1f, Dirsek: %.1f, Bilek: %.1f mm\n\n', L_Base, L_Omuz, L_Dirsek, L_Bilek);

%% 2. HEDEF NOKTA TANIMLAMA (Test Senaryosu)
% Raporda kullanılacak örnek hedef noktası
P_hedef = [300, 100, 200]; % X=300, Y=100, Z=200
Gripper_Aci = 0;           % Yere paralel olsun (0 derece)

fprintf('--- HEDEF NOKTA ---\n');
fprintf('X: %.2f mm\n', P_hedef(1));
fprintf('Y: %.2f mm\n', P_hedef(2));
fprintf('Z: %.2f mm\n', P_hedef(3));

%% 3. TERS KİNEMATİK HESABI (Geometrik Yöntem)

% Adım 1: Taban Açısı
theta1 = atan2(P_hedef(2), P_hedef(1));

% Adım 2: Düzleme İndirgeme
r = sqrt(P_hedef(1)^2 + P_hedef(2)^2);
z_arm = P_hedef(3) - L_Base;

% Adım 3: Bilek Merkezi (Wrist Center)
phi = deg2rad(Gripper_Aci);
rw = r - L_Bilek * cos(phi);
zw = z_arm - L_Bilek * sin(phi);

% Adım 4: Kosinüs Teoremi
C = sqrt(rw^2 + zw^2); % Hipotenüs

% Dirsek Açısı (Theta 3)
cos_t3 = (L_Omuz^2 + L_Dirsek^2 - C^2) / (2 * L_Omuz * L_Dirsek);
theta3_ic = acos(cos_t3);
theta3 = pi - theta3_ic; % Elbow Up

% Omuz Açısı (Theta 2)
alpha = atan2(zw, rw);
cos_beta = (L_Omuz^2 + C^2 - L_Dirsek^2) / (2 * L_Omuz * C);
beta = acos(cos_beta);
theta2 = alpha + beta;

% Bilek Açısı (Theta 4)
theta4 = phi - theta2 - theta3;

% Dereceye Çevir
t1_deg = rad2deg(theta1);
t2_deg = rad2deg(theta2);
t3_deg = rad2deg(theta3);
t4_deg = rad2deg(theta4);

fprintf('\n--- HESAPLANAN MOTOR AÇILARI ---\n');
fprintf('Theta 1 (Taban) : %.2f Derece\n', t1_deg);
fprintf('Theta 2 (Omuz)  : %.2f Derece\n', t2_deg);
fprintf('Theta 3 (Dirsek) : %.2f Derece\n', t3_deg);
fprintf('Theta 4 (Bilek)  : %.2f Derece\n', t4_deg);

%% 4. SAĞLAMA (İLERİ KİNEMATİK)
% Bulduğumuz açıları formüle koyup, hedef noktaya geri dönüyor muyuz?

% Radyanları kullanıyoruz
c1=cos(theta1); s1=sin(theta1);
c2=cos(theta2); s2=sin(theta2);
c23=cos(theta2+theta3); s23=sin(theta2+theta3);
c234=cos(theta2+theta3+theta4); s234=sin(theta2+theta3+theta4);

% Düzlemsel İleri Kinematik Formülleri
r_check = L_Omuzc2 + L_Dirsekc23 + L_Bilekc234;
z_check = L_Base + L_Omuzs2 + L_Dirseks23 + L_Bileks234;

Px_check = r_check * c1;
Py_check = r_check * s1;
Pz_check = z_check;

fprintf('\n--- SAĞLAMA SONUCU (Robot Nereye Gitti?) ---\n');
fprintf('X: %.2f (Hata: %.4f)\n', Px_check, abs(Px_check - P_hedef(1)));
fprintf('Y: %.2f (Hata: %.4f)\n', Py_check, abs(Py_check - P_hedef(2)));
fprintf('Z: %.2f (Hata: %.4f)\n', Pz_check, abs(Pz_check - P_hedef(3)));

if abs(Pz_check - P_hedef(3)) < 1
disp('>> SONUÇ: BAŞARILI. Kinematik model doğru.');
else
disp('>> SONUÇ: HATA. Modelde sapma var.');
end