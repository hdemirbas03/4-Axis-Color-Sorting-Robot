clear all
clc

% 1. Sembolik Değişkenleri Tanımla (Açılar)
syms q1 q2 q3 q4 real

% 2. Robotun Sabit Ölçülerini Tanımla (mm cinsinden)
% Senin tablodaki ve ölçtüğümüz değerler:
d1 = 43;     % Taban Yüksekliği
a1 = 0;      % Omuz kaçağı (Yok)
alp1 = pi/2; % 90 derece (Radyan cinsinden)

d2 = 45;     % Omuz Yanal Kaçıklık
a2 = 155.2;  % Omuz-Dirsek Arası (Humerus)
alp2 = 0;

d3 = -45;    % Dirsek Yanal Kaçıklık (Ters yönde olduğu için eksi)
a3 = 128.2;  % Dirsek-Bilek Arası (Forearm)
alp3 = 0;

d4 = 0;
a4 = 193.4;  % Bilek-Uç Arası (Gripper uzunluğu)
alp4 = 0;

% 3. Genel D-H Matris Fonksiyonu
% (Bu fonksiyonu aşağıda kullanacağız, her eklem için tek tek yazmaya gerek yok)
DH_Matrix = @(theta, alpha, a, d) [ ...
    cos(theta)  -sin(theta)*cos(alpha)   sin(theta)*sin(alpha)   a*cos(theta);
    sin(theta)   cos(theta)*cos(alpha)  -cos(theta)*sin(alpha)   a*sin(theta);
    0            sin(alpha)              cos(alpha)              d;
    0            0                       0                       1];

% 4. Her Eklem İçin Matrisleri Oluştur (A1, A2, A3, A4)
A1 = DH_Matrix(q1, alp1, a1, d1);
A2 = DH_Matrix(q2, alp2, a2, d2);
A3 = DH_Matrix(q3, alp3, a3, d3);
A4 = DH_Matrix(q4, alp4, a4, d4);

% 5. Büyük Çarpım! (Base'den End-Effector'a)
T04 = A1 * A2 * A3 * A4;

% Matrisi Sadeleştir (Daha okunaklı olsun)
T04 = simplify(T04);

% 6. Sonuçları Ekrana Yazdır
disp('--- T04 Dönüşüm Matrisi ---');
disp(T04);

disp('--- Uç Nokta Konumu (Px, Py, Pz) ---');
Px = T04(1,4);
Py = T04(2,4);
Pz = T04(3,4);

disp(['Px = ', char(Px)]);
disp(['Py = ', char(Py)]);
disp(['Pz = ', char(Pz)]);

% BONUS: Doğrulama (Sıfır Pozisyonu)
% Tüm açılar 0 iken robot nerede olmalı?
disp('--- q1=q2=q3=q4=0 iken Konum ---');
P_zero = subs(T04, {q1, q2, q3, q4}, {0, 0, 0, 0});
disp(P_zero(1:3, 4));