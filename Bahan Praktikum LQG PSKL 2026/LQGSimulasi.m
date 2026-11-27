% ============================================================
% PROGRAM 5: KONVERSI DISKRIT, TUNING GAIN LQG FULL STATE,
%            DAN STEP RESPONSE CLOSED LOOP (TWBR)
% State : X = [x; x_dot; theta_p; theta_p_dot]
% Output: Y = [x (encoder); theta_p (accel); theta_p_dot (gyro)]
% Referensi Model State Space : Sun Jun & Wan Minglun, "Modeling and
% Simulation for Self-balance System", ICDMA 2010                  
% By: Himawan W; Ghozy R; M.Akhmal H.
% Praktikum Sistem Kontrol Lanjut Gasal 2026
% Laboratorium Instrumentasi dan Kontrol
% Departemen Teknik Elektro dan Informatika
% Sekolah Vokasi Universitas Gadjah Mada
% ============================================================
clc; clear; close all;

% ---- STATE SPACE KONTINYU ----
% Silakan disesuaikan dengan hasil pemodelan state space di Week 12
A = [0  1    0        0; 
     0  0  -18.69141529   0;
     0  0    0        1;
     0  0  238.51896557   0];
B = [0; 149.12228716; 0; -1390.5342903];
% Kasusnya disini hanya tiga feedback diketahui dari MPU dan Encoder
% Maka kondisinya tidak memenuhi syarat fullstate feedback
C = [1 0 0 0;      % x dari encoder
     0 0 1 0;      % theta_p dari accelerometer
     0 0 0 1];     % theta_p_dot dari gyro 
D = zeros(size(C,1), 1);

% ---- KONVERSI KE DISKRIT ----
% Bisa disesuaikan hingga batas min/max daerah kerja frekuensi sampling dari mikro dan sensor
fs = 100;          % disamakan dengan program Arduino
Ts = 1/fs;
sys_d = c2d(ss(A, B, C, D), Ts, 'zoh');
[F, G, H, ~] = ssdata(sys_d);

% ---- TUNING LQR ----
Q_lqr = diag([1 1 20 2]);   % silakan divariasikan, bobot [x x_dot theta theta_dot]
R_lqr = 1;                         % silakan divariasikan, bobot torsi
k_lqr = dlqr(F, G, Q_lqr, R_lqr);

% ---- TUNING KALMAN ----
q = 0.01; % silakan divariasikan, kovarians noise proses (kecil = percaya model)
r = 0.1;  % silakan divariasikan, kovarians noise sensor (kecil = percaya sensor)
Qn = q * eye(4);
Rn = r * eye(3);
[P, ~, ~] = dare(F', H', Qn, Rn);
K = P * H' / (H * P * H' + Rn);
Fc = (eye(4) - K*H) * F;
Gc = (eye(4) - K*H) * G;

% ---- TAMPILKAN HASIL ----
disp('=== State Space Diskrit ===');
disp('F ='); disp(F);
disp('G ='); disp(G);
disp('H ='); disp(H);
disp('=== Gain LQR ===');
disp('k ='); disp(k_lqr);
disp('=== Gain Kalman ===');
disp('K ='); disp(K);
disp('Fc = (I - K*H)*F ='); disp(Fc);
disp('Gc = (I - K*H)*G ='); disp(Gc);

disp('Pole Open Loop:');
disp(eig(F));

disp('Pole Closed Loop LQR:');
disp(eig(F-G*k_lqr));

disp('Pole Estimator:');
disp(eig(Fc));

% ---- STEP RESPONSE CLOSED LOOP (setpoint x = 1 m) ----
% Kontrol dengan setpoint posisi: u = -k*xh + k(1)*x_ref
k1 = k_lqr(1);

% (1) LQR ideal: semua state terukur sempurna (full state feedback)
sys_lqr = ss(F - G*k_lqr, G*k1, eye(4), 0, Ts);

% (2) LQG: state diestimasi Kalman (state gabungan [x; xh])
Acl = [F - G*k_lqr*K*H,   -G*k_lqr*(Fc - Gc*k_lqr);
       K*H,                Fc - Gc*k_lqr];
Bcl = [G*k1*(1 - k_lqr*Gc);
       Gc*k1];
Ccl = [eye(4) zeros(4)];
sys_lqg = ss(Acl, Bcl, Ccl, 0, Ts);

nama = {'x (m)','x dot (m/s)','\theta_p (rad)','\theta_p dot (rad/s)'};
sys_lqr.OutputName = nama;
sys_lqg.OutputName = nama;

figure('Name','Step Response LQR vs LQG');
step(sys_lqr, 'b', sys_lqg, 'r--', 8);
legend('LQR (state ideal)', 'LQG (estimasi Kalman)');
title('Step Response Setpoint Posisi x = 1 m');
grid on;

% ---- INFORMASI STEP RESPONSE ----
S_lqr  = stepinfo(sys_lqr);      % hasil per state (4x1)
S_lqg  = stepinfo(sys_lqg);
ss_lqr = dcgain(sys_lqr);        % nilai steady state tiap state
ss_lqg = dcgain(sys_lqg);

nama_txt = {'x','x_dot','theta_p','theta_p_dot'};

% (a) Posisi x: output yang mengikuti setpoint 1 m
fprintf('\n===== STEP RESPONSE POSISI x (setpoint = 1 m) =====\n');
fprintf('%-22s %12s %12s\n', 'Parameter', 'LQR', 'LQG');
fprintf('%-22s %12.3f %12.3f\n', 'Rise time (s)',     S_lqr(1).RiseTime,     S_lqg(1).RiseTime);
fprintf('%-22s %12.3f %12.3f\n', 'Settling time (s)', S_lqr(1).SettlingTime, S_lqg(1).SettlingTime);
fprintf('%-22s %12.3f %12.3f\n', 'Overshoot (%)',     S_lqr(1).Overshoot,    S_lqg(1).Overshoot);
fprintf('%-22s %12.3f %12.3f\n', 'Undershoot (%)',    S_lqr(1).Undershoot,   S_lqg(1).Undershoot);
fprintf('%-22s %12.3f %12.3f\n', 'Peak',              S_lqr(1).Peak,         S_lqg(1).Peak);
fprintf('%-22s %12.3f %12.3f\n', 'Peak time (s)',     S_lqr(1).PeakTime,     S_lqg(1).PeakTime);
fprintf('%-22s %12.4f %12.4f\n', 'Steady state (m)',  ss_lqr(1),             ss_lqg(1));
fprintf('%-22s %12.4f %12.4f\n', 'Error steady state', 1 - ss_lqr(1),        1 - ss_lqg(1));

% (b) State lain: hanya bergerak sementara lalu kembali ke 0
fprintf('\n===== STATE LAIN (kembali ke 0) =====\n');
fprintf('%-12s %-6s %14s %12s %14s\n', 'State', '', 'Settling (s)', 'Peak', 'Steady state');
for i = 2:4
    fprintf('%-12s %-6s %14.3f %12.4f %14.4f\n', nama_txt{i}, 'LQR', ...
            S_lqr(i).SettlingTime, S_lqr(i).Peak, ss_lqr(i));
    fprintf('%-12s %-6s %14.3f %12.4f %14.4f\n', '',          'LQG', ...
            S_lqg(i).SettlingTime, S_lqg(i).Peak, ss_lqg(i));
end