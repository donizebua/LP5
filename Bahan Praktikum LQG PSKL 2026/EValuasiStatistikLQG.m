% ============================================================
% PROGRAM 7: EVALUASI DATA LQG DARI ARDUINO (HANYA MPU6050)
% Data   : lqg_theta_log.csv (hasil streamer Python)
% Kolom  : [theta_acc (deg), theta_kalman (deg), theta_dot (deg/s), u (N.m)]
% Tujuan : 1) Mengevaluasi noise sensor dan residual Kalman filter
%             (zero mean, variance, RMSE, distribusi Gaussian)
%          2) Mengevaluasi tujuan kontrol LQG: theta_p -> 0 (badan tegak)
% By: Himawan W; Ghozy R; M.Akhmal H.
% Praktikum Sistem Kontrol Lanjut Gasal 2026
% Laboratorium Instrumentasi dan Kontrol
% Departemen Teknik Elektro dan Informatika
% Sekolah Vokasi Universitas Gadjah Mada
% ============================================================
clc; clear; close all;

% ---- BACA DATA ----
% Membaca data CSV
data = csvread('lqg_theta_log.csv', 1, 0);

% Menghapus baris yang mengandung NaN
data = data(all(~isnan(data), 2), :);

Ts   = 0.01;                            % sama dengan fs = 100 Hz di Arduino
N    = size(data,1);
t    = (0:N-1)' * Ts;

theta_acc = data(:,1);    % y1: sudut dari accelerometer (deg)
theta_kf  = data(:,2);    % x_hat1: estimasi sudut Kalman filter (deg)
dtheta_kf = data(:,3);    % x_hat2: estimasi kecepatan sudut (deg/s)
u         = data(:,4);    % sinyal kontrol LQR (N.m)

% ---- 1. RESIDUAL KALMAN FILTER ----
% Jika Kalman filter optimal, residual bersifat zero mean dan berdistribusi Gaussian
res = theta_acc - theta_kf;

mu_res  = mean(res);
var_res = var(res);
std_res = std(res);

% ---- 2. NOISE SENSOR vs ESTIMASI ----
% Noise = simpangan terhadap rata-rata (paling tepat jika sensor diam)
n_acc = theta_acc - mean(theta_acc);
n_kf  = theta_kf  - mean(theta_kf);
var_acc = var(n_acc);
var_kf  = var(n_kf);

% Variance accelerometer dalam rad^2, dibandingkan dengan nilai r di Program 5
var_acc_rad = var_acc / 57.29^2;

% ---- 3. KINERJA KONTROL (setpoint theta = 0) ----
theta_ref  = 0;                                  % setpoint sudut (tegak)
mean_theta = mean(theta_kf);                     % bias sudut terhadap posisi tegak
mean_u     = mean(u);                            % bias torsi
rms_u      = sqrt(mean(u.^2));                   % control effort rata-rata
sat_u      = 100 * mean(abs(u) >= 0.5 - 1e-6);   % persentase u saturasi (U_MAX = 0.5)

% ---- 4. RMSE ----
rmse_est  = sqrt(mean((theta_acc - theta_kf).^2));   % RMSE estimasi terhadap pengukuran
rmse_ctrl = sqrt(mean((theta_ref - theta_kf).^2));   % RMSE kontrol terhadap setpoint

% ---- 5. CEK DISTRIBUSI GAUSSIAN (aturan 68-95-99.7) ----
p1 = 100 * mean(abs(res - mu_res) <= 1*std_res);
p2 = 100 * mean(abs(res - mu_res) <= 2*std_res);
p3 = 100 * mean(abs(res - mu_res) <= 3*std_res);

% ---- TAMPILKAN HASIL ----
fprintf('===== RESIDUAL KALMAN FILTER (theta_acc - theta_kalman) =====\n');
fprintf('Mean                 : %8.4f deg  (ideal mendekati 0)\n', mu_res);
fprintf('Variance             : %8.4f deg^2\n', var_res);
fprintf('Standar deviasi      : %8.4f deg\n', std_res);
fprintf('Data dalam 1/2/3 std : %5.1f%% / %5.1f%% / %5.1f%%  (Gaussian: 68 / 95 / 99.7)\n', p1, p2, p3);

fprintf('\n===== NOISE SENSOR vs ESTIMASI KALMAN =====\n');
fprintf('Variance theta_acc   : %8.4f deg^2  (= %.6f rad^2, bandingkan dengan r)\n', var_acc, var_acc_rad);
fprintf('Variance theta_kalman: %8.4f deg^2\n', var_kf);
fprintf('Reduksi variance     : %8.1f %%\n', 100 * (1 - var_kf/var_acc));

fprintf('\n===== RMSE =====\n');
fprintf('RMSE estimasi (theta_acc vs theta_kalman) : %8.4f deg\n', rmse_est);
fprintf('RMSE kontrol (setpoint 0 vs theta_kalman) : %8.4f deg\n', rmse_ctrl);
fprintf('Cek: sqrt(mean^2 + variance) residual     : %8.4f deg\n', sqrt(mu_res^2 + var(res, 1)));

fprintf('\n===== KINERJA KONTROL (setpoint theta = 0 deg) =====\n');
fprintf('Mean theta_kalman    : %8.4f deg  (bias terhadap posisi tegak)\n', mean_theta);
fprintf('Mean u               : %8.4f N.m\n', mean_u);
fprintf('RMS u                : %8.4f N.m\n', rms_u);
fprintf('u saturasi           : %8.1f %% dari waktu\n', sat_u);

% ---- PLOT 1: RESPONS WAKTU ----
figure('Name','Respons Waktu LQG');
subplot(3,1,1);
plot(t, theta_acc, 'Color', [0.7 0.7 0.7]); hold on;
plot(t, theta_kf, 'b', 'LineWidth', 1.5);
yline(theta_ref, 'k--');
ylabel('\theta_p (deg)'); legend('Accelerometer', 'Kalman filter', 'Setpoint'); grid on;
title(sprintf('Estimasi Sudut dan Tujuan Kontrol \\theta_p \\rightarrow 0  (RMSE kontrol = %.3f deg)', rmse_ctrl));
subplot(3,1,2);
plot(t, dtheta_kf, 'b', 'LineWidth', 1.2);
ylabel('\theta_p dot (deg/s)'); grid on;
subplot(3,1,3);
plot(t, u, 'r', 'LineWidth', 1.2); hold on;
yline(0.5, 'k:');
yline(-0.5, 'k:');
ylabel('u (N.m)'); xlabel('Waktu (s)'); grid on;

% ---- PLOT 2: DISTRIBUSI GAUSSIAN ----
figure('Name','Distribusi Gaussian');
x = linspace(mu_res - 4*std_res, mu_res + 4*std_res, 200);
pdf_res = exp(-(x - mu_res).^2 / (2*var_res)) / sqrt(2*pi*var_res);

subplot(1,2,1);
histogram(res, 40, 'Normalization', 'pdf', 'FaceColor', [0.6 0.75 0.9]); hold on;
plot(x, pdf_res, 'r', 'LineWidth', 2);
xline(mu_res, 'k--', 'mean');
xlabel('Residual (deg)'); ylabel('PDF'); grid on;
title(sprintf('Residual Kalman: \\mu = %.3f, \\sigma^2 = %.3f, RMSE = %.3f', mu_res, var_res, rmse_est));

subplot(1,2,2);
histogram(n_acc, 40, 'Normalization', 'pdf', 'FaceColor', [0.8 0.8 0.8]); hold on;
histogram(n_kf, 40, 'Normalization', 'pdf', 'FaceColor', [0.3 0.5 0.9], 'FaceAlpha', 0.6);
xlabel('Deviasi terhadap mean (deg)'); ylabel('PDF'); grid on;
legend('Accelerometer', 'Kalman filter');
title('Sebaran Noise: Sensor vs Estimasi');