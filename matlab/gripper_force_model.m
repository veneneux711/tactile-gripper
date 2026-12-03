clc; clear; close all;
% Mô hình lực kẹp gripper 2 ngón (hình bình hành + trục vít - bánh vít)
% So sánh với dữ liệu calib loadcell lần 1 (python/log_and_fit/ket_qua/2026-11-11_111008/raw_data.csv, D = 23,2 mm)
%
% F = T_motor * i * eta / (N_FINGER * L * cos(alpha1))
%   - N_FINGER = 2: một trục vít dẫn 2 bánh vít, lực F như nhau ở cả 2 ngón
%   - T_motor ở chế độ PWM khi kẹp (motor đứng yên): T ~ PWM% * T_stall * Vin/12

% --- 1. THÔNG SỐ ---
L_mm      = 57.15;          % chiều dài khâu dẫn OA = BC (mm)
L_m       = L_mm / 1000;
i_gear    = 20;             % tỉ số trục vít - bánh vít (1 mối : 20 răng)
N_FINGER  = 2;              % số ngón được 1 trục vít dẫn
T_STALL   = 1.5;            % N.m, torque stall XL430-W250 @ 12 V
VIN       = 12.0;           % V
D_LOAD_mm = 23.2;           % độ mở cơ cấu khi kẹp loadcell (mm), ngón gốc

eta_meas  = 0.207;          % hiệu suất ước lượng bình phương tối thiểu trên 24 điểm vùng tin cậy (báo cáo Mục 4.9)
eta_grease = 0.45;          % giả định bộ truyền thép - đồng có bôi trơn (báo cáo Mục 6.1: 40-50 %)

cos_alpha = @(D) sqrt(1 - (D ./ (2 * L_mm)).^2);       % giả thiết D = 2 L sin(alpha)
F_model   = @(pwm_pct, D, eta) (pwm_pct/100 * T_STALL * VIN/12) * i_gear * eta ...
                               ./ (N_FINGER * L_m * cos_alpha(D));

% --- 2. DỮ LIỆU CALIB ---
csv = fullfile(fileparts(mfilename('fullpath')), '..', 'python', 'log_and_fit', 'ket_qua', '2026-11-11_111008', 'raw_data.csv');
have_data = isfile(csv);
if have_data
    T = readtable(csv, 'TextType', 'string');
    T = T(T.dir == "up", :);
    % hiệu suất thực tế tại từng điểm đo
    Tm = T.pwm_pct/100 * T_STALL .* T.vin/12;
    eta_pts = N_FINGER * T.force_N * L_m * cos_alpha(D_LOAD_mm) ./ (Tm * i_gear);
    fprintf('Hieu suat thuc te: trung binh %.1f %%, khoang %.1f - %.1f %%\n', ...
            100*mean(eta_pts), 100*min(eta_pts), 100*max(eta_pts));
end

% --- 3. LỰC THEO PWM TẠI D = 30 mm: mô hình vs đo ---
pwm = linspace(0, 100, 200);
figure('Name', 'Luc kep theo PWM', 'Color', 'w'); hold on; grid on;
plot(pwm, F_model(pwm, D_LOAD_mm, eta_meas),   'b-',  'LineWidth', 2, ...
     'DisplayName', sprintf('Mo hinh, \\eta = %.1f%% (PET-CF)', 100*eta_meas));
plot(pwm, F_model(pwm, D_LOAD_mm, eta_grease), 'g--', 'LineWidth', 2, ...
     'DisplayName', sprintf('Mo hinh, \\eta = %.0f%% (thep - dong, co boi tron)', 100*eta_grease));
if have_data
    scatter(T.pwm_pct, T.force_N, 30, 'k', 'filled', 'DisplayName', 'Do thuc te (loadcell)');
end
xlabel('PWM (%)'); ylabel('Luc kep F (N)');
title(sprintf('Luc kep tai D = %.1f mm (i = %d, L = %.2f mm)', D_LOAD_mm, i_gear, L_mm));
legend('Location', 'northwest');
xlim([0 100]);

% --- 4. LỰC THEO ĐỘ MỞ D (PWM 100%, ngắn hạn) ---
D_mm = linspace(0, 85, 200);
figure('Name', 'Luc kep theo do mo', 'Color', 'w'); hold on; grid on;
for p = [25 50 100]
    plot(D_mm, F_model(p, D_mm, eta_meas), 'LineWidth', 2, ...
         'DisplayName', sprintf('PWM %d%%, \\eta = %.0f%%', p, 100*eta_meas));
end
plot(D_mm, F_model(100, D_mm, eta_grease), 'g--', 'LineWidth', 2, ...
     'DisplayName', sprintf('PWM 100%%, \\eta = %.0f%% (thep - dong)', 100*eta_grease));
xline(D_LOAD_mm, 'k:', 'D loadcell', 'HandleVisibility', 'off');
xlabel('Khoang cach mo D (mm)'); ylabel('Luc kep F (N)');
title('Luc kep theo do mo D');
legend('Location', 'northwest');

% --- 5. BỀ MẶT 3D: F(D, PWM) với eta đo được ---
[Dg, Pg] = meshgrid(D_mm, linspace(5, 100, 60));
figure('Name', 'F(D, PWM)', 'Color', 'w');
surf(Dg, Pg, F_model(Pg, Dg, eta_meas)); shading interp; colorbar;
xlabel('D (mm)'); ylabel('PWM (%)'); zlabel('F (N)');
title(sprintf('Luc kep, \\eta = %.1f%%', 100*eta_meas)); view(135, 30);
