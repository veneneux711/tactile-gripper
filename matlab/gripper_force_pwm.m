clc; clear; close all;

% --- 1. THÔNG SỐ HỆ THỐNG ---
L_mm = 57.15;           % Chiều dài tay đòn (mm)
L_m = L_mm / 1000;      % Đổi sang mét để tính Torque
gear_ratio = 20;        % Trục vít 1 mối : bánh vít 20 răng
efficiency = 0.207;     % Hiệu suất ước lượng từ calibration lần 1 (báo cáo Mục 4.9)
N_finger = 2;           % 1 trục vít dẫn 2 bánh vít -> torque chia cho 2 ngón
T_stall = 1.5;          % N.m - torque stall XL430-W250 @ 12 V (PWM 100%)
Vin = 12.0;             % V - điện áp cấp
PWM_max = 100;          % %  (100% = Goal PWM 885)

% Khi kẹp, motor đứng yên -> torque tỉ lệ với PWM:
%   T_motor = (PWM/100) * T_stall * (Vin/12)

% --- 2. DỮ LIỆU ĐẦU VÀO (KHOẢNG CÁCH MỞ D) ---
% D chạy từ 0mm đến 85mm
D_mm = linspace(0, 85, 100);
PWM_range = linspace(5, PWM_max, 50);       % PWM (%)

[D_grid, PWM_grid] = meshgrid(D_mm, PWM_range);

% --- 3. TÍNH TOÁN LỰC KẸP ---
% Torque động cơ (N.m) theo PWM
T_motor = (PWM_grid / 100) * T_stall * (Vin / 12);

% Torque tại khớp quay mỗi ngón (N.m)
M_joint = T_motor * gear_ratio * efficiency / N_finger;

% Tính cos(alpha1) trực tiếp từ D
% Công thức: cos(alpha) = sqrt(1 - (D/2L)^2)
cos_alpha = sqrt(1 - (D_grid ./ (2 * L_mm)).^2);

% Lực kẹp F (Newton)
% F = M / (L * cos_alpha)
F_grip = M_joint ./ (L_m * cos_alpha);

% --- 4. VẼ BIỂU ĐỒ 3D ---
figure('Name', 'Phân tích lực theo độ mở D', 'Color', 'w');
surf(D_grid, PWM_grid, F_grip);
shading interp;
colorbar;
xlabel('Khoảng cách mở D (mm)');
ylabel('PWM (%)');
zlabel('Lực kẹp F (N)');
title('Lực kẹp dựa trên Khoảng cách mở D và PWM');
view(135, 30);

% --- 5. VẼ BIỂU ĐỒ 2D ĐỂ KIỂM CHỨNG ---
figure('Name', 'Lực kẹp tại các mức PWM', 'Color', 'w');
hold on;
pwm_to_plot = [25, 50, 100];      % %

for p = pwm_to_plot
    M = (p / 100) * T_stall * (Vin / 12) * gear_ratio * efficiency / N_finger;
    % Tính F theo D
    F_line = M ./ (L_m * sqrt(1 - (D_mm ./ (2 * L_mm)).^2));
    plot(D_mm, F_line, 'LineWidth', 2, ...
         'DisplayName', ['PWM = ' num2str(p) '% (' num2str(round(p * 8.85)) ' raw)']);
end

grid on;
xlabel('Khoảng cách mở D (mm)');
ylabel('Lực kẹp F (N)');
legend('Location', 'northwest');
title('Biểu đồ Lực - Khoảng cách (D)');

% --- 6. LỰC THEO PWM TẠI D = 30 mm (vị trí kẹp loadcell) + dữ liệu đo ---
D_load = 30;                       % mm
pwm = linspace(0, PWM_max, 100);
F_30 = (pwm / 100) * T_stall * (Vin / 12) * gear_ratio * efficiency / N_finger ...
       ./ (L_m * sqrt(1 - (D_load / (2 * L_mm))^2));

figure('Name', 'Lực kẹp theo PWM tại D = 30 mm', 'Color', 'w');
hold on; grid on;
plot(pwm, F_30, 'b-', 'LineWidth', 2, ...
     'DisplayName', ['Mô hình, \eta = ' num2str(100 * efficiency) '%']);
if isfile('grip_calib_2luot.csv')
    T = readtable('grip_calib_2luot.csv', 'TextType', 'string');
    T = T(T.dir == "up", :);
    scatter(T.pwm_pct, T.force_N, 30, 'k', 'filled', 'DisplayName', 'Đo bằng loadcell');
end
xlabel('PWM (%)');
ylabel('Lực kẹp F (N)');
legend('Location', 'northwest');
title('Lực kẹp tại D = 30 mm: mô hình vs thực nghiệm');
