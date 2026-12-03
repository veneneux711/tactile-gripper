clc; clear; close all;
% MẶT LỰC KẸP F(PWM, KHE HỞ): một hình 3D gồm PWM (vùng tin cậy 60-280), khe hở hai má 0-85 mm và lực;
% hai biên đỏ/xanh là F_min (PWM 60) và F_max (PWM 280) theo khe hở.
% Dựa trên các bảng calibration loadcell (mỗi bảng 3 lượt, PWM 60-300; dưới 160 tiến vào bằng kick start) tại độ mở cơ cấu
% 23.2, 43.2, 53.2 và 63.2 mm (calib lần 5: ngón gốc, ngón in dài thêm 20 / 30 / 40 mm; 43.2 = TB 2 lần đo) - giống CAL_D / CAL_F trong gripper_grip.ino.
%
%   D trong đoạn [Dk, Dk+1]:
%   F(PWM, D) = (1-w) * Fk(PWM) * cos(a(Dk))/cos(a(D)) + w * Fk+1(PWM) * cos(a(Dk+1))/cos(a(D)),
%   w = clamp((D - Dk)/(Dk+1 - Dk), 0, 1),   D = khe_ho + D0,   cos(a) = sqrt(1 - (D/(2L))^2)
%   - D      : độ mở CƠ CẤU (2 L sin alpha); D0 = 5 mm là độ mở cơ cấu khi hai má chạm nhau (má hiện tại)
%   - khe_ho : khoảng cách giữa hai mặt má = đại lượng người dùng nhìn thấy, 0 - 85 mm
% LƯU Ý: luật 1/cos(alpha) một mình không đủ; ngoài [23.2, 63.2] mm là ngoại suy, chưa kiểm chứng.
% Hình trong báo cáo vẽ bằng python/ve_hinh_calib_bao_cao.py với cùng bảng và cùng công thức.

% --- 1. THÔNG SỐ ---
L_mm    = 57.15;                     % chiều dài khâu dẫn OA = BC (mm)
D0_mm   = 5.0;                       % độ mở cơ cấu khi hai má chạm nhau (= FINGER_OFFSET_MM trong firmware)
GAP_MAX = 85;                        % khe hở làm việc lớn nhất (mm)  -> D_max = 90 mm trong firmware
PWM_MAX = 280;                       % = GRIP_PWM_MAX: ở 300 motor quay khi ép ở mọi độ mở (calib lần 2-4)

CAL_PWM = [60 80 100 120 140 160 180 200 220 240 260 280 300];
CAL_D = [23.2 43.2 53.2 63.2];                                       % độ mở cơ cấu lúc calib (tăng dần)
CAL_F = [1.256 2.480 3.319 4.321 5.713 6.732 9.897 11.78 12.62 13.15 13.49 14.38 14.42;   % lực giữ (N), log_and_fit/ket_qua/2026-12-01_120816
         1.051 1.910 2.982 6.379 7.857 9.377 11.71 12.29 12.96 14.63 16.20 16.76 17.89;   % 2026-12-01_125645 + _151154 (TB 2 lần)
         1.205 2.299 2.824 6.372 8.141 9.333 10.46 11.30 11.79 13.26 14.93 15.34 17.46;   % 2026-12-01_152835
         1.101 1.978 2.960 5.899 7.148 9.665 10.47 11.37 12.34 13.96 14.52 14.72 16.06];  % 2026-12-01_154753

cos_alpha = @(D) sqrt(1 - (D ./ (2 * L_mm)).^2);
F_at = @(p, gap) arrayfun(@(pp, gg) force_at(pp, gg + D0_mm, CAL_PWM, CAL_D, CAL_F, cos_alpha), p .* ones(size(gap)), gap .* ones(size(p)));

% --- 2. MẶT LỰC F(PWM, KHE HỞ) ---
gap = linspace(0, GAP_MAX, 120);
pwm = linspace(CAL_PWM(1), PWM_MAX, 80);
[G, P] = meshgrid(gap, pwm);
F = F_at(P, G);
P_pct = P / 885 * 100;

figure('Name', 'F(PWM, khe ho)', 'Color', 'w');
surf(G, P_pct, F, 'EdgeColor', 'none', 'FaceAlpha', 0.95, 'HandleVisibility', 'off'); hold on; grid on;
colormap(parula); cb = colorbar; cb.Label.String = 'Luc kep moi ma F (N)';
plot3(gap, ones(size(gap)) * CAL_PWM(1) / 885 * 100, F_at(CAL_PWM(1), gap), 'r-', 'LineWidth', 2.5, ...
      'DisplayName', 'F_{min}: PWM 60');
plot3(gap, ones(size(gap)) * PWM_MAX / 885 * 100, F_at(PWM_MAX, gap), 'b-', 'LineWidth', 2.5, ...
      'DisplayName', 'F_{max}: PWM 280');
k = CAL_PWM <= PWM_MAX;
nk = nnz(k); nd = numel(CAL_D);
Fk = CAL_F(:, k)';
scatter3(reshape(repmat(CAL_D - D0_mm, nk, 1), 1, []), repmat(CAL_PWM(k), 1, nd) / 885 * 100, Fk(:)', 50, 'k', 'filled', ...
         'DisplayName', 'Diem calibration (loadcell)');
contour3(G, P_pct, F, 1:1:30,'k', 'LineWidth', 0.5, 'HandleVisibility', 'off');
xlabel('Khe ho giua hai ma (mm)'); ylabel('PWM (%)'); zlabel('Luc kep moi ma F (N)');
title('Luc kep F(PWM, khe ho) trong vung tin cay');
legend('Location', 'northwest'); view(-35, 25);
xlim([0 GAP_MAX]); ylim([CAL_PWM(1) PWM_MAX] / 885 * 100);
exportgraphics(gcf, fullfile(fileparts(mfilename('fullpath')), 'mat_luc_pwm_khe_ho.png'), 'Resolution', 300);

% --- 3. BẢNG SỐ ---
gap_tab = [0 10 20 30 40 50 60 70 85];
fprintf('\n khe ho (mm) | D co cau (mm) | cos(alpha) |  F_min (N) |  F_max (N) | ghi chu\n');
fprintf('-------------+---------------+------------+------------+------------+---------\n');
for g = gap_tab
    D = g + D0_mm;
    note = ''; if D < CAL_D(1) || D > CAL_D(end), note = 'ngoai suy'; end
    fprintf(' %11.0f | %13.0f | %10.3f | %10.1f | %10.1f | %s\n', ...
            g, D, cos_alpha(D), F_at(CAL_PWM(1), g), F_at(PWM_MAX, g), note);
end

% --- Hàm nội suy (giống forceAt() trong gripper_grip.ino) ---
function F = force_at(p, D, CAL_PWM, CAL_D, CAL_F, cos_alpha)
    j = 1;
    while j < numel(CAL_D) - 1 && D > CAL_D(j + 1)
        j = j + 1;
    end
    w = min(max((D - CAL_D(j)) / (CAL_D(j + 1) - CAL_D(j)), 0), 1);
    F = (1 - w) * interp1(CAL_PWM, CAL_F(j, :), p) * cos_alpha(CAL_D(j)) / cos_alpha(D) ...
      +      w  * interp1(CAL_PWM, CAL_F(j + 1, :), p) * cos_alpha(CAL_D(j + 1)) / cos_alpha(D);
end
