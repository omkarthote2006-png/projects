clc; clear;

% 1. Load trained network and dataset
load('Forward_Kinematics_Model.mat', 'net');
data = readtable('arm_workspace_points.csv');

% Extract inputs (theta1, theta2, theta3) and ground truth outputs (X, Y, Z)
% Note: Adjust column indices if your CSV column order differs
X_in   = table2array(data(:, 1:3))';   % 3 x N
Y_true = table2array(data(:, 4:6))';   % 3 x N

% 2. Predict using the trained network
Y_pred = net(X_in);                    % 3 x N
errors = Y_true - Y_pred;              % 3 x N (mm)

% 3. Per-Axis Metrics (X, Y, Z)
axes_names = {'X', 'Y', 'Z'};
fprintf('--- Per-Axis Accuracy Metrics ---\n');
for i = 1:3
    rmse = sqrt(mean(errors(i, :).^2));
    mae  = mean(abs(errors(i, :)));
    ss_res = sum(errors(i, :).^2);
    ss_tot = sum((Y_true(i, :) - mean(Y_true(i, :))).^2);
    r2   = 1 - (ss_res / ss_tot);
    fprintf('%s-Axis | RMSE: %.4f mm | MAE: %.4f mm | R^2: %.6f\n', ...
        axes_names{i}, rmse, mae, r2);
end

% 4. Overall 3D Euclidean Error & Tolerance Accuracy
euc_err = sqrt(sum(errors.^2, 1));     % 1 x N (mm)

fprintf('\n--- Overall 3D Accuracy ---\n');
fprintf('Mean 3D Error: %.4f mm\n', mean(euc_err));
fprintf('3D RMSE:       %.4f mm\n', sqrt(mean(euc_err.^2)));
fprintf('Max 3D Error:  %.4f mm\n', max(euc_err));
fprintf('Within 0.5 mm: %.2f%%\n', 100 * mean(euc_err <= 0.5));
fprintf('Within 1.0 mm: %.2f%%\n', 100 * mean(euc_err <= 1.0));