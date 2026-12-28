clc;
clear;
close all;

% 1. Load the CSV dataset
data = readtable('arm_workspace_points.csv');

% 2. Create input and target matrices (3 x N)
inputs  = [data.theta1_deg, data.theta2_deg, data.theta3_deg]';
targets = [data.x, data.y, data.z]';

fprintf('Input size:  %d x %d\n', size(inputs,1), size(inputs,2));
fprintf('Target size: %d x %d\n', size(targets,1), size(targets,2));

% 3. Create the neural network: 2 hidden layers [20 10], Levenberg-Marquardt
net = fitnet([20 10], 'trainlm');

% 4. Divide the dataset (70% train, 15% validation, 15% test)
net.divideFcn = 'dividerand';
net.divideParam.trainRatio = 0.70;
net.divideParam.valRatio   = 0.15;
net.divideParam.testRatio  = 0.15;

% 5. Set performance function and training limits
net.performFcn = 'mse';
net.trainParam.epochs   = 1000;
net.trainParam.max_fail = 10;

% 6. Train the network
[net, tr] = train(net, inputs, targets);

% 7. Generate predictions and extract held-out test samples
predicted     = net(inputs);
testInd       = tr.testInd;
actualTest    = targets(:, testInd);
predictedTest = predicted(:, testInd);

% 8. Calculate error metrics (RMSE, MAE, R^2) for X, Y, Z
err  = actualTest - predictedTest;
RMSE = sqrt(mean(err.^2, 2));
MAE  = mean(abs(err), 2);
R2   = 1 - sum(err.^2, 2) ./ sum((actualTest - mean(actualTest, 2)).^2, 2);

fprintf('\n--- Test Set Performance ---\n');
fprintf('X: RMSE = %.4f mm | MAE = %.4f mm | R2 = %.6f\n', RMSE(1), MAE(1), R2(1));
fprintf('Y: RMSE = %.4f mm | MAE = %.4f mm | R2 = %.6f\n', RMSE(2), MAE(2), R2(2));
fprintf('Z: RMSE = %.4f mm | MAE = %.4f mm | R2 = %.6f\n', RMSE(3), MAE(3), R2(3));

% 9. Plot actual vs predicted values (Test subset)
figure('Name', 'Actual vs Predicted');
names = {'X (mm)', 'Y (mm)', 'Z (mm)'};
for i = 1:3
    subplot(3, 1, i);
    plot(actualTest(i, 1:200), 'b', 'LineWidth', 1.5); hold on;
    plot(predictedTest(i, 1:200), 'r--', 'LineWidth', 1.5);
    ylabel(names{i});
    legend('Actual', 'Predicted');
    grid on;
end
xlabel('Test samples (first 200 shown for clarity)');
sgtitle('Neural Network Forward Kinematics');

% 10. Plot 3D Euclidean Error Map (Objective b: where is error largest?)
euclidErr = sqrt(sum(err.^2, 1));
[maxErr, maxIdx] = max(euclidErr);
worstPos = actualTest(:, maxIdx);
fprintf('\nMax 3D Error: %.4f mm at (X=%.1f, Y=%.1f, Z=%.1f) mm\n', ...
    maxErr, worstPos(1), worstPos(2), worstPos(3));

figure('Name', '3D Error Distribution');
scatter3(actualTest(1,:), actualTest(2,:), actualTest(3,:), 15, euclidErr, 'filled');
colorbar;
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
title('3D Euclidean Prediction Error (mm) on Test Set');
axis equal; grid on; view(45, 25);

% 11. Test a sample joint-angle combination (within our trained range)
newAngles   = [90; 90; 0]; % Upright neutral pose
newPosition = net(newAngles);
fprintf('\nSample Prediction for [90; 90; 0] deg:\n');
fprintf('X = %.4f mm, Y = %.4f mm, Z = %.4f mm\n', ...
    newPosition(1), newPosition(2), newPosition(3));

% 12. Save the trained model (Compulsory for compre-exam)
save('Forward_Kinematics_Model.mat', 'net', 'tr');
disp('Saved Forward_Kinematics_Model.mat successfully.');