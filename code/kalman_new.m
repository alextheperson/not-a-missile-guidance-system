fprintf("Starting...\n")

dataTable = readtable("../data/btfl_020.csv");

time = dataTable.time(1:end) ./ 10e5;
duration = length(time);
measurements = [dataTable.accSmooth_0_(1:duration)'; dataTable.accSmooth_1_(1:duration)'; dataTable.accSmooth_2_(1:duration)'];

% convert from mystery units to g
measurements = 0.00048724 * measurements + 0.00175819;
% convert g to m/s/s
measurements = 9.80665 * measurements;
% remove gravity
measurements(3, :) = measurements(3, :) - 9.80665;

fprintf("Data Loaded\n")

% Create the options object
options = KalmanOptions(3, 9);
tranM = @(dt) [
    % Add some deceleration
    1 - 0.01*dt,          0,  0;
    dt,                   1,  0;
    0.5*dt^2,             dt, 1;
];
% tranM = @(dt) eye(3);
options = options.transition(@(dt) blkdiag(tranM(dt), tranM(dt), tranM(dt)));
options = options.conversion([
    1 0 0  0 0 0  0 0 0;
    0 0 0  1 0 0  0 0 0;
    0 0 0  0 0 0  1 0 0;
    ]);
options = options.noise(eye(options.StateSize) * 30);

% Create the filter object
filter = KalmanFilter(options);

filtered = zeros(options.StateSize, duration);

[filtered(:, 1), ~, filter] = filter.init( ...
    [
    measurements(1, 1); zeros(2, 1);
    measurements(2, 1); zeros(2, 1);
    measurements(3, 1); zeros(2, 1);
    ], ...
    blkdiag(0, 10e4, 10e4, 0, 10e4, 10e4, 0, 10e4, 10e4) ...
    );

fprintf("Kalman Filter Initialized!\n")
fprintf("Filtering\n")
fprintf("Progress: 000.0%%\n")

rawDataIntegrated = cumtrapz((time - time(1)),measurements,2);
rawDataIntegratedx2 = cumtrapz((time - time(1)),rawDataIntegrated,2);

% Calculate measurement covariance using no more than this many previous samples
rollingCovarianceWidth = 10000;

% Begin repeated sampling
tic();
for i=2:duration
    % get the measurement covariance at this time
    measurementsCov = cov(measurements(:, max(i-rollingCovarianceWidth, 1):i)') .* 10000;

    timeDelta = time(i) - time(i-1);

    [filtered(:, i), ~, filter] = filter.step(measurements(:, i), measurementsCov, timeDelta);

    fprintf("Progress: % 3.1f%%\n", i / duration * 100)
end

timeElapsed = toc();

fprintf("\nIt took %f seconds to process %.f samples (%f samples/s)\n", timeElapsed, duration, duration / timeElapsed);

% Display the results
figure
hold on
plot(time, measurements(1, 1:duration), "r:", Color=[0.3 0 0], DisplayName="Measured X", LineWidth=0.5)
plot(time, filtered(1,:), "r", DisplayName="Filtered X")
% 
plot(time, measurements(2, 1:duration), "g:", Color=[0 0.3 0], DisplayName="Measured Y", LineWidth=0.5)
plot(time, filtered(4,:), "g", DisplayName="Filtered Y")

plot(time, measurements(3, 1:duration), "b:", Color=[0 0 0.3] ,DisplayName="Measured Z", LineWidth=0.5)
plot(time, filtered(7,:), "b", DisplayName="Filtered Z")

legend
xlabel("Time (s)")
ylabel("Acceleration (m/s^2)")

figure
scatter3(cumsum(filtered(3,:)), cumsum(filtered(6,:)), cumsum(filtered(9,:)))
hold on
plot3(cumsum(filtered(3,:)), cumsum(filtered(6,:)), cumsum(filtered(9,:)))
xlabel("Distance (m)")
ylabel("Distance (m)")
zlabel("Distance (m)")

figure
scatter3(filtered(3,:), filtered(6,:), filtered(9,:))
hold on
plot3(filtered(3,:), filtered(6,:), filtered(9,:))
xlabel("Distance (m)")
ylabel("Distance (m)")
zlabel("Distance (m)")

figure
scatter3(rawDataIntegratedx2(1,:), rawDataIntegratedx2(2,:), rawDataIntegratedx2(3,:))
hold on
plot3(rawDataIntegratedx2(1,:), rawDataIntegratedx2(2,:), rawDataIntegratedx2(3,:))
xlabel("Distance (m)")
ylabel("Distance (m)")
zlabel("Distance (m)")