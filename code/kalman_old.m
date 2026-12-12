dataTable = readtable("../data/btfl_020.csv");

function [state, stateCov] = futureStateEstimation(prevState, prevStateCov, noiseCov, deltaTime)
stateTransitionMatrix = stateTransition(deltaTime);
state = stateTransitionMatrix * prevState;
stateCov = stateTransitionMatrix * prevStateCov * stateTransitionMatrix' + noiseCov;
end

function kGain = kalmanGain(stateCov, measureCov)
kGain = stateCov * stateMeasurementConversion()' * inv(stateMeasurementConversion() * stateCov * stateMeasurementConversion()' + measureCov);
end

function [state, stateCov] = kalmanState2(prevState, prevStateCov, kGain, measurement)
state = prevState + kGain * (measurement - stateMeasurementConversion() * prevState);
stateCov = prevStateCov - kGain * stateMeasurementConversion() * prevStateCov;
end

function [state, stateCov] = kalmanStep(prevState, prevStateCov, measurement, measurementCov, noiseCov, deltaTime)
[estState, estStateCov] = futureStateEstimation(prevState, prevStateCov, noiseCov, deltaTime);
kGain = kalmanGain(estStateCov, measurementCov);
[state, stateCov] = kalmanState2(estState, estStateCov, kGain, measurement);
end

function stateTransition = stateTransition(deltaTime)
stateTransition = [
    1,                 0,         0, 0,                 0,         0, 0,                 0,         0;
    deltaTime,         1,         0, 0,                 0,         0, 0,                 0,         0;
    0.5 * deltaTime^2, deltaTime, 1, 0,                 0,         0, 0,                 0,         0;
    0,                 0,         0, 1,                 0,         0, 0,                 0,         0;
    0,                 0,         0, deltaTime,         1,         0, 0,                 0,         0;
    0,                 0,         0, 0.5 * deltaTime^2, deltaTime, 1, 0,                 0,         0;
    0,                 0,         0, 0,                 0,         0, 1,                 0,         0;
    0,                 0,         0, 0,                 0,         0, deltaTime,         1,         0;
    0,                 0,         0, 0,                 0,         0, 0.5 * deltaTime^2, deltaTime, 1;
];
end

function stateMeasurementConversion = stateMeasurementConversion()
stateMeasurementConversion = [
    1 0 0  0 0 0  0 0 0;
    0 0 0  1 0 0  0 0 0;
    0 0 0  0 0 0  1 0 0;
    ];
end

tic();

time = dataTable.time(1:10:end) ./ 10e6; % microseconds i think

duration = length(time);

measurementRows = 3; % x,y,z accel
stateRows = 9; % x,y,z accel, vel, and disp

measurements = [dataTable.accSmooth_0_'; dataTable.accSmooth_1_'; dataTable.accSmooth_2_'];
measurementsCov = nan(measurementRows, measurementRows, duration);

measurementsCov(:, :, 1) = cov(measurements(:, 1:1)');
measurementsCov(:, :, 2) = cov(measurements(:, 1:2)');

state = zeros(stateRows, duration);
stateCov = zeros(stateRows, stateRows, duration);

state(1:3:3*measurementRows, 1) = measurements(:, 1);
state(1:3:3*measurementRows, 2) = measurements(:, 2);

noiseCov = ones(stateRows);

% initialize just the accel
stateCov(:, :, 1) = blkdiag(measurementsCov(1,1,1), 0, 0, measurementsCov(2,2,1), 0, 0, measurementsCov(2,2,1), 0, 0);
% Initialize the velocity and position with high uncertainty
stateCov(:, :, 2) = blkdiag(measurementsCov(1,1,2), 10e4, 10e4, measurementsCov(2,2,2), 10e4, 10e4, measurementsCov(2,2,1), 10e4, 10e4);

fprintf("Progress: 000.0%%\n")

rollingCovarianceWidth = 500;

for i=3:duration
    % get the measurement covariance at this time
    measurementsCov(:, :, i) = cov(measurements(:, max(i-rollingCovarianceWidth, 1):i)');

    timeDelta = time(i) - time(i-1);

    [state(:, i), stateCov(:, :, i)] = kalmanStep(state(:, i-1), stateCov(:, :, i-1), measurements(:, i), measurementsCov(:, :, i), noiseCov, timeDelta);

    fprintf("Progress: % 3.1f%%\n", i / duration * 100)
end

timeElapsed = toc();
fprintf("\nIt took %f seconds to process %.f samples (%f samples/s)\n", timeElapsed, duration, duration / timeElapsed);

figure
hold on
% plot(time, dataTable.accSmooth_0_(1:duration), "r:", DisplayName="Measured X", LineWidth=0.5)
plot(time, state(1,:), "r", DisplayName="Filtered X")

% plot(time, dataTable.accSmooth_1_(1:duration), "g:", DisplayName="Measured Y", LineWidth=0.5)
plot(time, state(4,:), "g", DisplayName="Filtered Y")

% plot(time, dataTable.accSmooth_2_(1:duration), "b:", DisplayName="Measured Z", LineWidth=0.5)
plot(time, state(7,:), "b", DisplayName="Filtered Z")
legend
xlabel("Time (Seconds?)")
ylabel("Acceleration (m/s/s??)")

% figure
% plot3(cumsum(state(3,:)), cumsum(state(6,:)), cumsum(state(9,:)))