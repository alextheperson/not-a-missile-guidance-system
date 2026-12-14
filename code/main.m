dataTable = readtable("../data/btfl_020.csv");
dataTable = dataTable(1:end-100, :);

measurements = [dataTable.accSmooth_0_'; dataTable.accSmooth_1_'; dataTable.accSmooth_2_'];

dataTable.time = dataTable.time / 1e6;

% convert from mystery units to g
measurements = 0.00048724 * measurements + 0.00175819;
% convert g to m/s/s
measurements = 9.80665 * measurements;
% remove gravity
measurements(3, :) = measurements(3, :) - 9.80665;

f = figure;
f.Position = [100 100 1000 1000];
subplot(2, 1, 1)
plot(dataTable.time, measurements)
ylabel("Acceleration (m/s^2")
xlabel("Time (s)")
title("Accelerometer")
legend

subplot(2, 1, 2)
plot(dataTable, "time", ["gyroADC_0_", "gyroADC_1_", "gyroADC_2_"])
ylabel("Angle (degrees/s)")
xlabel("Time (s)")
title("Gyroscope")
legend

sgtitle("Raw Drone Telemetry")