dataTable = readtable("../data/btfl_020.csv");

figure
hold on
plot(dataTable, "time", ["accSmooth_0_", "accSmooth_1_", "accSmooth_2_"])
legend

figure
hold on
plot(dataTable, "time", ["motor_0_", "motor_1_", "motor_2_", "motor_3_"])
legend

figure
hold on
plot(dataTable, "time", ["gyroADC_0_", "gyroADC_1_", "gyroADC_2_"])
legend