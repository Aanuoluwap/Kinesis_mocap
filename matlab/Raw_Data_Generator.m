% Project Kinesis - Digital Twin IMU Simulation
% Stage 1: Generating Raw, Noisy 9-DoF Sensor Data

%% 1. Define the Simulation Parameters
sampleRate = 100; % Running at 100Hz (100 samples per second)
t = (0:1/sampleRate:5)'; % Simulate 5 seconds of movement
numSamples = length(t);

%% 2. Create the "Perfect" Ground Truth Movement
% Let's simulate the actor's arm sitting still for 1 second, 
% rotating steadily for 2 seconds, and then stopping.

trueAngularVelocity = zeros(numSamples, 3);
% Apply a rotation around the Z-axis (yaw) from second 1 to 3
trueAngularVelocity(100:300, 3) = 1.5; % 1.5 radians per second

% Gravity is the only acceleration if the sensor is stationary in space
trueAcceleration = zeros(numSamples, 3);
trueAcceleration(:, 3) = 9.81; % 9.81 m/s^2 on the Z-axis

%% 3. Configure the Digital Twin IMU
% We use 'accel-gyro-mag' to create a full 9-DoF sensor
imu = imuSensor('accel-gyro-mag', 'SampleRate', sampleRate);

% Inject real-world flaws (Noise and Drift) 
% These parameters mimic a low-cost sensor like the MPU6050 or BNO085
imu.Gyroscope.NoiseDensity = 0.05;     % High frequency jitter (White Noise)
imu.Gyroscope.ConstantBias = 0.02;     % Constant offset drift
imu.Accelerometer.NoiseDensity = 0.05; % Accelerometer vibration noise

%% 4. Run the Simulation (Pass truth through the flawed sensor)
% This generates the data exactly as the ESP32 would read it via I2C
[simAccel, simGyro, simMag] = imu(trueAcceleration, trueAngularVelocity);

%% 5. Plot the Results for the Grant Application
figure('Name', 'Kinesis Dynamics: Raw IMU Data vs Ground Truth');

% Plot Gyroscope Data (Notice the noise and the drift offset)
subplot(2,1,1);
plot(t, trueAngularVelocity(:,3), 'LineWidth', 2, 'Color', 'g'); hold on;
plot(t, simGyro(:,3), 'Color', 'r');
title('Gyroscope Z-Axis: Perfect Movement vs. Noisy Sensor Data');
xlabel('Time (seconds)');
ylabel('Angular Velocity (rad/s)');
legend('Ground Truth (Perfect)', 'Raw IMU Data (Noisy)');
grid on;

% Plot Accelerometer Data (Notice it vibrates around 9.81)
subplot(2,1,2);
plot(t, simAccel(:,3), 'Color', 'b');
title('Accelerometer Z-Axis: Reading Gravity with Noise');
xlabel('Time (seconds)');
ylabel('Acceleration (m/s^2)');
grid on;
%% 6. The Solution: Apply AHRS Sensor Fusion 
% We use an indirect Kalman filter (AHRS) tuned for 9-DoF data
fuse = ahrsfilter('SampleRate', sampleRate);

% The filter needs to know how much to trust the real-world sensors.
% We tune these variances based on our cheap hardware specs.
fuse.GyroscopeDriftNoise = 1e-4;
fuse.LinearAccelerationNoise = 0.05;
fuse.MagneticDisturbanceNoise = 0.1;

% Pass the corrupted data through the filter to get Quaternions (3D rotation)
[qClean, ~] = fuse(simAccel, simGyro, simMag);

% Convert the Quaternions back to Euler Angles (Roll, Pitch, Yaw)
% We do this simply because Euler angles are much easier to graph and visualize 
cleanEulerAngles = eulerd(qClean, 'ZYX', 'frame'); % Output in degrees

% Convert the ground truth from radians/sec to pure degrees for direct comparison
trueYawDegrees = cumtrapz(t, trueAngularVelocity(:,3)) * (180/pi);

%% 7. Plot The Final Proof (Before and After)
figure('Name', 'Kinesis Dynamics: Sensor Fusion Proof of Concept');

plot(t, trueYawDegrees, 'LineWidth', 3, 'Color', 'g'); hold on;
plot(t, cleanEulerAngles(:,1), 'LineWidth', 2, 'Color', 'b', 'LineStyle', '--');
title('Sensor Fusion Efficacy: Correcting IMU Drift and Noise');
xlabel('Time (seconds)');
ylabel('Rotation (Degrees)');
legend('Ground Truth (What the arm actually did)', 'Filtered Output (The Kinesis Algorithm)');
grid on;
%% 8. Export Data for the Visual MVP (Blender)
% Extract the 4 components of the clean quaternion (W, X, Y, Z)
quatData = compact(qClean); 

% Add the time column so Blender knows how fast to animate it
exportData = [t, quatData];

% Create a table with clear headers
T = array2table(exportData, 'VariableNames', {'Time', 'QW', 'QX', 'QY', 'QZ'});

% Save it to a CSV file in your current MATLAB folder
writetable(T, 'Kinesis_Simulated_Motion.csv');
disp('Motion data successfully exported to CSV for Blender integration.');