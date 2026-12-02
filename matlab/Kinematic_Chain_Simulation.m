% ==============================================================
% KINESIS DYNAMICS: Multi-Node Kinematic Chain Simulation
% Objective: Generate synchronized 9-DoF data for Spine and Arm
% ==============================================================

%% 1. Initialize Global Simulation Parameters
sampleRate = 100; % 100Hz hardware polling rate
t = (0:1/sampleRate:5)'; % 5-second capture window
numSamples = length(t);
trueAcceleration = zeros(numSamples, 3);
trueAcceleration(:, 3) = 9.81; % Constant gravity vector

%% 2. Define Independent Biomechanical Trajectories
% Node A: The Spine (Simulating a torso twist)
spineAngularVelocity = zeros(numSamples, 3);
spineAngularVelocity(100:300, 3) = 0.8; % Yaw twist at 0.8 rad/s

% Node B: The Left Arm (Simulating an arm raise and swing)
armAngularVelocity = zeros(numSamples, 3);
armAngularVelocity(200:400, 1) = 1.2; % Roll (lifting arm up)
armAngularVelocity(250:450, 2) = -1.0; % Pitch (swinging arm forward)

%% 3. Instantiate the Digital Twin Hardware
% We create two separate sensors to mimic the I2C network
imuSpine = imuSensor('accel-gyro-mag', 'SampleRate', sampleRate);
imuArm = imuSensor('accel-gyro-mag', 'SampleRate', sampleRate);

% Inject standard low-cost silicon noise profiles
% We use 'NoiseDensity' to define the baseline electrical noise of the cheap silicon
imuSpine.Gyroscope.NoiseDensity = 0.05;
imuArm.Gyroscope.NoiseDensity = 0.05;

%% 4. Generate the Corrupted Hardware Data
[accelSpine, gyroSpine, magSpine] = imuSpine(trueAcceleration, spineAngularVelocity);
[accelArm, gyroArm, magArm] = imuArm(trueAcceleration, armAngularVelocity);

%% 5. Execute Sensor Fusion (The Kinesis Math)
% Instantiate two parallel Kalman filters to process the node data simultaneously
fuseSpine = ahrsfilter('SampleRate', sampleRate);
fuseArm = ahrsfilter('SampleRate', sampleRate);

disp('Processing Spine node telemetry...');
[qSpine, ~] = fuseSpine(accelSpine, gyroSpine, magSpine);

disp('Processing Left Arm node telemetry...');
[qArm, ~] = fuseArm(accelArm, gyroArm, magArm);

%% 6. Data Packetization and Export
% Extract the W, X, Y, Z components from both quaternion arrays
quatSpine = compact(qSpine);
quatArm = compact(qArm);

% Stitch the data together into the exact format expected by the Python UDP broadcaster
exportData = [t, quatSpine, quatArm];

% Define headers exactly matching the Python dictionary keys
headers = {'Time', 'Spine_W', 'Spine_X', 'Spine_Y', 'Spine_Z', 'Arm_W', 'Arm_X', 'Arm_Y', 'Arm_Z'};
T = array2table(exportData, 'VariableNames', headers);

% Write to disk
fileName = 'Multi_Node_Data.csv';
writetable(T, fileName);
disp(['SUCCESS: Multi-node telemetry exported to ', fileName]);