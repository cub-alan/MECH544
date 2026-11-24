%% Group members name | student number 
%--------------------------------------
% Jacob Holwill       | 10859926
% Thomas McHenry      | 10863323
% William Shickle     | 10868386
% Calder Bennetts     | 10779989

%% Set Up

clc; % clear command window
clear; % clear work space
close all; % closes all existing figures

Take2 = 'Group 1 Take 2 Drone.csv'; % open the file for take 2

% create a title for the command window
fprintf("   MECH544 COURSE WORK 1 : LANDING A DRONE ON A STATIONARY PLATFORM\n")
fprintf("----------------------------------------------------------------------\n\n")

%remove the 7 headerlines from the table and create a table without them
remove_header_2 = detectImportOptions(Take2,"NumHeaderLines",7);
data_table = readtable(Take2,remove_header_2); 

%set the known variables from the table
frames = data_table{:,1}; 
time = data_table{:,2}; 
Sample_freq = 120;

% get the time derivative
dt = 1/Sample_freq;

% ensure the frame rate is correct
fprintf('frame rate: %.2f Hz | Sample frequency: %d Hz\n\n', 1/mean(diff(time),'omitnan'), Sample_freq);

%% Task 1: Data Acquisition and Parsing

% Capture rigid-body 6-DOF pose data (position/orientation)
%from Motive via OptiTrack for the Robolink CoDrone EDU taking off from a specified location
%(specified by academic) and landing on the top of the Motion Platform

% create a data table fo the stationary platform values
marker_data = data_table{:,3:44};

% Reshape table so that all x,y,z values are linked together in a 3D matrix
marker_data = reshape(marker_data, [], 3, 14);

marker_data(:,:,9) = []; % remove outlier marker 9

% Calculate average position of each stationary marker
marker_mean = squeeze(mean(marker_data, 1, 'omitnan'));

marker_x = marker_mean(1,:);
marker_y = marker_mean(2,:);
marker_z = marker_mean(3,:);

x_raw = data_table {:,48}; 
y_raw = data_table {:,49}; 
z_raw = data_table {:,50}; 

%% Task 2: Signal Conditioning & Noise Filtering

% Identify and quantify noise/dropouts in raw optical
%tracking data (e.g., marker occlusions, jitter). Design and compare digital filtering techniques
%to clean position signals.

% find any missing frame by finding missing x, y or z values
Missing_Frame = isnan(x_raw) | isnan(y_raw) | isnan(z_raw);

% Pad with zeros and take differences to detect transitions into/out of missing runs
Missing_edge = diff([0; Missing_Frame(:); 0]); 
% Indices where a missing run starts (transition 0 -> 1)
Missing_start = find(Missing_edge == 1); 
% Indices where a missing run ends (transition 1 -> 0)
Missing_end   = find(Missing_edge == -1) - 1; 
% Length (number of frames) of each missing run
Missing_len   = Missing_end - Missing_start + 1; 

% display the found data on the command window
fprintf('dropouts in the data\n');
fprintf('--------------------------------------\n');
fprintf('missing frames: %d of %d (%.2f %%)\n', sum(Missing_Frame), numel(x_raw), 100*sum(Missing_Frame)/numel(x_raw));
fprintf('number of gaps: %d\n', numel(Missing_len));

if ~isempty(Missing_len) % if there are any missing data print the longest run of missing data in milliseconds
    fprintf('longest gap:      %d frames (%.1f ms)\n', max(Missing_len), 1000*max(Missing_len)/Sample_freq);
end
fprintf('\n');

% create adjustable cut off frequencies
Freq_low = 6;
Freq_high = 0.5;

% create cleaned versions of the raw data 
x_clean = fillmissing(x_raw,'linear');
y_clean = fillmissing(y_raw,'linear');
z_clean = fillmissing(z_raw,'linear');

%create the variables for the Butterworth filter
[b_low,a_low] = butter(2,Freq_low/(Sample_freq/2),"low"); 
[b_high,a_high] = butter(2,Freq_high/(Sample_freq/2),"high");

% create a lowpass for coordinate values
x_lowpass = filtfilt(b_low,a_low,x_clean); 
y_lowpass = filtfilt(b_low,a_low,y_clean); 
z_lowpass = filtfilt(b_low,a_low,z_clean); 

% create a highpass for coordinate values
x_highpass = filtfilt (b_high,a_high,x_clean); 
y_highpass = filtfilt (b_high,a_high,y_clean); 
z_highpass = filtfilt (b_high,a_high,z_clean); 

%% Task 3: Data Visualization & Exploratory Data Analysis

%Generate clear multi-axis timeseries plots, spatial 3D trajectory reconstructions, and error distribution metrics (RMSE,
%standard deviation) for flight datasets. 

%find the velocity for each coordinate
x_velocity = gradient(x_lowpass,dt); 
y_velocity = gradient(y_lowpass,dt); 
z_velocity = gradient(z_lowpass,dt); 

%find the acceleration for each coordinate
x_acceleration = gradient(x_velocity,dt); 
y_acceleration = gradient(y_velocity,dt); 
z_acceleration = gradient(z_velocity,dt); 

speed = sqrt(x_velocity.^2 + y_velocity.^2 + z_velocity.^2);

% display the motion info
fprintf('motion summery (x,y,z)\n'); 
fprintf('--------------------------------------\n'); 
fprintf('start position:       %.2f , %.2f , %.2f\n',x_lowpass(1), y_lowpass(1), z_lowpass(1)); 
fprintf('end position:         %.2f , %.2f , %.2f\n',x_lowpass(end), y_lowpass(end), z_lowpass(end));
fprintf('max position:         %.2f , %.2f, %.2f\n',max(x_lowpass),max(y_lowpass),max(z_lowpass)); 
fprintf('range of position:    %.2f , %.2f , %.2f\n',max(x_lowpass)-min(x_lowpass),max(y_lowpass)-min(y_lowpass),max(z_lowpass)-min(z_lowpass)); 
fprintf('directional velocity: %.2f , %.2f , %.2f\n',max(abs(x_velocity)),max(abs(y_velocity)),max(abs(z_velocity))); 
fprintf('Max Speed:            %.2f\n',max(speed));
fprintf('flight duration:      %.2f\n', time(end)-time(1));

% multi-axis time series plots
figure();
subplot(3,1,1);
    plot(time,x_clean,'Color',[0.7 0.7 0.7],'LineWidth',3);
    hold on;
    plot(time,x_lowpass);
    ylabel('x position');
    xlabel('time');
    title('x compaired with time');
    legend('raw x','low-pass x');
    grid on;
    hold off;
subplot(3,1,2);
    plot(time,z_clean,'Color',[0.7 0.7 0.7],'LineWidth',3);
    hold on;
    plot(time,z_lowpass);
    ylabel('z position');
    xlabel('time');
    title('z compaired with time');
    legend('raw z','low-pass z');
    grid on; 
    hold off;
subplot(3,1,3);
    plot(time,y_clean,'Color',[0.7 0.7 0.7],'LineWidth',3); 
    hold on;
    plot(time,y_lowpass);
    ylabel('y position');
    xlabel('time');
    title('y compaired with time');
    legend('raw y','low-pass y');
    grid on;
    hold off;

% spatial 3D trajectory reconstruction
figure();
plot3(x_lowpass,y_lowpass,z_lowpass);
grid on;
xlabel('x');
ylabel('y');
zlabel('z');

hold on;
scatter3(x_lowpass(1), y_lowpass(1), z_lowpass(1), 80, 'g', 'filled');
scatter3(x_lowpass(end), y_lowpass(end), z_lowpass(end), 80, 'r', 'filled');

scatter3(marker_x, marker_y, marker_z, 45, 'k', 'filled');

legend('Flight Path', 'Start', 'End','Platform');
axis equal;
hold off;


%% Task 4: Kinematic Modeling

%Construct a kinematic model of the drone’s descent profile toward the
%static platform. 