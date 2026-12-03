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

pos_unit  = 'mm';    % the CSV header says Length Units: Millimeters
to_mm     = 1;       % multiply positions by this to get millimetres
axis_name = {'x','y','z'};

% create a data table for the stationary platform values
marker_data = data_table{:,3:44};

% Reshape table so that all x,y,z values are linked together in a 3D matrix
marker_data = reshape(marker_data, [], 3, 14);

ok = true(1, size(marker_data, 3));     % nMk = number of markers in marker_data (15)

% Removing stray marker and markers for an unused platform in the room.
ok(9) = false;         % marker 9 is the stray one
ok(3) = false;         % marker 9 is the stray one
ok(4) = false;
ok(5) = false;         % marker 9 is the stray one
ok(6) = false;
ok(14) = false;

marker_data = marker_data(:,:,ok);

% Calculate average position of each stationary marker
marker_mean = squeeze(mean(marker_data, 1, 'omitnan'));

marker_x = marker_mean(1,:);
marker_y = marker_mean(2,:);
marker_z = marker_mean(3,:);

% Drone Position data

x_raw = data_table {:,48}; 
y_raw = data_table {:,49}; 
z_raw = data_table {:,50}; 

% Finding the center of the landing platform

PlatformCentroid =[mean(marker_x, 'omitnan'), mean(marker_y, 'omitnan'), mean(marker_z, 'omitnan')];

% So far 3-DOF have been determined, the remaining three are pitch, yaw and
% roll. However only one marker is on the drone, so only an estimated pitch
% and yaw can be found, this is continued at the end of task 2 as it
% requires the filtered flight path data.

%% Task 2: Signal Conditioning & Noise Filtering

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
x_clean = fillmissing(x_raw,'linear','EndValues','nearest');
y_clean = fillmissing(y_raw,'linear','EndValues','nearest');
z_clean = fillmissing(z_raw,'linear','EndValues','nearest');
cord_clean = [x_clean, y_clean, z_clean];

%create the variables for the Butterworth filter
[b_low,a_low] = butter(2,Freq_low/(Sample_freq/2),"low"); 
[b_high,a_high] = butter(2,Freq_high/(Sample_freq/2),"high");

% create a lowpass for coordinate values
x_lowpass = filtfilt(b_low,a_low,x_clean); 
y_lowpass = filtfilt(b_low,a_low,y_clean); 
z_lowpass = filtfilt(b_low,a_low,z_clean); 
cord_lowpass = [x_lowpass, y_lowpass, z_lowpass];

% create a highpass for coordinate values
x_highpass = filtfilt (b_high,a_high,x_clean); 
y_highpass = filtfilt (b_high,a_high,y_clean); 
z_highpass = filtfilt (b_high,a_high,z_clean); 


% noise quantifying 
axis_std = squeeze(std(marker_data, 0, 1, 'omitnan')); % find the standard deviation of the marker data
axis_RMS = sqrt(mean(axis_std.^2, 2, 'omitnan')); % find the root mean squared of the std

fprintf('noise quantification\n');
fprintf('--------------------------------------\n');
fprintf('RMS of %d markers\n', size(axis_std,2));
fprintf('  x: %.3f | y: %.3f | z: %.3f\n', axis_RMS);

jitter = std(cord_clean - cord_lowpass, 0, 1); % 1 x 3
fprintf('flight jitter, std of residual about the %.1f Hz low-pass\n', Freq_low);
fprintf('  x: %.3f | y: %.3f | z: %.3f\n', jitter);

spike_mask = isoutlier(cord_clean - movmedian(cord_clean,5), 'median', 'ThresholdFactor', 6); % N x 3 logical
fprintf('spikes (>6 scaled MAD from 5-pt median): x: %d | y: %d | z: %d\n\n', sum(spike_mask,1));

% filter comparison
freq_list = unique([3, Freq_low, 10]); % butter worth with 3, freq low and 10 hz cutoff freqs
num_butterworth = numel(freq_list);
Cuttoff = find(freq_list == Freq_low); 

smooth_perams= 2*round(0.05*Sample_freq) + 1; % with sample freq of 120 create 13 samples 

sg_order = 3; % savitzky golay filter making it to the order of three(cubic)
sg_frame = 2*round(0.10*Sample_freq) + 1; % calc the sg filter, at 120 hz it gives 25 frames

median_mov = 7; % sets the moving median to 7 samples 

Total_filt = num_butterworth + 3; % find the total num of filtering methods

method_name = cell(1,Total_filt); % create an array of the length of the num of filtering methods

data_filt = cell(1,Total_filt); % stores the data produced by each filt method

for k = 1:num_butterworth
    [b_k,a_k] = butter(2, freq_list(k)/(Sample_freq/2), 'low'); % run a second order lowpass butterworth 
    data_filt{k} = filtfilt(b_k, a_k, cord_clean); % store the filter data
    method_name{k} = sprintf('Butterworth LP %g Hz', freq_list(k)); % save the name of each filter
end

data_filt{num_butterworth+1} = movmean(cord_clean, smooth_perams); % calculate the moving average 
data_filt{num_butterworth+2} = sgolayfilt(cord_clean, sg_order, sg_frame); % create the sg filter
data_filt{num_butterworth+3} = movmedian(cord_clean, median_mov); % create the moving median

method_name{num_butterworth+1} = sprintf('Moving average (%d pt)', smooth_perams);
method_name{num_butterworth+2} = sprintf('Savitzky-Golay (order %d, %d pt)', sg_order, sg_frame);
method_name{num_butterworth+3} = sprintf('Moving median (%d pt)', median_mov);

% function of the derivetive of time with (:,1) being x (:,2) y and (:,3) z
% so d(cordinate) / dt
ddt = @(P) [gradient(P(:,1),dt), gradient(P(:,2),dt), gradient(P(:,3),dt)]; 

acc_label = sprintf('RMS acc (%s/s^2)', pos_unit);
spd_label = sprintf('max speed (%s/s)', pos_unit);
fprintf('filter comparison (residual = unfiltered - filtered)\n');
fprintf('------------------------------------------------------------------------------------\n');
fprintf('%-30s %10s %10s %18s %16s\n', 'method', 'RMSE (mm)', 'std (mm)', acc_label, spd_label);


Velocity_origin = ddt(cord_clean);
Acceleration_origin = ddt(Velocity_origin);

fprintf('%-30s %10s %10s %18.2f %16.3f\n', 'Unfiltered (gaps interpolated)', '-', '-', sqrt(mean(Acceleration_origin(:).^2)), max(sqrt(sum(Velocity_origin.^2,2))));

for k = 1:Total_filt
    R = cord_clean - data_filt{k};
    V = ddt(data_filt{k});  
    A = ddt(V);
    fprintf('%-34s %10.3f %10.3f %18.2f %16.3f\n', method_name{k}, sqrt(mean(R(:).^2))*to_mm, std(R(:))*to_mm, sqrt(mean(A(:).^2)), max(sqrt(sum(V.^2,2))));
end

% Select the Butterworth low-pass filter with a 6 Hz cutoff
iSel = find(strcmp(method_name, sprintf('Butterworth LP %g Hz', Freq_low)), 1);

% Store the selected filter data
selected_data = data_filt{iSel};

% Display the selected filter
fprintf('\nselected filter: %s\n\n', method_name{iSel});

% Create different colours for each filtering method
cols = lines(Total_filt);

% Find the region of fastest vertical motion (Y direction)
[~, iFast] = max(abs(gradient(selected_data(:,2), dt)));

% Select a 1.5 second window around the fastest vertical motion
zi = time >= time(iFast)-0.75 & time <= time(iFast)+0.75;

% Plot comparison of the raw and selected filtered data
figure;
subplot(2,1,1);
    plot(time, cord_clean(:,2), 'Color',[0.7 0.7 0.7], 'LineWidth',3);
    hold on;
    plot(time, selected_data(:,2), 'b');
    plot(time(Missing_Frame), cord_clean(Missing_Frame,2), 'r.', 'MarkerSize',12);
    ylabel(sprintf('y position (%s)', pos_unit));
    xlabel('time (s)');
    title('vertical position: raw vs selected Butterworth low-pass');
    legend('raw', method_name{iSel});
    grid on;
    hold off;
subplot(2,1,2);
    plot(time(zi), cord_clean(zi,2), 'Color',[0.7 0.7 0.7], 'LineWidth',3);
    hold on;
    for k = 1:Total_filt
        plot(time(zi), data_filt{k}(zi,2), 'Color', cols(k,:));
    end
    ylabel(sprintf('y position (%s)', pos_unit));
    xlabel('time (s)');
    title('zoom on the fastest vertical motion: all filters');
    legend([{'raw'}, method_name], 'Location','best');
    grid on;
    hold off;
    
% Power spectrum: frequency analysis
figure;
for k = 1:3
    subplot(3,1,k);

    % Calculate the power spectrum of the cleaned raw data
    [Pxx_raw, f_hz] = pwelch(detrend(cord_clean(:,k)), [], [], [], Sample_freq);

    % Calculate the power spectrum of the filtered data
    Pxx_lp = pwelch(detrend(selected_data(:,k)), [], [], [], Sample_freq);

    % Plot the raw signal power spectrum
    semilogy(f_hz, Pxx_raw, 'Color',[0.6 0.6 0.6], 'LineWidth',2);
    hold on;

    % Plot the selected filtered signal power spectrum
    semilogy(f_hz, Pxx_lp, 'b');

    % Mark the high-pass and low-pass cutoff frequencies
    xline(Freq_high, '--g');
    xline(Freq_low, '--r');

    xlim([0 Sample_freq/2]);

    ylabel(sprintf('PSD (%s^2/Hz)', pos_unit));
    title(sprintf('%s position spectrum', axis_name{k}));

    if k == 1
        legend('raw', method_name{iSel},sprintf('high-pass fc %g Hz', Freq_high), sprintf('low-pass fc %g Hz', Freq_low), 'Location','northeast');
    end

    if k == 3
        xlabel('frequency (Hz)');
    end
    grid on;
    hold off;
end

% Finding the landing point from the filtered trajectory
landingPoint = [x_lowpass(end), y_lowpass(end), z_lowpass(end)];

% Finding the distance from the platform centroid
landingErrorVec = landingPoint - PlatformCentroid;

% Total landing distance in 3D
landingError = norm(landingErrorVec);

% Displaying the landing results
fprintf('\nLANDING RESULTS\n');
fprintf('---------------\n');
fprintf('Landing Point: x = %.2f, y =  %.2f, Z =  %.2f\n', landingPoint(1), landingPoint(2), landingPoint(3));
fprintf('Platform Centre: x =  %.2f, y =  %.2f, z = %.2f\n', PlatformCentroid(1), PlatformCentroid(2), PlatformCentroid(3)); 

% Displaying 3D landing error
fprintf('Error in x: %.2f mm\n', landingErrorVec(1));
fprintf('Error in y: %.2f mm\n', landingErrorVec(2));
fprintf('Error in z: %.2f mm\n', landingErrorVec(3));

% Landing error as distance between two points
fprintf('3D landing error: %.2f mm\n', landingError);

%% Task 1 continued for Pitch and Yaw

% Rough estimation of flight-path yaw and pitch from filtered data,
x_velocity_fp = gradient(selected_data(:,1), dt); % horizontal width axis
y_velocity_fp = gradient(selected_data(:,2), dt); % vertical axis
z_velocity_fp = gradient(selected_data(:,3), dt); % horizontal depth axis

fprintf('\nVELOCITY CHECK\n');
fprintf('--------------\n');
fprintf('dt = %.6f s\n', dt);
fprintf('Mean |X Velocity|: %.2f mm/s\n', ...
        mean(abs(x_velocity_fp),'omitnan'));
fprintf('Mean |Y Velocity|: %.2f mm/s\n', ...
        mean(abs(y_velocity_fp),'omitnan'));
fprintf('Mean |Z Velocity|: %.2f mm/s\n', ...
        mean(abs(z_velocity_fp),'omitnan'));


% Estimating Yaw = direction of travel in the horizontal x-z plane
yaw_est = atan2d(z_velocity_fp, x_velocity_fp);

% Estimating Pitch = climb / descent angle relative to horizontal x-z plane
pitch_est = atan2d(y_velocity_fp, hypot(x_velocity_fp, z_velocity_fp));

% Estimating total yaw change.
yaw_step = mod(diff(yaw_est) + 180, 360) - 180;
totalYawTurn = sum(abs(yaw_step), 'omitnan');

% Simple readout summary of orientation results
fprintf('\nROUGH FLIGHT-PATH ORIENTATION\n');
fprintf('------------------------------\n');
fprintf('Yaw mean: %.2f degrees\n', mean(yaw_est, 'omitnan'));
fprintf('Yaw SD: %.2f degrees\n', std(yaw_est, 'omitnan'));
fprintf('Pitch mean: %.2f degrees\n', mean(pitch_est, 'omitnan'));
fprintf('Pitch SD: %.2f degrees\n', std(pitch_est, 'omitnan'));
fprintf('Total yaw turn: %.2f degrees\n', totalYawTurn);

% Generating a table for the results to use in report
orientationSummary = table(mean(yaw_est,'omitnan'), std(yaw_est,'omitnan'), mean(pitch_est, 'omitnan'), std(pitch_est, 'omitnan'), totalYawTurn, 'VariableNames', {'Yaw Mean (deg)','Yaw SD (deg)', ...
'Pitch Mean(deg)', 'Pitch SD (deg)', 'Total Yaw (deg)'});

% Generating the table as a CSV file
disp(orientationSummary)
writetable(orientationSummary, 'orientationSummary.csv')

% Generating the table as a figure
fig = uifigure('Name','Orientation Summary','Color','w');
fig.Position(3:4) = [700 180];

uitable(fig, 'Data', orientationSummary, 'Units', 'normalized', 'Position', [0 0 1 1]);

% Global to Body frame transformation

% Roll cannot be determined from a single marker point on the drone. 
% A zero value is used to demonstrate method.

roll_est = 0;

% Body frame velocity matrix

V_body = zeros(length(yaw_est),3);

% Applying the 6-DOF transform framework at each time step, and converting
% the global fram velocities into body-frame velocities.

for i = 1:length(yaw_est)

% rotation matrix for estimated Yaw heading

Rz = [ cosd(yaw_est(i)) sind(yaw_est(i)) 0;
     -sind(yaw_est(i)) cosd(yaw_est(i)) 0;
          0                0         1];

% rotation matrix for estimated pitch heading

Ry = [ cosd(pitch_est(i)) 0 -sind(pitch_est(i));
               0          1          0;
       sind(pitch_est(i)) 0  cosd(pitch_est(i))];


% rotation matrix for estimated roll
Rx = [1        0                 0;
      0 cosd(roll_est) sind(roll_est);
      0 -sind(roll_est) cosd(roll_est)];

% combined rotation matrix for the full global to body fram transformation.

R = Rx * Ry * Rz;


% Global velocity vectors
V_global = [x_velocity_fp(i);
            y_velocity_fp(i);
            z_velocity_fp(i)];

% Performing a global to body frame transformation relative to the
% direction of travel

V_body(i,:) = (R * V_global)';

end


% Body-frame velocity components output in command window
fprintf('\nGLOBAL TO BODY FRAME TRANSFORMATION\n');
fprintf('-----------------------------------\n');
fprintf('Mean Forward Velocity (u): %.2f mm/s\n', mean(V_body(:,1),'omitnan'));
fprintf('Forward Velocity SD: %.2f mm/s\n', std(V_body(:,1),'omitnan'));
fprintf('Mean Lateral Velocity (v): %.2f mm/s\n', mean(V_body(:,2),'omitnan'));
fprintf('Lateral Velocity SD: %.2f mm/s\n', std(V_body(:,2),'omitnan'));


%% Task 3: Data Visualization & Exploratory Data Analysis

% Find the velocity for each coordinate
% Use the selected filter for Task 3
selected_data = data_filt{iSel};

x_velocity = gradient(selected_data(:,1), dt);
y_velocity = gradient(selected_data(:,2), dt);
z_velocity = gradient(selected_data(:,3), dt);

% Find the acceleration for each coordinate
x_acceleration = gradient(x_velocity, dt);
y_acceleration = gradient(y_velocity, dt);
z_acceleration = gradient(z_velocity, dt);

% display the summery of each section motion
fprintf('\nMOTION SUMMARY (X, Y, Z)\n');
fprintf('--------------------------------------\n');

fprintf('Start position:       %.2f, %.2f, %.2f\n', x_lowpass(1), y_lowpass(1), z_lowpass(1));

fprintf('Maximum position:     %.2f, %.2f, %.2f\n',  max(x_lowpass), max(y_lowpass), max(z_lowpass));

fprintf('Range of position:    %.2f, %.2f, %.2f\n', max(x_lowpass)-min(x_lowpass),  max(y_lowpass)-min(y_lowpass), max(z_lowpass)-min(z_lowpass));

fprintf('Max velocity:         %.2f, %.2f, %.2f\n',  max(abs(x_velocity)),  max(abs(y_velocity)), max(abs(z_velocity)));

fprintf('Max acceleration:     %.2f, %.2f, %.2f\n',  max(abs(x_acceleration)),  max(abs(y_acceleration)), max(abs(z_acceleration)));

% Coordinate against time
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
figure;
plot3(x_lowpass,z_lowpass,y_lowpass);
    grid on;
    xlabel('x');
    ylabel('z');
    zlabel('y');
    hold on;
    scatter3(x_lowpass(1), z_lowpass(1), y_lowpass(1), 80, 'g', 'filled');
    scatter3(x_lowpass(end), z_lowpass(end), y_lowpass(end), 80, 'r', 'filled');
    scatter3(marker_x, marker_z, marker_y, 45, 'k', 'filled');
    legend('Flight Path', 'Start', 'End','Platform');
    axis equal;
    hold off;

% Velocity Time Plots
figure();
subplot(3,1,1);
    plot(time, x_velocity, 'LineWidth', 1.2);
    title('X Velocity vs Time');
    ylabel('X Velocity');
    grid on;

subplot(3,1,2);
    plot(time, y_velocity, 'LineWidth', 1.2);
    title('Y Velocity vs Time');
    ylabel('Y Velocity');
    grid on;

subplot(3,1,3);
    plot(time, z_velocity, 'LineWidth', 1.2);
    title('Z Velocity vs Time');
    xlabel('Time (s)');
    ylabel('Z Velocity');
    grid on;

%Acceleration Time Plots
figure();
subplot(3,1,1);
    plot(time, x_acceleration, 'LineWidth', 1.2);
    title('X Acceleration vs Time');
    ylabel('X Acceleration');
    grid on;

subplot(3,1,2);
    plot(time, y_acceleration, 'LineWidth', 1.2);
    title('Y Acceleration vs Time');
    ylabel('Y Acceleration');
    grid on;

subplot(3,1,3);
    plot(time, z_acceleration, 'LineWidth', 1.2);
    title('Z Acceleration vs Time');
    xlabel('Time (s)');
    ylabel('Z Acceleration');
    grid on;

% Compare original to low-pass measurements to calculate the error
error_x = x_clean - x_lowpass;
error_y = y_clean - y_lowpass;
error_z = z_clean - z_lowpass;

% Calculate rmse for each coordinate
RMSE_x = sqrt(mean(error_x.^2));
RMSE_y = sqrt(mean(error_y.^2));
RMSE_z = sqrt(mean(error_z.^2));

% Calculate standard deviation of errors
STD_x = std(error_x);
STD_y = std(error_y);
STD_z = std(error_z);

% Calculate total 3D position error at each sample
error_3D = sqrt(error_x.^2 + error_y.^2 + error_z.^2);

% Calculate overall 3D RMSE
RMSE_3D = sqrt(mean(error_3D.^2));

% Calculate standard deviation of 3D error
STD_3D = std(error_3D);

% Display Error Distribution Metrics
fprintf('\nERROR DISTRIBUTION METRICS\n');
fprintf('--------------------------------------\n');

fprintf('X RMSE: %.4f | X STD: %.4f\n', RMSE_x, STD_x);
fprintf('Y RMSE: %.4f | Y STD: %.4f\n', RMSE_y, STD_y);
fprintf('Z RMSE: %.4f | Z STD: %.4f\n', RMSE_z, STD_z);

fprintf('\n3D ERROR METRICS\n');
fprintf('--------------------------------------\n');

fprintf('3D RMSE: %.4f\n', RMSE_3D);
fprintf('3D Standard Deviation: %.4f\n', STD_3D);

%Error Distribution Histograms
figure();
subplot(3,1,1);
    histogram(error_x, 30);
    title('X Position Error Distribution');
    xlabel('X Error');
    ylabel('Frequency');
    grid on;

subplot(3,1,2);
    histogram(error_y, 30);
    title('Y Position Error Distribution');
    xlabel('Y Error');
    ylabel('Frequency');
    grid on;
    
subplot(3,1,3);
    histogram(error_z, 30);
    title('Z Position Error Distribution');
    xlabel('Z Error');
    ylabel('Frequency');
    grid on;

%Combined 3D Error Distribution
figure();
    histogram(error_3D, 30);
    title('Combined 3D Position Error Distribution');
    xlabel('3D Position Error');
    ylabel('Frequency');
    grid on;


%% Task 4: Kinematic Modeling

%Puts position data into a N x 3 matrix (N = number of rows)
P=[x_lowpass,y_lowpass,z_lowpass];
Ps = P;
V=zeros(size(Ps));
A=zeros(size(Ps));
%Finds the derivative of position to find velocity, 
%then the derivative of velocity to find acceleration.
%for j=1: X, j=2: Y and j=3: Z  
for j=1:3
    V(:,j)=gradient(Ps(:,j),time);
end
for j=1:3
    A(:,j)=gradient(V(:,j), time);
end
% Produces X Y and Z vectors for V and A.
Vx = V(:,1);
Vy = V(:,2);
Vz = V(:,3);
Ax = A(:,1);
Ay = A(:,2);
Az = A(:,3);
% Counts the total number of rows.
N = length(time);
% zeros function creates a matrix N rows deep and 3 columns wide of 0s
% This is purely for pre-allocating 
P_pred = zeros(N,3);
V_pred = zeros(N,3);
P_pred(1,:)=Ps(1,:);
V_pred(1,:)=V(1,:);
% Predict the next sample
% This fills the zero matricies with the respective predicted data
for k = 1:N-1
    % Predict position data 
    P_pred(k+1,:) = Ps(k,:)+V(k,:)*dt+0.5*A(k,:)*dt^2;
    % Predict velocity
    V_pred(k+1,:) = V(k,:) + A(k,:)*dt;
end
% Compare predicted and experimental position data
P_experiment = Ps;

% Rough estimation of flight-path yaw and pitch from filtered data,
Vx_fp = gradient(P_pred(:,1), dt); % horizontal width axis
Vy_fp = gradient(P_pred(:,2), dt); % vertical axis
Vz_fp = gradient(P_pred(:,3), dt); % horizontal depth axis

% Estimating Yaw = direction of travel in the horizontal x-z plane
yaw_pred = atan2d(Vz_fp, Vx_fp);

% Estimating Pitch = climb / descent angle relative to horizontal x-z plane
pitch_pred = atan2d(Vy_fp, hypot(Vx_fp, Vz_fp));

% Calculate prediction error
Error_P = P_experiment(2:end,:) - P_pred(2:end,:);
Error_V = V(2:end,:) - V_pred(2:end,:);
Error_Y = yaw_est-yaw_pred;
Error_Pit = pitch_est-pitch_pred;

% RMSE for each axis
RMSE_X = sqrt(mean(Error_P(:,1).^2));
RMSE_Y = sqrt(mean(Error_P(:,2).^2));
RMSE_Z = sqrt(mean(Error_P(:,3).^2));
% RMSE for yaw and pitch
RMSE_Yaw = sqrt(mean(Error_Y(:,1).^2));
RMSE_Pit = sqrt(mean(Error_Pit(:,1).^2));

% RMSE for each velocity

RMSE_VX = sqrt(mean(Error_V(:,1).^2));
RMSE_VY = sqrt(mean(Error_V(:,2).^2));
RMSE_VZ = sqrt(mean(Error_V(:,3).^2));

% Overall 3D position RMSE
RMSE_3DP = sqrt(mean(sum(Error_P.^2,2)));
% Overall 3D velocity RMSE
RMSE_3DV = sqrt(mean(sum(Error_V.^2,2)));

% RMSE displayed
fprintf('\nKinematic ERROR METRICS\n');
fprintf('--------------------------------------\n');
fprintf('RMSE X = %.4f\n', RMSE_X);
fprintf('RMSE Y = %.4f\n', RMSE_Y);
fprintf('RMSE Z = %.4f\n', RMSE_Z);
fprintf('Overall 3DP RMSE = %.4f\n', RMSE_3DP);
fprintf('RMSE VX = %.1f\n', RMSE_VX);
fprintf('RMSE VY = %.1f\n', RMSE_VY);
fprintf('RMSE VZ = %.1f\n', RMSE_VZ);
fprintf('Overall 3DV RMSE = %.1f\n', RMSE_3DV);
fprintf('RMSE Yaw = %.3f\n', RMSE_Yaw);
fprintf('RMSE Pitch = %.3f\n', RMSE_Pit)
% Comparison of experimental and kinematic predicted data
% Position subplots
figure;
    subplot(3,1,1);
        plot(time, P_experiment(:,1),'b','LineWidth',1.5);
        hold on;
        plot(time, P_pred(:,1),'r--','LineWidth',1.5);
        ylabel('X Position (mm)');
        legend('Experiment','Kinematic','Location','eastoutside');
        title('X Position');
        grid on;
    
    subplot(3,1,2);
        plot(time, P_experiment(:,2),'b','LineWidth',1.5);
        hold on;
        plot(time, P_pred(:,2),'r--','LineWidth',1.5);
        ylabel('Y Position (mm)');
        legend('Experiment','Kinematic','Location','eastoutside');
        title('Y Position');
        grid on;
    
    subplot(3,1,3);
        plot(time, P_experiment(:,3),'b','LineWidth',1.5);
        hold on;
        plot(time, P_pred(:,3),'r--','LineWidth',1.5);
        ylabel('Z Position (mm)');
        xlabel('Time (s)');
        legend('Experiment','Kinematic','Location','eastoutside');
        title('Z Position');
        grid on;
% Velocity Subplots
figure;
    subplot(3,1,1);
        plot(time, Vx,'b','LineWidth',1.5);
        hold on;
        plot(time, V_pred(:,1),'r--','LineWidth',1.2);
        ylabel('X Velocity (mm/s)');
        legend('Experiment','Kinematic','Location','eastoutside');
        title('X Velocity');
        grid on;
    subplot(3,1,2);
        plot(time, Vy,'b','LineWidth',1.5);
        hold on;
        plot(time, V_pred(:,2),'r--','LineWidth',1.2);
        ylabel('Y Velocity (mm/s)');
        legend('Experiment','Kinematic','Location','eastoutside');
        title('Y Velocity');
        grid on;
    subplot(3,1,3);
        plot(time, Vz,'b','LineWidth',1.5);
        hold on;
        plot(time, V_pred(:,3),'r--','LineWidth',1.2);
        ylabel('Z Velocity (mm/s)');
        legend('Experiment','Kinematic','Location','eastoutside');
        title('Z Velocity');
        grid on;
% Orientation Subplots
figure;
    subplot(3,1,1)
        plot(time,yaw_est,'b','LineWidth',1.5);
        hold on;
        plot(time,yaw_pred,'r--','LineWidth',1.2);
        ylabel('Yaw Angle (deg)');
        legend('Estimated','Kinematic','Location','eastoutside');
        title('Yaw Angle');
        grid on;
    subplot(3,1,2)
        plot(time,pitch_est,'b','LineWidth',1.5);
            hold on;
            plot(time,pitch_pred,'r--','LineWidth',1.2);
            ylabel('Pitch Angle (deg)');
            legend('Estimated','Kinematic','Location','eastoutside');
            title('Pitch Angle');
            grid on;
%Instantaneous attitude/position/velocity error with respect to time
figure;
    plot(time(2:end),Error_P(:,1),'r--',time(2:end),Error_P(:,2),'g--',time(2:end),Error_P(:,3),'b--','LineWidth',1.2);
    xlabel('Time (s)');
    ylabel('Position Error (mm)');
    title('Prediction Error');
    legend('X Error','Y Error','Z Error','Location','eastoutside');
    grid on;
figure;
    plot(time(2:end),Error_V(:,1),'r--',time(2:end),Error_V(:,2),'g--',time(2:end),Error_V(:,3),'b--','LineWidth',1.2);
    xlabel('Time (s)');
    ylabel('Velocity Error (mm/s)');
    title('Prediction Error');
    legend('X Velocity Error','Y Velocity Error','Z Velocity Error','Location','eastoutside');
    grid on;
figure;
    plot(time,Error_Y,'r--',time,Error_Pit,'g--','LineWidth',1.2);
    xlabel('Time (s)');
    ylabel('Angle Error (deg)');
    title('Prediction Error');
    legend('Yaw Error','Pitch Error','Location','eastoutside');
    grid on;
