clc; % clear command window
clear; % clear work space
close all; % closes all existing figures

Take2 = 'Group 1 Take 1 Drone.csv'; % open the file for take 2 (NOTE: the name says Take 1 - check this is the file you want)

axis_name = {'x','y','z'};
% (pos_unit and to_mm - the position units - are set automatically in Task 1, once the data is loaded)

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
nMk = size(marker_data, 3); % number of platform markers (14)

% Typical position of each stationary marker. The MEDIAN is used instead of the mean so that a few
% glitched frames cannot drag a marker's position away from where it really sits.
marker_mean = squeeze(median(marker_data, 1, 'omitnan')); % 3 x nMk

marker_x = marker_mean(1,:);
marker_y = marker_mean(2,:);
marker_z = marker_mean(3,:);

x_raw = data_table {:,48};
y_raw = data_table {:,49};
z_raw = data_table {:,50};

% ---------- position units ----------
% Motive writes the unit in the first header line ("Length Units,Millimeters" or "Meters").
% If that line can't be read, guess from the size of the numbers (metres rarely exceed ~20; millimetres are in the hundreds+).
fid = fopen(Take2, 'r');
hdr_line = fgetl(fid);
fclose(fid);
unit_tok = regexp(hdr_line, 'Length Units"?,\s*"?(\w+)', 'tokens', 'once');
if ~isempty(unit_tok)
    in_mm = strcmpi(unit_tok{1}, 'Millimeters');
else
    in_mm = median(abs(marker_data(:)), 'omitnan') > 20;
end
if in_mm
    pos_unit = 'mm';  to_mm = 1;      % positions already in millimetres
else
    pos_unit = 'm';   to_mm = 1000;   % positions in metres -> x1000 gives millimetres
end
fprintf('position units: %s\n\n', pos_unit);

% ---------- screen the platform markers ----------
% The 14 markers belong to two platforms, and the drone lands on only one of them. A marker that is mostly
% missing, or sits on its own far from every other marker (a stray reflection / ghost marker), would corrupt the
% platform position and the noise estimates, so those markers are removed before anything else uses them.
manual_exclude = [];      % force-remove markers by number if the automatic screen misses one, e.g. [7]
link_dist = 800/to_mm;    % markers closer than this (800 mm) are treated as being on the same platform
min_valid = 0.5;          % a marker must have data in at least this fraction of frames

valid_frac = reshape(mean(~isnan(marker_data(:,1,:)), 1), 1, []); % 1 x nMk
ok = valid_frac >= min_valid & ~any(isnan(marker_mean), 1);       % 1 x nMk
status = repmat({'kept'}, 1, nMk);
status(~ok) = {'EXCLUDED: too few valid frames'};
ok(manual_exclude) = false;
status(manual_exclude) = {'EXCLUDED: manual'};

% join markers that are within link_dist of each other into groups (= platforms)
idx_ok = find(ok);
D = sqrt((marker_mean(1,idx_ok)' - marker_mean(1,idx_ok)).^2 + ...
         (marker_mean(2,idx_ok)' - marker_mean(2,idx_ok)).^2 + ...
         (marker_mean(3,idx_ok)' - marker_mean(3,idx_ok)).^2);
A_link = double(D < link_dist);
A_link(1:numel(idx_ok)+1:end) = 0;                  % no self-links
group = conncomp(graph(A_link));                    % platform label for each remaining marker
group_size = accumarray(group(:), 1);
alone = (group_size(group(:)) < 2)';                % 1 x numel(idx_ok): no neighbour within link_dist
ok(idx_ok(alone)) = false;
status(idx_ok(alone)) = {'EXCLUDED: no other marker nearby (stray)'};
if nnz(ok) < 2
    error('Fewer than 2 platform markers survived the screen - check link_dist, min_valid and manual_exclude.');
end

platform_id = zeros(1, nMk);                        % 0 = excluded, 1,2,... = platform number
[~,~,lab] = unique(group(~alone));
platform_id(idx_ok(~alone)) = lab(:)';

fprintf('platform marker screening (positions in mm)\n');
fprintf('--------------------------------------------------------------------------------\n');
fprintf('%6s %9s %10s %10s %10s %9s   %s\n', 'marker', 'valid %', 'x', 'y', 'z', 'platform', 'status');
for m = 1:nMk
    fprintf('%6d %9.1f %10.1f %10.1f %10.1f %9d   %s\n', m, 100*valid_frac(m), marker_mean(:,m)*to_mm, platform_id(m), status{m});
end
fprintf('%d of %d markers kept, forming %d platform(s)\n\n', nnz(ok), nMk, max(platform_id));

%% Task 2: Signal Conditioning & Noise Filtering

% Identify and quantify noise/dropouts in raw optical
%tracking data (e.g., marker occlusions, jitter). Design and compare digital filtering techniques
%to clean position signals.

% ---------- 2.1 Dropouts (marker occlusions) ----------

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

max_gap_s = 0.1; % gaps longer than this are bridged poorly by interpolation
if ~isempty(Missing_len) % if there are any missing data print the longest run of missing data in milliseconds
    fprintf('longest gap:      %d frames (%.1f ms)\n', max(Missing_len), 1000*max(Missing_len)/Sample_freq);
    fprintf('gaps longer than %.2f s: %d (interpolated values there are unreliable)\n', max_gap_s, sum(Missing_len > round(max_gap_s*Sample_freq)));
end
fprintf('\n');

% create adjustable cut off frequencies
Freq_low = 6;
Freq_high = 0.5;

% create cleaned versions of the raw data (gaps bridged by linear interpolation;
% 'EndValues','nearest' stops a gap at the very start/end being extrapolated to a wild value)
x_clean = fillmissing(x_raw,'linear','EndValues','nearest');
y_clean = fillmissing(y_raw,'linear','EndValues','nearest');
z_clean = fillmissing(z_raw,'linear','EndValues','nearest');
P_clean = [x_clean, y_clean, z_clean]; % N x 3 matrix, columns = x, y, z

%create the variables for the Butterworth filter
[b_low,a_low] = butter(2,Freq_low/(Sample_freq/2),"low");
[b_high,a_high] = butter(2,Freq_high/(Sample_freq/2),"high");

% create a lowpass for coordinate values
x_lowpass = filtfilt(b_low,a_low,x_clean);
y_lowpass = filtfilt(b_low,a_low,y_clean);
z_lowpass = filtfilt(b_low,a_low,z_clean);
P_lp = [x_lowpass, y_lowpass, z_lowpass];

% create a highpass for coordinate values
% (this removes the DC offset/slow drift, so it is NOT used to clean position - it only isolates
% the motion content above Freq_high and is shown on the spectrum plot below)
x_highpass = filtfilt (b_high,a_high,x_clean);
y_highpass = filtfilt (b_high,a_high,y_clean);
z_highpass = filtfilt (b_high,a_high,z_clean);

% ---------- 2.2 Quantify the noise ----------

% (a) tracking noise floor: the platform markers do not move, so their scatter about their own
%     mean position is pure optical-tracking jitter (no real motion mixed in)
%     (only the markers that passed the Task 1 screen are used, so a stray marker can't inflate the floor)
static_std = squeeze(std(marker_data(:,:,ok), 0, 1, 'omitnan')); % 3 x nKept : std per axis for each kept marker
floor_axis = sqrt(mean(static_std.^2, 2, 'omitnan'));            % 3 x 1     : RMS over the markers, per axis

fprintf('noise quantification\n');
fprintf('--------------------------------------\n');
fprintf('tracking noise floor, stationary markers (RMS of %d markers)\n', size(static_std,2));
fprintf('  x: %.3f mm | y: %.3f mm | z: %.3f mm\n', floor_axis*to_mm);

% (b) jitter on the flight data: what the chosen low-pass removes (includes any real vibration > Freq_low)
jitter = std(P_clean - P_lp, 0, 1); % 1 x 3
fprintf('flight jitter, std of residual about the %.1f Hz low-pass\n', Freq_low);
fprintf('  x: %.3f mm | y: %.3f mm | z: %.3f mm\n', jitter*to_mm);

% (c) isolated spikes (e.g. marker swaps / re-acquisition glitches): large residual against a 5-point median
spike_mask = isoutlier(P_clean - movmedian(P_clean,5), 'median', 'ThresholdFactor', 6); % N x 3 logical
fprintf('spikes (>6 scaled MAD from 5-pt median): x: %d | y: %d | z: %d\n\n', sum(spike_mask,1));

% ---------- 2.3 Design and compare filters ----------
% All candidates are zero-phase (no time lag), so they can be compared fairly:
%   Butterworth LP : 2nd order applied with filtfilt (forward + backward -> 4th-order magnitude response, -6 dB at fc)
%   Moving average : ~0.1 s window (-3 dB point is roughly 0.443*fs/N = 4 Hz)
%   Savitzky-Golay : cubic polynomial fitted over ~0.2 s, keeps peaks better than a plain average
%   Moving median  : rejects isolated spikes but leaves most of the jitter
fc_list = unique([3, Freq_low, 10]);   % Butterworth cut-offs to compare
nBW     = numel(fc_list);
iSel    = find(fc_list == Freq_low);   % the cut-off used for the rest of the script

ma_win   = 2*round(0.05*Sample_freq) + 1;  % 13 samples at 120 Hz
sg_order = 3;
sg_frame = 2*round(0.10*Sample_freq) + 1;  % 25 samples at 120 Hz (must be odd and > sg_order)
med_win  = 7;

nM          = nBW + 3;
method_name = cell(1,nM);
P_f         = cell(1,nM);   % P_f{k} is the N x 3 filtered position from method k
for k = 1:nBW
    [b_k,a_k]      = butter(2, fc_list(k)/(Sample_freq/2), 'low');
    P_f{k}         = filtfilt(b_k, a_k, P_clean);
    method_name{k} = sprintf('Butterworth LP %g Hz', fc_list(k));
end
P_f{nBW+1} = movmean(P_clean, ma_win);
P_f{nBW+2} = sgolayfilt(P_clean, sg_order, sg_frame);
P_f{nBW+3} = movmedian(P_clean, med_win);   % window shrinks at the ends (no zero-padding artefacts)
method_name{nBW+1} = sprintf('Moving average (%d pt)', ma_win);
method_name{nBW+2} = sprintf('Savitzky-Golay (order %d, %d pt)', sg_order, sg_frame);
method_name{nBW+3} = sprintf('Moving median (%d pt)', med_win);

% metrics (x, y, z pooled). There is no ground truth, so:
%   RMSE / std of residual = how much each filter removes (noise + any real signal it distorts)
%   RMS acceleration       = how noisy the differentiated signal is (lower = smoother)
%   max speed              = how much the filter flattens genuine fast motion (heavy smoothing lowers it)
ddt = @(P) [gradient(P(:,1),dt), gradient(P(:,2),dt), gradient(P(:,3),dt)]; % column-wise d/dt

acc_label = sprintf('RMS acc (%s/s^2)', pos_unit);
spd_label = sprintf('max speed (%s/s)', pos_unit);
fprintf('filter comparison (residual = unfiltered - filtered)\n');
fprintf('------------------------------------------------------------------------------------\n');
fprintf('%-34s %10s %10s %18s %16s\n', 'method', 'RMSE (mm)', 'std (mm)', acc_label, spd_label);

V0 = ddt(P_clean);  A0 = ddt(V0);
fprintf('%-34s %10s %10s %18.2f %16.3f\n', 'Unfiltered (gaps interpolated)', '-', '-', ...
        sqrt(mean(A0(:).^2)), max(sqrt(sum(V0.^2,2))));
for k = 1:nM
    R = P_clean - P_f{k};
    V = ddt(P_f{k});  A = ddt(V);
    fprintf('%-34s %10.3f %10.3f %18.2f %16.3f\n', method_name{k}, ...
            sqrt(mean(R(:).^2))*to_mm, std(R(:))*to_mm, sqrt(mean(A(:).^2)), max(sqrt(sum(V.^2,2))));
end
fprintf('\nselected filter: %s\n\n', method_name{iSel});

% ---------- 2.4 Figures for the comparison ----------
cols = lines(nM);

% region of fastest vertical motion: where filter distortion shows up most
[~,iFast] = max(abs(gradient(P_lp(:,2),dt)));
zi = time >= time(iFast)-0.75 & time <= time(iFast)+0.75;

figure('Name','Task 2: filter comparison');
subplot(2,1,1);
    plot(time, P_clean(:,2), 'Color',[0.7 0.7 0.7], 'LineWidth',3);
    hold on;
    plot(time, P_lp(:,2), 'b');
    plot(time(Missing_Frame), P_clean(Missing_Frame,2), 'r.', 'MarkerSize',12);
    ylabel(sprintf('y position (%s)', pos_unit));
    xlabel('time (s)');
    title('vertical position: raw vs selected Butterworth low-pass');
    legend('raw (gaps interpolated)', sprintf('Butterworth LP %g Hz', Freq_low), 'interpolated samples', 'Location','best');
    grid on;
    hold off;
subplot(2,1,2);
    plot(time(zi), P_clean(zi,2), 'Color',[0.7 0.7 0.7], 'LineWidth',3);
    hold on;
    for k = 1:nM
        plot(time(zi), P_f{k}(zi,2), 'Color', cols(k,:));
    end
    ylabel(sprintf('y position (%s)', pos_unit));
    xlabel('time (s)');
    title('zoom on the fastest vertical motion: all filters');
    legend([{'raw'}, method_name], 'Location','best');
    grid on;
    hold off;

% power spectrum: shows where the motion energy sits and where the noise floor starts,
% which is what the cut-off frequencies should be justified against
figure('Name','Task 2: spectrum');
for k = 1:3
    subplot(3,1,k);
    [Pxx_raw, f_hz] = pwelch(detrend(P_clean(:,k)), [], [], [], Sample_freq);
    Pxx_lp          = pwelch(detrend(P_lp(:,k)),    [], [], [], Sample_freq);
    semilogy(f_hz, Pxx_raw, 'Color',[0.6 0.6 0.6], 'LineWidth',2);
    hold on;
    semilogy(f_hz, Pxx_lp, 'b');
    xline(Freq_high, '--g');
    xline(Freq_low,  '--r');
    xlim([0 Sample_freq/2]);
    ylabel(sprintf('PSD (%s^2/Hz)', pos_unit));
    title(sprintf('%s position spectrum', axis_name{k}));
    if k == 1
        legend('raw', sprintf('low-pass %g Hz', Freq_low), sprintf('high-pass fc %g Hz', Freq_high), sprintf('low-pass fc %g Hz', Freq_low), 'Location','northeast');
    end
    if k == 3
        xlabel('frequency (Hz)');
    end
    grid on;
    hold off;
end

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

% total speed
speed = sqrt(x_velocity.^2 + y_velocity.^2 + z_velocity.^2);

% which platform did the drone land on? The one whose markers are closest (in the horizontal x-z plane) to where
% the drone ends up. The other platform is still drawn on the plots but is not used for the landing offset.
kept = find(platform_id > 0);
[~,iNear] = min(hypot(marker_x(kept) - x_lowpass(end), marker_z(kept) - z_lowpass(end)));
land_id = platform_id(kept(iNear));
L = find(platform_id == land_id);                    % markers of the platform landed on
O = find(platform_id > 0 & platform_id ~= land_id);  % markers of any other platform
plat_c = mean(marker_mean(:,L), 2);                  % 3 x 1 = [x; y; z] centre of the landing platform's markers
fprintf('landed on platform %d (markers %s)\n\n', land_id, num2str(L));

% display the motion info
fprintf('motion summary (x,y,z), positions in %s\n', pos_unit);
fprintf('--------------------------------------\n');
fprintf('start position:       %.2f , %.2f , %.2f\n',x_lowpass(1), y_lowpass(1), z_lowpass(1));
fprintf('end position:         %.2f , %.2f , %.2f\n',x_lowpass(end), y_lowpass(end), z_lowpass(end));
fprintf('max position:         %.2f , %.2f, %.2f\n',max(x_lowpass),max(y_lowpass),max(z_lowpass));
fprintf('range of position:    %.2f , %.2f , %.2f\n',max(x_lowpass)-min(x_lowpass),max(y_lowpass)-min(y_lowpass),max(z_lowpass)-min(z_lowpass));
fprintf('directional velocity: %.2f , %.2f , %.2f\n',max(abs(x_velocity)),max(abs(y_velocity)),max(abs(z_velocity)));
fprintf('flight duration:      %.2f s | max speed: %.2f %s/s\n', time(end)-time(1), max(speed), pos_unit);

% landing offset from the centre of the landing platform's markers. Assumes the recording ends once the drone has landed.
% The vertical figure also contains the fixed height between the drone's rigid-body origin and the marker plane,
% so read it as a consistency check rather than an absolute gap.
land_xz = hypot(x_lowpass(end)-plat_c(1), z_lowpass(end)-plat_c(3));
land_y  = y_lowpass(end) - plat_c(2);
fprintf('final offset from landing platform centre: horizontal %.1f mm | vertical %.1f mm\n\n', land_xz*to_mm, land_y*to_mm);

% multi-axis time series plots
figure();
subplot(3,1,1);
    plot(time,x_clean,'Color',[0.7 0.7 0.7],'LineWidth',3);
    hold on;
    plot(time,x_lowpass);
    ylabel(sprintf('x position (%s)', pos_unit));
    xlabel('time (s)');
    title('x compared with time');
    legend('raw x','low-pass x');
    grid on;
    hold off;
subplot(3,1,2);
    plot(time,z_clean,'Color',[0.7 0.7 0.7],'LineWidth',3);
    hold on;
    plot(time,z_lowpass);
    ylabel(sprintf('z position (%s)', pos_unit));
    xlabel('time (s)');
    title('z compared with time');
    legend('raw z','low-pass z');
    grid on;
    hold off;
subplot(3,1,3);
    plot(time,y_clean,'Color',[0.7 0.7 0.7],'LineWidth',3);
    hold on;
    plot(time,y_lowpass);
    ylabel(sprintf('y position (%s)', pos_unit));
    xlabel('time (s)');
    title('y compared with time');
    legend('raw y','low-pass y');
    grid on;
    hold off;

% velocity and acceleration time series (left column = velocity, right column = acceleration)
V = [x_velocity, y_velocity, z_velocity];
A = [x_acceleration, y_acceleration, z_acceleration];
figure('Name','Task 3: velocity and acceleration');
for k = 1:3
    subplot(3,2,2*k-1);
        plot(time, V(:,k));
        ylabel(sprintf('v_%s (%s/s)', axis_name{k}, pos_unit));
        if k == 1, title(sprintf('velocity (from %g Hz low-pass)', Freq_low)); end
        if k == 3, xlabel('time (s)'); end
        grid on;
    subplot(3,2,2*k);
        plot(time, A(:,k));
        ylabel(sprintf('a_%s (%s/s^2)', axis_name{k}, pos_unit));
        if k == 1, title('acceleration'); end
        if k == 3, xlabel('time (s)'); end
        grid on;
end

% spatial 3D trajectory reconstruction
figure();
plot3(x_lowpass,z_lowpass,y_lowpass);
grid on;
xlabel('x');
ylabel('z');
zlabel('y');

hold on;
scatter3(x_lowpass(1), z_lowpass(1), y_lowpass(1), 80, 'g', 'filled');
scatter3(x_lowpass(end), z_lowpass(end), y_lowpass(end), 80, 'r', 'filled');

scatter3(marker_x(L), marker_z(L), marker_y(L), 45, 'k', 'filled');
scatter3(marker_x(O), marker_z(O), marker_y(O), 45, [0.6 0.6 0.6], 'filled', 'MarkerEdgeColor','k');

legend('Flight Path', 'Start', 'End', 'Landing platform', 'Other platform');
axis equal;
hold off;

% 3D trajectory coloured by speed (y is vertical in Motive, so it is plotted on the vertical axis)
figure('Name','Task 3: trajectory coloured by speed');
scatter3(x_lowpass, z_lowpass, y_lowpass, 8, speed, 'filled');
hold on;
scatter3(x_lowpass(1),   z_lowpass(1),   y_lowpass(1),   80, 'g', 'filled', 'MarkerEdgeColor','k');
scatter3(x_lowpass(end), z_lowpass(end), y_lowpass(end), 80, 'r', 'filled', 'MarkerEdgeColor','k');
scatter3(marker_x(L), marker_z(L), marker_y(L), 45, 'k', 'filled');
scatter3(marker_x(O), marker_z(O), marker_y(O), 45, [0.6 0.6 0.6], 'filled', 'MarkerEdgeColor','k');
cb = colorbar;
cb.Label.String = sprintf('speed (%s/s)', pos_unit);
xlabel(sprintf('x (%s)', pos_unit));
ylabel(sprintf('z (%s)', pos_unit));
zlabel(sprintf('y (%s)', pos_unit));
title('flight path coloured by speed');
legend('Flight path','Start','End','Landing platform','Other platform','Location','best');
grid on;
axis equal;
hold off;

% top-down and side views: easier to judge the landing position than the 3D view
figure('Name','Task 3: top and side views');
subplot(1,2,1);
    plot(x_lowpass, z_lowpass, 'b');
    hold on;
    plot(x_lowpass(1),   z_lowpass(1),   'go', 'MarkerFaceColor','g', 'MarkerSize',8);
    plot(x_lowpass(end), z_lowpass(end), 'ro', 'MarkerFaceColor','r', 'MarkerSize',8);
    plot(marker_x(L), marker_z(L), 'ks', 'MarkerFaceColor','k');
    plot(marker_x(O), marker_z(O), 'ks', 'MarkerFaceColor',[0.6 0.6 0.6]);
    xlabel(sprintf('x (%s)', pos_unit));
    ylabel(sprintf('z (%s)', pos_unit));
    title('top view (x-z)');
    legend('Flight path','Start','End','Landing platform','Other platform','Location','best');
    axis equal; grid on;
    hold off;
subplot(1,2,2);
    plot(x_lowpass, y_lowpass, 'b');
    hold on;
    plot(x_lowpass(1),   y_lowpass(1),   'go', 'MarkerFaceColor','g', 'MarkerSize',8);
    plot(x_lowpass(end), y_lowpass(end), 'ro', 'MarkerFaceColor','r', 'MarkerSize',8);
    plot(marker_x(L), marker_y(L), 'ks', 'MarkerFaceColor','k');
    plot(marker_x(O), marker_y(O), 'ks', 'MarkerFaceColor',[0.6 0.6 0.6]);
    xlabel(sprintf('x (%s)', pos_unit));
    ylabel(sprintf('y (%s)', pos_unit));
    title('side view (x-y)');
    axis equal; grid on;
    hold off;

% error distribution metrics
% Flight residual = unfiltered - low-pass. With no external ground truth it estimates the measurement noise
% on the flight data; the stationary-marker deviations (bottom row) are an independent estimate of the same thing.
R_flight = P_clean - P_lp; % N x 3

fprintf('error distribution metrics (mm)\n');
fprintf('--------------------------------------\n');
fprintf('%-30s %9s %9s %9s\n', '', 'x', 'y', 'z');
fprintf('%-30s %9.3f %9.3f %9.3f\n', 'flight residual RMSE',          sqrt(mean(R_flight.^2,1))*to_mm);
fprintf('%-30s %9.3f %9.3f %9.3f\n', 'flight residual std',           std(R_flight,0,1)*to_mm);
fprintf('%-30s %9.3f %9.3f %9.3f\n', 'flight residual mean (bias)',   mean(R_flight,1)*to_mm);
fprintf('%-30s %9.3f %9.3f %9.3f\n', 'flight residual max |error|',   max(abs(R_flight),[],1)*to_mm);
fprintf('%-30s %9.3f %9.3f %9.3f\n\n', 'stationary marker noise (RMS)', floor_axis'*to_mm);

figure('Name','Task 3: error distributions');
for k = 1:3
    % top row: flight residuals
    subplot(2,3,k);
    r = R_flight(:,k)*to_mm;
    histogram(r, 'Normalization','pdf', 'FaceColor',[0.3 0.5 0.8]);
    hold on;
    xx = linspace(min(r), max(r), 200);
    mu = mean(r);  sg = std(r);
    plot(xx, exp(-(xx-mu).^2/(2*sg^2))/(sg*sqrt(2*pi)), 'r', 'LineWidth',1.5);
    title(sprintf('flight residual, %s axis', axis_name{k}));
    xlabel('error (mm)');
    ylabel('probability density');
    grid on;
    hold off;

    % bottom row: deviation of the (screened) stationary markers from their own mean
    subplot(2,3,3+k);
    M = squeeze(marker_data(:,k,ok));     % N x nKept
    d = M - mean(M, 1, 'omitnan');
    d = d(~isnan(d))*to_mm;
    histogram(d, 'Normalization','pdf', 'FaceColor',[0.4 0.7 0.4]);
    hold on;
    xx = linspace(min(d), max(d), 200);
    mu = mean(d);  sg = std(d);
    plot(xx, exp(-(xx-mu).^2/(2*sg^2))/(sg*sqrt(2*pi)), 'r', 'LineWidth',1.5);
    title(sprintf('stationary markers, %s axis', axis_name{k}));
    xlabel('deviation from mean (mm)');
    ylabel('probability density');
    grid on;
    hold off;
end


%% Task 4: Kinematic Modeling

%Construct a kinematic model of the drone’s descent profile toward the
%static platform.