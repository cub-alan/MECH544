%% Group members name | student number 
%--------------------------------------
% Jacob Holwill       | 10859926
% Thomas McHenry      | 10863323
% William Shickle     | 10868386
% Calder Bennetts     | 10779989

%% set up

% Clear all existing data and plots
clc;
clear;
close all;

% Simulation settings
dt = 1/120;       % Time step (same as Coursework 1)
Sim_Max = 15;     % Maximum simulation time (Seconds)
g = 9.81;         % Gravitational acceleration (m/s^2)

%% Task1 - Platform and drone parameters

% Platform
% Set P.Axis_Amp and P.Rotational_Amp to zero for a stationary platform

P.Center = [0 0.4 0];  % Centre of the platform
P.Drone_on_Platform = 0.02; % Drone centre height above the deck when landed
P.Freq = 0.4; % Frequency of platform motion
P.Axis_Amp = [0.02 0.03 0.02]; % Platform movement amplitude: x, y, z
P.Rotational_Amp = deg2rad([4 3 4]);% Rotation amplitude: x, y, z
P.Phase = [0 pi/3 pi/2 0 pi/4 pi/5];% Phase shifts: x, y, z, rotation x, y, z

% Drone: starting state
P.Drone_Start_Position = [1.5 1.2 0.8];  % Initial drone position
P.Drone_Start_Orientation = deg2rad([0 60 0]); % Initial drone orientation

% Drone: motion model
P.Velocity_Time_Const = 0.25;% How quickly velocity follows its command
P.Attitude_Time_Const = 0.1; % How quickly drone tilt follows acceleration
P.Yaw_Gain = 1; % Yaw control gain
P.Max_Yaw_Rate = deg2rad(45); % Maximum yaw rate

% Drone: approach and landing controller
P.Approach_Velocity = 1.5; % Horizontal position gain
P.Approach_SpeedLim = 0.6; % Maximum horizontal approach speed
P.Altitude = 2;% Altitude hold gain (stages A and B)
P.Landing_Area_error = 0.05; % Maximum horizontal error for landing area
P.Settle_Time = 0.5; % Time inside landing area before descent
P.Descent_Gain = 1.5;% Gain controlling descent speed
P.Descent_SpeedLim = 0.3;  % Maximum descent speed
P.Hight_Aim = -0.05; % Target height relative to the landed position
P.Landed = 0.02; % Landing height tolerance

% Platform and drone dimensions
P.Platform_Width_Half = 0.15; % Half-width of the platform
P.Drone_Size_Half = 0.065; % Half-width of the drone


% Initialise simulation

Max_Timestamps = round(Sim_Max/dt);

% Data logging
L.Time = nan(Max_Timestamps+1,1);
L.Drone_Position = nan(Max_Timestamps+1,3);
L.Drone_Orientation = nan(Max_Timestamps+1,3);
L.Platform_Position = nan(Max_Timestamps+1,3);
L.Platform_Orientation = nan(Max_Timestamps+1,3);
L.Height_Above_Deck = nan(Max_Timestamps+1,1);
L.Stage = nan(Max_Timestamps+1,1);

% Initial drone state
Drone.Position = P.Drone_Start_Position;
Drone.Velocity = [0 0 0];
Drone.Orientation = P.Drone_Start_Orientation;

% Initial altitude target
Y_Hold = P.Drone_Start_Position(2);

% Landing controller states
Time_in_Area = 0;
Descending = false;
Has_Landed = false;


% Run simulation

for k = 1:Max_Timestamps+1
    % Current simulation time
    Current_Time = (k-1)*dt;
    % Calculate current platform position, orientation and velocity
    [Platform_Position, Platform_Orientation, Platform_Velocity] = platform_pose(P,Current_Time);
    % Platform rotation matrix
    Platform_Rotation = rot_mat(Platform_Orientation);
    % Drone position relative to the platform coordinate frame
    Relative_Position = (Platform_Rotation'*(Drone.Position-Platform_Position)')';
    % Height relative to the expected landed position
    Height_Above_Deck = Relative_Position(2)-P.Drone_on_Platform;
    % Horizontal position error in the world coordinate frame
    Horizontal_Error = Platform_Position([1 3])-Drone.Position([1 3]);
    % Distance from the centre of the landing deck
    Landing_Error = hypot(Relative_Position(1),Relative_Position(3));

    % Determine landing stage
    if Landing_Error <= P.Landing_Area_error
        Time_in_Area = Time_in_Area + dt;
    else
        Time_in_Area = 0;
    end
    % Start descent after remaining inside the landing area
    % for the required settling time
    if ~Descending && Time_in_Area >= P.Settle_Time
        Descending = true;
    end
    % Stage identification
    if Has_Landed
        Stage = 4;
    elseif Descending
        Stage = 3;
    elseif Time_in_Area > 0
        Stage = 2;
    else
        Stage = 1;
    end

    %Log simulation data
    L.Time(k) = Current_Time;
    L.Drone_Position(k,:) = Drone.Position;
    L.Drone_Orientation(k,:) = Drone.Orientation;
    L.Platform_Position(k,:) = Platform_Position;
    L.Platform_Orientation(k,:) = Platform_Orientation;
    L.Height_Above_Deck(k) = Height_Above_Deck;
    L.Stage(k) = Stage;
    % Stop once landing has been registered
    if Has_Landed
        break;
    end
    % Stop when maximum simulation time is reached
    if k == Max_Timestamps+1
        break;
    end

    % Calculate velocity commands
    % Horizontal velocity command towards platform centre
    Horizontal_Velocity_Command =  P.Approach_Velocity*Horizontal_Error + Platform_Velocity([1 3]);
    % Limit horizontal approach speed
    Horizontal_Speed = hypot(  Horizontal_Velocity_Command(1),Horizontal_Velocity_Command(2));
    if Horizontal_Speed > P.Approach_SpeedLim
        Horizontal_Velocity_Command = Horizontal_Velocity_Command * (P.Approach_SpeedLim/Horizontal_Speed);
    end
    % Vertical velocity command
    if Descending
        % Descend relative to the platform's vertical movement
        Vertical_Velocity_Command = Platform_Velocity(2) - min(P.Descent_Gain*max(Height_Above_Deck-P.Hight_Aim,0),  P.Descent_SpeedLim);
    else
        % Maintain starting altitude during approach and settling
        Vertical_Velocity_Command =  P.Altitude*(Y_Hold-Drone.Position(2));
    end
    % Combine horizontal and vertical velocity commands
    Velocity_Command = [ Horizontal_Velocity_Command(1), Vertical_Velocity_Command,Horizontal_Velocity_Command(2)];

    % Drone motion model
    % First-order response between commanded velocity and actual velocity
    Velocity_Change = (Velocity_Command-Drone.Velocity) * (dt/P.Velocity_Time_Const);
    % Calculate acceleration
    Acceleration = Velocity_Change/dt;
    % Update velocity
    Drone.Velocity = Drone.Velocity+Velocity_Change;
    % Update position
    Drone.Position = Drone.Position+dt*Drone.Velocity;
    %Drone orientation model
    % Roll response from acceleration in the z direction
    Drone.Orientation(1) = Drone.Orientation(1) + dt*(atan(Acceleration(3)/g)-Drone.Orientation(1)) /P.Attitude_Time_Const;
    % Pitch response from acceleration in the x direction
    Drone.Orientation(3) = Drone.Orientation(3) +  dt*(-atan(Acceleration(1)/g)-Drone.Orientation(3)) /P.Attitude_Time_Const;
    % Calculate yaw error relative to platform
    Yaw_Error = atan2( sin(Platform_Orientation(2)-Drone.Orientation(2)), cos(Platform_Orientation(2)-Drone.Orientation(2)));
    % Calculate and limit yaw rate
    Yaw_Rate_Command = P.Yaw_Gain*Yaw_Error;
    Yaw_Rate_Command = max( -P.Max_Yaw_Rate, min(P.Max_Yaw_Rate,Yaw_Rate_Command));
    % Update drone yaw
    Drone.Orientation(2) = Drone.Orientation(2)+dt*Yaw_Rate_Command;

    % Check for touchdown
    % Calculate platform pose at the end of the current time step
    [Platform_Position_End,Platform_Orientation_End] = platform_pose(P,Current_Time+dt);

    Platform_Rotation_End = rot_mat(Platform_Orientation_End);

    % Calculate drone position relative to platform at touchdown
    Relative_Position_End = (Platform_Rotation_End'*(Drone.Position-Platform_Position_End)')';

    Height_Above_Deck_End = Relative_Position_End(2)-P.Drone_on_Platform;

    % Register landing when descending and within landing tolerance
    if Descending && Height_Above_Deck_End <= P.Landed
        Has_Landed = true;
    end

end

% Remove unused log entries
Log_Fields = fieldnames(L);
for Field_Index = 1:numel(Log_Fields)
    Current_Field = Log_Fields{Field_Index};
    Current_Data = L.(Current_Field);
    L.(Current_Field) = Current_Data(1:k,:);
end

% Display simulation results

Stage_Names = {'A approach','B settle','C descent','D touchdown'};
Stage_Start_Times = nan(1,4);
fprintf('\nStages of the simulated landing:\n');

for Stage_Number = 1:4
    Stage_Index = find(L.Stage == Stage_Number,1,'first');
    if isempty(Stage_Index)
        fprintf('  %-13s not reached\n',Stage_Names{Stage_Number});
    else
        Stage_Start_Times(Stage_Number) = L.Time(Stage_Index);
        fprintf('  %-13s from %.2f s\n', Stage_Names{Stage_Number},Stage_Start_Times(Stage_Number));
    end
end

% Display touchdown results
if Has_Landed
    Final_Index = length(L.Time);
    % Platform orientation at touchdown
    Platform_Rotation = rot_mat(L.Platform_Orientation(Final_Index,:));
    % Drone position relative to platform
    Relative_Position = (Platform_Rotation' * (L.Drone_Position(Final_Index,:)- L.Platform_Position(Final_Index,:))')';

    % Relative orientation between drone and platform
    Relative_Rotation = Platform_Rotation' * rot_mat(L.Drone_Orientation(Final_Index,:));

    % Calculate angular difference
    Orientation_Error = rad2deg(acos(min(1,max(-1,(trace(Relative_Rotation)-1)/2))));

    fprintf(['\nTouchdown at %.2f s: %.1f mm from the deck centre, ' '%.2f degrees between the drone and the deck\n'], L.Time(Final_Index), 1000*hypot(Relative_Position(1),Relative_Position(3)),Orientation_Error);
else
    fprintf('\nThe drone did not touch down within %.0f seconds\n',Sim_Max);
end

%  Flight path by stage

% Colours for each landing stage
Stage_Colours = [ 0.2 0.4 0.8;0.9 0.6 0.1;0.2 0.7 0.3;0.8 0.2 0.2];

% Square corners in the platform's own coordinate frame
Square_Corners = [  -1 0 -1;1 0 -1;1 0  1; -1 0  1];
figure();
hold on;
% Plot drone flight path for each stage
Stage_Handles = gobjects(1,3);

for Stage_Number = 1:3
    Stage_Mask = L.Stage == Stage_Number;
    Stage_Handles(Stage_Number) = plot3( L.Drone_Position(Stage_Mask,1), L.Drone_Position(Stage_Mask,3), L.Drone_Position(Stage_Mask,2), '.', 'Color',Stage_Colours(Stage_Number,:), 'MarkerSize',8);
end

% Draw platform and drone at start and end of simulation
Plot_Indexes = [1 length(L.Time)];

for Plot_Index = Plot_Indexes
    % Platform deck corners
    Deck_Corners = L.Platform_Position(Plot_Index,:) + P.Platform_Width_Half*Square_Corners* rot_mat(L.Platform_Orientation(Plot_Index,:))';
    % Drone body corners
    Drone_Corners = L.Drone_Position(Plot_Index,:) +  P.Drone_Size_Half*Square_Corners* rot_mat(L.Drone_Orientation(Plot_Index,:))';
    % Draw platform
    patch('XData',Deck_Corners(:,1),'YData',Deck_Corners(:,3), 'ZData',Deck_Corners(:,2), 'FaceColor',[0.6 0.7 0.9], 'FaceAlpha',0.4);
    % Draw drone
    patch( 'XData',Drone_Corners(:,1), 'YData',Drone_Corners(:,3), 'ZData',Drone_Corners(:,2), 'FaceColor',[0.9 0.4 0.3]);
end
axis equal;
grid on;
view(35,25);
xlabel('x (m)');
ylabel('z (m)');
zlabel('y (m)');
legend(Stage_Handles,Stage_Names(1:3),'Location','best');
title('Flight path by stage; deck (blue) and drone (red) ''at the start and end');
hold off;
% Figure 2 - Drone and platform position and orientation against time
Position_Labels = 'xyz';
Orientation_Labels = { 'about x', 'yaw (about y)', 'about z'};

figure();
for Coordinate_Index = 1:3
    % Position graphs
    subplot(2,3,Coordinate_Index);
    plot(L.Time,L.Drone_Position(:,Coordinate_Index), ...
        'LineWidth',1.2);
    hold on;
    plot(L.Time,L.Platform_Position(:,Coordinate_Index), '--','LineWidth',1.2);
    % Mark the beginning of each stage
    if Coordinate_Index == 2
        for Stage_Number = 2:4
            if ~isnan(Stage_Start_Times(Stage_Number))
                xline(Stage_Start_Times(Stage_Number), ':',Stage_Names{Stage_Number}(1));
            end
        end
    end
    xlabel('Time (s)');
    ylabel(sprintf('%s position (m)',Position_Labels(Coordinate_Index)));
    if Coordinate_Index == 1
        legend('Drone','Platform','Location','best');
    end
    grid on;
    hold off;
    % Orientation graphs
    subplot(2,3,3+Coordinate_Index);
        plot(L.Time,rad2deg(L.Drone_Orientation(:,Coordinate_Index)), 'LineWidth',1.2);
        hold on;
        plot(L.Time,rad2deg(L.Platform_Orientation(:,Coordinate_Index)), '--','LineWidth',1.2);
        xlabel('Time (s)');
        ylabel(sprintf('%s (deg)', Orientation_Labels{Coordinate_Index}));
        grid on;
        hold off;
end

sgtitle('Drone (solid) and platform (dashed): position and orientation');


%% task 2
%2. Investigation of Landing Performance: Use the simulation to investigate how changes in
%selected parameters affect the landing outcome. Possible parameters include Initial drone
%position, Initial drone orientation, Approach velocity, Descent velocity, Landing
%position, Landing timing, Platform position and/or orientation. Students should conduct a
%systematic simulation study and identify the effect of these parameters on landing
%performance.

% Baseline = the Task 1 parameters defined above (P is not modified below)
P0 = P;
P0.Tilt = [0 0 0];          % static platform tilt [rad] (x,y,z) - used by Task 2 only
P0.Target_Offset = [0 0];    % landing point on the deck, deck frame [x z] in m

% Success criteria (state these in your report; change if your brief differs)
Pos_Limit = P0.Platform_Width_Half - P0.Drone_Size_Half; % drone footprint stays on deck [m]
Ori_Limit = 10;                                          % max drone-deck angle [deg]

R0 = run_landing(P0,dt,Sim_Max);
fprintf('\nTask 2 baseline: landed=%d, t=%.2f s, pos err=%.1f mm, orientation err=%.2f deg, rel. speed=%.3f m/s\n', ...
    R0.landed,R0.tLand,1000*R0.posErr,R0.oriErr,R0.relSpeed);

% Part A - one-at-a-time sweeps (15 parameters)
sw = [ ...
 mk('StartX',        [0.5 1 1.5 2 3 4],            'Initial x offset [m]');
 mk('StartHeight',   [0.6 0.9 1.2 1.6 2.0 2.4],    'Initial height y [m]');
 mk('StartZ',        [-1.5 -0.5 0.2 0.8 1.5 2.5],  'Initial z offset [m]');
 mk('StartYaw',      [-150 -90 -30 0 30 60 90 150],'Initial yaw [deg]');
 mk('ApproachSpeed', 0.2:0.2:1.6,                  'Max approach speed [m/s]');
 mk('DescentSpeed',  0.1:0.1:1.0,                  'Max descent speed [m/s]');
 mk('SettleTime',    0:0.5:3,                      'Settle time (landing timing) [s]');
 mk('AreaTol',       [0.01 0.02 0.05 0.1 0.15],    'Landing-area tolerance [m]');
 mk('PlatTransScale',[0 0.5 1 2 3 5],              'Platform translation amp. x');
 mk('PlatRotScale',  [0 0.5 1 2 3 5],              'Platform rotation amp. x');
 mk('PlatFreq',      [0.1 0.2 0.4 0.6 0.8 1 1.5],  'Platform frequency [Hz]');
 mk('TargetOffX',    [0 0.02 0.04 0.06],           'Landing point offset on deck, x [m]');
 mk('PlatOffX',      [-0.2 -0.1 0 0.1 0.2],        'Platform x position shift [m]');
 mk('PlatTilt',      [0 2 5 10 15],                'Static platform tilt about x [deg]');
 mk('PlatPhase',     0:45:315,                     'Platform motion phase shift [deg]')];
nS = numel(sw); rows = {};
for s = 1:nS
    v = sw(s).vals; n = numel(v);
    res(s).pos = nan(1,n); res(s).ori = res(s).pos; res(s).tLand = res(s).pos;
    res(s).vrel = res(s).pos; res(s).ok = false(1,n); res(s).landed = false(1,n);
    for i = 1:n
        P_run = apply_param(P0, sw(s).name, v(i));
        R = run_landing(P_run,dt,Sim_Max);
        ok = R.landed && R.deckErr <= Pos_Limit && R.oriErr <= Ori_Limit;
        res(s).pos(i) = 1000*R.posErr; res(s).ori(i) = R.oriErr;
        res(s).tLand(i) = R.tLand;     res(s).vrel(i) = R.relSpeed;
        res(s).ok(i) = ok;             res(s).landed(i) = R.landed;
        rows(end+1,:) = {sw(s).name, v(i), R.landed, 1000*R.posErr, R.oriErr, ...
                         R.tLand, R.relSpeed, ok}; %#ok<SAGROW>
    end
end
T = cell2table(rows,'VariableNames',{'Parameter','Value','Landed','PosErr_mm', ...
    'OriErr_deg','TimeToLand_s','RelTouchdownSpeed_mps','Success'});
writetable(T,'task2_results.csv');   % all 15 sweeps, all metrics, kept for the appendix

% Figures: position and orientation error only, for the parameters with a visible effect
metrics = {'pos','Touchdown position error [mm]'; 'ori','Drone-deck angle at touchdown [deg]'};
plot_idx = [2 5 6 7 8 9 10 11 14];   % rows of sw: height, approach speed, descent speed, settle time,
                                     % area tolerance, platform translation, rotation, frequency, tilt
for m = 1:size(metrics,1)
    figure('Name',metrics{m,2},'Position',[40 40 1100 800]);
    for q = 1:numel(plot_idx)
        s = plot_idx(q); v = sw(s).vals;
        subplot(3,3,q);
        plot(v,res(s).(metrics{m,1}),'o-','LineWidth',1.2); hold on; grid on;
        if m==1, yline(1000*Pos_Limit,'r--'); end
        if m==2, yline(Ori_Limit,'r--'); end
        yl = ylim; bad = ~res(s).landed;       % red x = did not land
        plot(v(bad), yl(1)*ones(1,nnz(bad)), 'rx','MarkerSize',9,'LineWidth',1.5);
        xlabel(sw(s).label);
        if mod(q,3)==1, ylabel(metrics{m,2}); end   % y label on the left column only
    end
    sgtitle([metrics{m,2} ' (red x = no touchdown, red dashed = success limit)']);
end

% Sensitivity summary (all 15 parameters, printed to the command window)
fprintf('\n%-16s %-9s %-22s %-18s\n','Parameter','Success','PosErr range [mm]','Land time range [s]');
for s = 1:nS
    fprintf('%-16s %d/%-7d %6.1f - %-12.1f %5.1f - %.1f\n', sw(s).name, nnz(res(s).ok), ...
        numel(res(s).ok), min(res(s).pos), max(res(s).pos), min(res(s).tLand), max(res(s).tLand));
end

% Part B - 2-D interaction sweeps (evenly spaced values so the heatmap axes are not distorted)
M1 = sweep2d(P0,'ApproachSpeed',0.2:0.2:1.4,'DescentSpeed',0.1:0.1:0.7,dt,Sim_Max,Pos_Limit,Ori_Limit);
plot2d(M1,'Max approach speed [m/s]','Max descent speed [m/s]','Approach vs descent speed');
M2 = sweep2d(P0,'PlatTransScale',0:1:6,'PlatRotScale',0:1:6,dt,Sim_Max,Pos_Limit,Ori_Limit);
plot2d(M2,'Platform translation amp. x','Platform rotation amp. x','Platform translation vs rotation');

% Part C - example trajectories (approach speed)
v_list = [0.2 0.6 1.0 1.4];
cols   = lines(numel(v_list)); styles = {'-','--',':','-.'};
figure('Name','Trajectories'); hold on; grid on;
for q = 1:numel(v_list)
    [~,Ltraj] = run_landing(apply_param(P0,'ApproachSpeed',v_list(q)),dt,Sim_Max);
    plot3(Ltraj.Drone_Position(:,1),Ltraj.Drone_Position(:,3),Ltraj.Drone_Position(:,2), ...
        'Color',cols(q,:),'LineStyle',styles{q},'LineWidth',1.5, ...
        'DisplayName',sprintf('v_{app} = %.1f m/s',v_list(q)));
end
plot3(P0.Center(1),P0.Center(3),P0.Center(2),'ks','MarkerFaceColor','k','DisplayName','platform');
xlabel('x (m)'); ylabel('z (m)'); zlabel('y (m)'); view(35,25);
legend('Location','best'); title('Flight paths for different approach speed limits');
% Part D - why landings fail: the settle gate is checked in the tilted deck frame
% Compares the deck-frame landing error (what the settle gate uses) with the
% world-frame horizontal distance (what the controller drives to zero) for one
% successful and two failing cases.
chk_P     = {P0, apply_param(P0,'StartHeight',2.0), apply_param(P0,'PlatTilt',5)};
chk_names = {'Baseline, 1.2 m (lands)','Start height 2.0 m (fails)','Static tilt 5 deg (fails)'};
chk_cols  = lines(numel(chk_P));

figure('Name','Landing-area check','Position',[100 100 950 650]);
fprintf('\nPart D - longest continuous time inside the landing area before descent\n');
fprintf('%-28s %-8s %-22s %-14s\n','Case','Landed','Longest time in area','Settle needed');
for c = 1:numel(chk_P)
    Pk = chk_P{c};
    [Rk,Lk] = run_landing(Pk,dt,Sim_Max);
    n = numel(Lk.Time); eDeck = nan(n,1); eWorld = nan(n,1);
    for i = 1:n
        [pp,po] = platform_pose_t2(Pk,Lk.Time(i));
        rp = (rot_mat(po)'*(Lk.Drone_Position(i,:)-pp)')';                 % drone in deck frame
        eDeck(i)  = hypot(rp(1)-Pk.Target_Offset(1), rp(3)-Pk.Target_Offset(2));
        eWorld(i) = hypot(Lk.Drone_Position(i,1)-pp(1), Lk.Drone_Position(i,3)-pp(3));
    end

    % Longest unbroken spell inside the landing area before descent starts
    inside = (eDeck <= Pk.Landing_Area_error) & (Lk.Stage < 3);
    d = diff([0; inside; 0]); st = find(d==1); en = find(d==-1)-1;
    longest = max([0; (en-st+1)*dt]);
    fprintf('%-28s %-8d %-22.2f %-14.2f\n',chk_names{c},Rk.landed,longest,Pk.Settle_Time);

    subplot(2,1,1); hold on;
    plot(Lk.Time,1000*eDeck,'Color',chk_cols(c,:),'LineWidth',1.3,'DisplayName',chk_names{c});
    subplot(2,1,2); hold on;
    plot(Lk.Time,1000*eWorld,'Color',chk_cols(c,:),'LineWidth',1.3,'DisplayName',chk_names{c});
end

subplot(2,1,1); grid on; ylim([0 200]);
yline(1000*P0.Landing_Area_error,'k--','5 cm landing area','DisplayName','Landing-area tolerance');
ylabel('Deck-frame error (mm)'); xlabel('Time (s)'); legend('Location','northeast');
title('Distance from target measured in the tilted deck frame (used by the settle gate)');
subplot(2,1,2); grid on; ylim([0 200]);
ylabel('World horizontal error (mm)'); xlabel('Time (s)');
title('Horizontal distance from the deck centre in the world frame (what the controller corrects)');

% Expected apparent offset from tilt alone: h*sin(tilt)
h0 = P0.Drone_Start_Position(2) - P0.Center(2);
fprintf('Apparent offset from a %.0f deg tilt at %.2f m above the deck: %.0f mm (tolerance %.0f mm)\n', ...
    rad2deg(P0.Rotational_Amp(1)), h0, 1000*h0*sin(P0.Rotational_Amp(1)), 1000*P0.Landing_Area_error);
% Task 3 - Optimisation of the landing manoeuvre
% Design variables and bounds for controller
Var.names  = {'Approach_Velocity','Approach_SpeedLim','Settle_Time','Landing_Area_error','Descent_Gain','Descent_SpeedLim','Yaw_Gain'};
Var.labels = {'Approach gain','Approach speed limit [m/s]','Settle time [s]','Landing-area tol. [m]','Descent gain','Descent speed limit [m/s]','Yaw gain'}; 
% 7 Variables: appr.gain  appr.lim  settle  area tol  desc.gain  desc.lim  yaw gain
lb = [0.5 0.2 0.25 0.01 0.5 0.1 0.5];      % lower bound e.g. min approach gain = 0.5
ub = [4.0 1.5 2.0 0.08 4.0 0.8 4.0];       % upper bound e.g. max approach gain = 4.0
num_var = numel(lb);                             % finds sum number of variables
initial_value = zeros(1,num_var);                           % preallocates a matrix 
for i = 1:num_var 
    initial_value(i) = P0.(Var.names{i});  % Initial settings from Task 1 
end  
 
% A weighting for position, orientation, touchdown speed, time 
% Should result in a more accurate and less impactful landing as flight time is weighted lower 
W = [1 1 1 0.1]; 
% Creates a "limit" class
Lim.pos  = Pos_Limit;       % [m]   same limit as Task 2
Lim.ori  = Ori_Limit;       % [deg] same limit as Task 2
Lim.vel  = 0.3;             % [m/s] max speed relative to the deck at touchdown
Lim.time = 10;              % [s]   max time to touchdown
 
% Training scenarios [Starting X, Y and Z position, Starting Yaw(deg), PlatformPhase(deg)]
% The optimiser is scored on the average over these, so the solution should
% be robust for a wide range of starting scenarios not just one
Train = [1.5 1.2  0.8   60    0;      % "Default" settings from Task 1 
         2.5 1.6 -0.5  -90  120;      % far, high, opposite heading
         0.8 0.9  1.5  120  240;      % near, low
         3.0 1.7  0.0   30   60];     % far and very high
% the objective function, the optimiser will attempt to produce the lowest "cost" value possible. 
% Takes a canditate set of controller parameters and tests them on the 4
% training scenarios and produces a cost.
cost = @(x) landing_cost(x,P0,Var.names,Train, dt,Sim_Max,W,Lim);                       
    % x, the parameters values being optimised
    % P0, Simulation Parameters (kept constant)
    % Var.names, Names of the parameters being optimised
    % Train, training scenarios i.e. near and low
    % dt, sim timestep
    % Sim_Max, max sim time
    % W, weighting
    % Lim, acceptable landing limits
Base_J = cost(initial_value); % Baseline cost
fprintf('\nBaseline Cost = %.3f\n',Base_J);

% Optimiser section
Pop_Num = 16; % Population size, 16 different combinations of parameters  
Gen_Num = 25; % Number of generations
Mut_Fac = 0.6; % Mutation factor, how much a parameter can change per generation  
Cross_Rate = 0.8; % Crossover Rate, probablity a parameter is selected for mutation    
Nruns = 3; % Indepedent runs, how many times the optimiser is run separately

% Prealloaction of cost metrics
Xrun = zeros(Nruns,num_var); % Best parameters /run
Jrun = zeros(Nruns,1); % Best cost /run
Hist = zeros(Gen_Num+1,Nruns); % Creates a running history of costs for each generation /run
for r = 1:Nruns
    rng(r);     % Generates the same starting point for each run, i.e. run 1 always starts the same and so on
    % "DE-search" returns the best value for each cost metric within the
    % upper/lower bounds
    [Xrun(r,:),Jrun(r),Hist(:,r)] = de_search(cost,lb,ub,initial_value,Pop_Num,Gen_Num,Mut_Fac,Cross_Rate);
    fprintf('Run %d: J = %.3f  (%d evaluations)\n',r,Jrun(r),Pop_Num*(Gen_Num+1));
end
[Jopt,ibest] = min(Jrun); % produces a vector with the best cost (Jopt) and
% at which run this occured. 
xopt = Xrun(ibest,:); % Finds what the corresponding parameters were for this
 
figure;
%Creates a graph of generations (linear x-axis) against recorded cost data
%(logarithmic y-axis)
semilogy(0:Gen_Num,Hist,'LineWidth',1.2); hold on; grid on;    
semilogy([0 Gen_Num],[Base_J Base_J],'k--');   % default setting cost for reference
xlabel('Generation'); ylabel('Best cost J');
legend([compose("Run %d", 1:Nruns), "Baseline"]);
title('Running Cost');
 
% Comparison of the optimised parameters/cost with default settings
fprintf('\n%-28s %10s %10s %10s %10s\n','Parameter','Baseline','Optimised','Lower','Upper');
for i = 1:num_var
    flag = '';
    if abs(xopt(i)-lb(i)) < 1e-3*(ub(i)-lb(i)) || abs(xopt(i)-ub(i)) < 1e-3*(ub(i)-lb(i))
        flag = '  <- at bound'; % Outputs a statement if a parameter was maxed/minimised out (and may need expanding)
    end
    fprintf('%-28s %10.3f %10.3f %10.3f %10.3f%s\n',Var.labels{i},initial_value(i),xopt(i),lb(i),ub(i),flag);
end
fprintf('Range of costs for the %d optimiser runs: %.3f - %.3f\n',Nruns,min(Jrun),max(Jrun));
%Creates an optimised parameter class 
P_opt = P0;     
for i = 1:num_var, P_opt.(Var.names{i}) = xopt(i); 
end

% Performance Metrics Comparison
[Rb,Lb] = run_landing(P0,dt,Sim_Max); % Baseline
[Ro,Lo] = run_landing(P_opt,dt,Sim_Max); % Optimised 
fprintf('\n%-26s %12s %12s\n','Task 1 case','Baseline','Optimised');
fprintf('%-26s %12.2f %12.2f\n','Touchdown time [s]',Rb.tLand,Ro.tLand);
fprintf('%-26s %12.2f %12.2f\n','Position error [mm]',1000*Rb.posErr,1000*Ro.posErr);
fprintf('%-26s %12.2f %12.2f\n','Orientation error [deg]',Rb.oriErr,Ro.oriErr);
fprintf('%-26s %12.3f %12.3f\n','Touchdown speed [m/s]',Rb.relSpeed,Ro.relSpeed);

% Creates a 3D plot of the baseline and optimised flight path
figure;
        subplot(1,2,1); 
        hold on; 
        grid on;
        plot3(Lb.Drone_Position(:,1),Lb.Drone_Position(:,3),Lb.Drone_Position(:,2),'LineWidth',1.3);
        plot3(Lo.Drone_Position(:,1),Lo.Drone_Position(:,3),Lo.Drone_Position(:,2),'LineWidth',1.3);
        plot3(P0.Center(1),P0.Center(3),P0.Center(2),'ks','MarkerFaceColor','k');
        xlabel('x (m)');
        ylabel('z (m)'); 
        zlabel('y (m)');
        legend('Baseline','Optimised','Platform'); title('Flight paths');
% Creates a normalised bar chart, 0 = no error, 1 = approaching failure limit 
    subplot(1,2,2);
        bar([Rb.posErr/Lim.pos Ro.posErr/Lim.pos; Rb.oriErr/Lim.ori Ro.oriErr/Lim.ori;
        Rb.relSpeed/Lim.vel Ro.relSpeed/Lim.vel; Rb.tLand/Lim.time Ro.tLand/Lim.time]);
        set(gca,'XTickLabel',{'Position','Orientation','Relative Speed','Time'});
        ylabel('Value / limit  (1 = limit)'); 
        legend('Baseline','Optimised','Location','eastoutside'); 
        grid on;
        title('Normalised Touchdown Performance');
     
% Sensitivity of the optimum to each parameter
fac = [-0.10 -0.05 0.05 0.10]; % Movement factor (%)
Jsens = zeros(num_var,numel(fac));
for i = 1:num_var
    for j = 1:numel(fac)
        xs = xopt; % Creates copy of optimimum
        xs(i) = min(max(xopt(i)+fac(j)*(ub(i)-lb(i)),lb(i)),ub(i)); % Applies the movment factor while ensuring the result stays within bounds
        Jsens(i,j) = cost(xs); % Runs altered parameters through cost function 
    end
end
fprintf('\nSensitivity: change in J when one parameter changes (J_opt = %.3f)\n',Jopt);
fprintf('%-28s %8s %8s %8s %8s\n','Parameter','-10%','-5%','+5%','+10%');
for i = 1:num_var
    fprintf('%-28s %8.3f %8.3f %8.3f %8.3f\n',Var.labels{i},Jsens(i,:)-Jopt);
end
figure;
    bar(Jsens-Jopt); 
    grid on;
    set(gca,'XTickLabel',Var.labels,'XTickLabelRotation',30);
    ylabel('Change in J'); 
    legend('-10% of range','-5%','+5%','+10%','Location','best');
    title('Sensitivity of the optimum');


%% ======================================================================
%% Local functions (must stay at the very end of the file)
% ======================================================================

function s = mk(name,vals,label)
    s = struct('name',name,'vals',vals,'label',label);
end

function P = apply_param(P,name,v)
    switch name
        case 'StartX',         P.Drone_Start_Position(1) = v;
        case 'StartHeight',    P.Drone_Start_Position(2) = v;
        case 'StartZ',         P.Drone_Start_Position(3) = v;
        case 'StartYaw',       P.Drone_Start_Orientation(2) = deg2rad(v);
        case 'ApproachSpeed',  P.Approach_SpeedLim = v;
        case 'DescentSpeed',   P.Descent_SpeedLim = v;
        case 'SettleTime',     P.Settle_Time = v;
        case 'AreaTol',        P.Landing_Area_error = v;
        case 'PlatTransScale', P.Axis_Amp = P.Axis_Amp*v;
        case 'PlatRotScale',   P.Rotational_Amp = P.Rotational_Amp*v;
        case 'PlatFreq',       P.Freq = v;
        case 'TargetOffX',     P.Target_Offset(1) = v;
        case 'PlatOffX',       P.Center(1) = P.Center(1) + v;
        case 'PlatTilt',       P.Tilt(1) = deg2rad(v);
        case 'PlatPhase',      P.Phase = P.Phase + deg2rad(v);
        otherwise, error('Unknown parameter %s',name);
    end
end

function M = sweep2d(P0,n1,v1,n2,v2,dt,Sim_Max,Pos_Limit,Ori_Limit)
    M.v1 = v1; M.v2 = v2;
    M.pos = nan(numel(v2),numel(v1)); M.ori = M.pos; M.tLand = M.pos; M.ok = M.pos;
    for i = 1:numel(v2)
        for j = 1:numel(v1)
            Pq = apply_param(apply_param(P0,n1,v1(j)),n2,v2(i));
            R = run_landing(Pq,dt,Sim_Max);
            M.pos(i,j) = 1000*R.posErr; M.ori(i,j) = R.oriErr; M.tLand(i,j) = R.tLand;
            M.ok(i,j) = R.landed && R.deckErr <= Pos_Limit && R.oriErr <= Ori_Limit;
        end
    end
end

function plot2d(M,l1,l2,ttl)
    figure('Name',ttl,'Position',[80 80 1300 400]);
    subplot(1,4,1); h = imagesc(M.v1,M.v2,M.pos); set(h,'AlphaData',~isnan(M.pos)); axis xy; colorbar; title('Position error [mm]');
    subplot(1,4,2); h = imagesc(M.v1,M.v2,M.ori); set(h,'AlphaData',~isnan(M.ori)); axis xy; colorbar; title('Orientation error [deg]');
    subplot(1,4,3); h = imagesc(M.v1,M.v2,M.tLand); set(h,'AlphaData',~isnan(M.tLand)); axis xy; colorbar; title('Time to land [s]');
    subplot(1,4,4); imagesc(M.v1,M.v2,M.ok); axis xy; colormap(gca,[0.8 0.2 0.2; 0.2 0.7 0.3]); title('Success (green) / fail (red)');
    for k = 1:4, subplot(1,4,k); xlabel(l1); ylabel(l2); end
end

function [R,Lg] = run_landing(P,dt,Sim_Max)
    % Task 1 simulation, unchanged logic, no plotting.
    g = 9.81;
    Max_Timestamps = round(Sim_Max/dt);
    Lg.Time = nan(Max_Timestamps+1,1);
    Lg.Drone_Position = nan(Max_Timestamps+1,3);
    Lg.Stage = nan(Max_Timestamps+1,1);
    Drone.Position = P.Drone_Start_Position;
    Drone.Velocity = [0 0 0];
    Drone.Orientation = P.Drone_Start_Orientation;
    Y_Hold = P.Drone_Start_Position(2);
    Time_in_Area = 0; Descending = false; Has_Landed = false;

    for k = 1:Max_Timestamps+1
        Current_Time = (k-1)*dt;
        [Platform_Position, Platform_Orientation, Platform_Velocity] = platform_pose_t2(P,Current_Time);
        Platform_Rotation = rot_mat(Platform_Orientation);
        Relative_Position = (Platform_Rotation'*(Drone.Position-Platform_Position)')';
        Height_Above_Deck = Relative_Position(2)-P.Drone_on_Platform;
        Target_World = Platform_Position + (Platform_Rotation*[P.Target_Offset(1);0;P.Target_Offset(2)])';
        Horizontal_Error = Target_World([1 3])-Drone.Position([1 3]);
        % distance from the chosen landing point (equals distance from deck centre when offset = 0)
        Landing_Error = hypot(Relative_Position(1)-P.Target_Offset(1),Relative_Position(3)-P.Target_Offset(2));

        if Landing_Error <= P.Landing_Area_error
            Time_in_Area = Time_in_Area + dt;
        else
            Time_in_Area = 0;
        end
        if ~Descending && Time_in_Area >= P.Settle_Time
            Descending = true;
        end
        if Has_Landed, Stage = 4;
        elseif Descending, Stage = 3;
        elseif Time_in_Area > 0, Stage = 2;
        else, Stage = 1;
        end

        Lg.Time(k) = Current_Time;
        Lg.Drone_Position(k,:) = Drone.Position;
        Lg.Stage(k) = Stage;
        if Has_Landed, break; end
        if k == Max_Timestamps+1, break; end

        Horizontal_Velocity_Command = P.Approach_Velocity*Horizontal_Error + Platform_Velocity([1 3]);
        Horizontal_Speed = hypot(Horizontal_Velocity_Command(1),Horizontal_Velocity_Command(2));
        if Horizontal_Speed > P.Approach_SpeedLim
            Horizontal_Velocity_Command = Horizontal_Velocity_Command*(P.Approach_SpeedLim/Horizontal_Speed);
        end
        if Descending
            Vertical_Velocity_Command = Platform_Velocity(2) - min(P.Descent_Gain*max(Height_Above_Deck-P.Hight_Aim,0),P.Descent_SpeedLim);
        else
            Vertical_Velocity_Command = P.Altitude*(Y_Hold-Drone.Position(2));
        end
        Velocity_Command = [Horizontal_Velocity_Command(1),Vertical_Velocity_Command,Horizontal_Velocity_Command(2)];

        Velocity_Change = (Velocity_Command-Drone.Velocity)*(dt/P.Velocity_Time_Const);
        Acceleration = Velocity_Change/dt;
        Drone.Velocity = Drone.Velocity+Velocity_Change;
        Drone.Position = Drone.Position+dt*Drone.Velocity;
        Drone.Orientation(1) = Drone.Orientation(1) + dt*(atan(Acceleration(3)/g)-Drone.Orientation(1))/P.Attitude_Time_Const;
        Drone.Orientation(3) = Drone.Orientation(3) + dt*(-atan(Acceleration(1)/g)-Drone.Orientation(3))/P.Attitude_Time_Const;
        Yaw_Error = atan2(sin(Platform_Orientation(2)-Drone.Orientation(2)),cos(Platform_Orientation(2)-Drone.Orientation(2)));
        Yaw_Rate_Command = max(-P.Max_Yaw_Rate,min(P.Max_Yaw_Rate,P.Yaw_Gain*Yaw_Error));
        Drone.Orientation(2) = Drone.Orientation(2)+dt*Yaw_Rate_Command;

        [Platform_Position_End,Platform_Orientation_End] = platform_pose_t2(P,Current_Time+dt);
        Platform_Rotation_End = rot_mat(Platform_Orientation_End);
        Relative_Position_End = (Platform_Rotation_End'*(Drone.Position-Platform_Position_End)')';
        Height_Above_Deck_End = Relative_Position_End(2)-P.Drone_on_Platform;
        if Descending && Height_Above_Deck_End <= P.Landed
            Has_Landed = true;
        end
    end

    Lg.Time = Lg.Time(1:k); Lg.Drone_Position = Lg.Drone_Position(1:k,:); Lg.Stage = Lg.Stage(1:k);

    % Metrics (state at the logged touchdown sample, as in Task 1)
    R.landed = Has_Landed;
    R.tLand = NaN; R.posErr = NaN; R.deckErr = NaN; R.oriErr = NaN; R.relSpeed = NaN;
    if Has_Landed
        Relative_Rotation = Platform_Rotation'*rot_mat(Drone.Orientation);
        R.tLand = Current_Time;
        R.posErr = Landing_Error;                                   % [m] from the chosen landing point
        R.deckErr = hypot(Relative_Position(1),Relative_Position(3)); % [m] from deck centre
        R.oriErr = rad2deg(acos(min(1,max(-1,(trace(Relative_Rotation)-1)/2))));
        R.relSpeed = norm(Drone.Velocity - Platform_Velocity);      % [m/s] relative to deck
    end
end
% Local functions
function [Platform_Position,Platform_Orientation,Platform_Velocity] = platform_pose(P,Current_Time)
    % Calculate platform position, orientation and velocity
    % using sinusoidal motion about the resting position
    Angular_Frequency = 2*pi*P.Freq;
    % Platform position
    Platform_Position = P.Center + P.Axis_Amp.* sin(Angular_Frequency*Current_Time+P.Phase(1:3));
    % Platform velocity
    Platform_Velocity = P.Axis_Amp.*Angular_Frequency.* cos(Angular_Frequency*Current_Time+P.Phase(1:3));
    % Platform orientation
    Platform_Orientation = P.Rotational_Amp.* sin(Angular_Frequency*Current_Time+P.Phase(4:6));

end
function Rotation_Matrix = rot_mat(Angles)
    % Rotation matrix for angles:
    % Angles = [rotation about x, rotation about y, rotation about z]
    % Rotation sequence: R = Rz * Rx * Ry
    Cos_X = cos(Angles(1));
    Sin_X = sin(Angles(1));
    Cos_Y = cos(Angles(2));
    Sin_Y = sin(Angles(2));
    Cos_Z = cos(Angles(3));
    Sin_Z = sin(Angles(3));
    Rotation_X = [ 1 0 0; 0 Cos_X -Sin_X; 0 Sin_X Cos_X];
    Rotation_Y = [Cos_Y 0 Sin_Y;0 1 0;-Sin_Y 0 Cos_Y];
    Rotation_Z = [ Cos_Z -Sin_Z 0;Sin_Z Cos_Z 0;0 0 1];
    Rotation_Matrix = Rotation_Z*Rotation_X*Rotation_Y;
end
function [Platform_Position,Platform_Orientation,Platform_Velocity] = platform_pose_t2(P,Current_Time)
    % Task 2 version of platform_pose: identical, plus an optional static tilt P.Tilt
    Angular_Frequency = 2*pi*P.Freq;
    Platform_Position = P.Center + P.Axis_Amp.* sin(Angular_Frequency*Current_Time+P.Phase(1:3));
    Platform_Velocity = P.Axis_Amp.*Angular_Frequency.* cos(Angular_Frequency*Current_Time+P.Phase(1:3));
    Platform_Orientation = P.Rotational_Amp.* sin(Angular_Frequency*Current_Time+P.Phase(4:6)) + P.Tilt;
end
%% Function 1 @ Task 3
function s = scenario_cost(R,W,Lim)
    if ~R.landed
        s = 100;    % if a training scenario results in failure, it is assigned a cost of 100
        return;
    end
    s = W(1)*R.posErr/Lim.pos+...
        W(2)*R.oriErr/Lim.ori+...
        W(3)*R.relSpeed/Lim.vel+...
        W(4)*R.tLand/Lim.time; % Calculates an initial cost of the landing
    fail = [R.deckErr/Lim.pos, R.oriErr/Lim.ori, R.relSpeed/Lim.vel, R.tLand/Lim.time] - 1; % fail if value is > 0
    s = s + 100*sum(max(fail,0));   % penalty for broken constraints
end

% Evaluates parameters across the 4 training scenarios listed earlier in
% task 3
%% Function 2 @ Task 3
function J = landing_cost(x,P0,names,Train,dt,Sim_Max,W,Lim)
    % Average cost over the training scenarios for design vector x
    P = P0;
    for i = 1:numel(names)
        P.(names{i}) = x(i); % selects parameters from the candidate 
    end
    J = 0;
    for s = 1:size(Train,1) % Runs for each row of the training matrix
        R = run_landing(apply_scen(P,Train(s,:)),dt,Sim_Max); % Applies training scenario conditions
        J = J + scenario_cost(R,W,Lim)/size(Train,1); % Finds the cost of that scenario
    end
end
% Changes the starting conditions
function P = apply_scen(P,s)
    % s = [StartX StartHeight StartZ StartYaw(deg) PlatformPhase(deg)]
    P = apply_param(P,'StartX',s(1));
    P = apply_param(P,'StartHeight',s(2));
    P = apply_param(P,'StartZ',s(3));
    P = apply_param(P,'StartYaw',s(4));
    P = apply_param(P,'PlatPhase',s(5));
end

%% Function 3 @ Task 3
% This function performs differential evolution
function [best_solu,best_cost,hist] = de_search(fun,lb,ub,initial_value,Pop_Num,Gen_Num,Mut_Fac,Cross_Rate)
    num_var = numel(lb);
    pop = lb + rand(Pop_Num,num_var).*(ub-lb); % Generates a matrix of random numbers then scales them within bounds
    pop(1,:) = initial_value; % Replaces 1st rand ^ with baseline initial values (from task 1)
    Cand_cost = zeros(Pop_Num,1); % Preallocation matrix
    for i = 1:Pop_Num % for each row-
        Cand_cost(i) = fun(pop(i,:)); % -calculates the cost
    end
    hist = zeros(Gen_Num+1,1); % +1 to include 0th generation for initial values
    hist(1) = min(Cand_cost); % Creates a vector which records minimum cost for each generation
    % This section is the mutation loop.
    for gen = 1:Gen_Num        % Number of generations the inner loop is repeated for
        for i = 1:Pop_Num        % Number of candidates processed for each generation
            other_Cand = setdiff(1:Pop_Num,i);   % Makes vector of every other candidate (not the current candidate)
            sel_cand = other_Cand(randperm(Pop_Num-1,3)); % Random selection of 3 different candidates
            % Randomly selects a candidate then substracts it it by the difference of the other 2 multipled by mutation factor
            Mut = pop(sel_cand(1),:) + Mut_Fac*(pop(sel_cand(2),:)-pop(sel_cand(3),:));   
            Trial = pop(i,:); % Creates a copy of the mutated candidate
            Cross = rand(1,num_var) < Cross_Rate; % Randomly selects a parameter to change (if rand value is less than CR it is selected to change)
            Cross(randi(num_var)) = true;   % Checks that at least 1 parameter was selected 
            Trial(Cross) = Mut(Cross);      % Replaces the selected parameter with a mutated parameter
            Trial = min(max(Trial,lb),ub);   % Forces the mutated parameter to be within the bounds
            Jtrial = fun(Trial); % Allows the cost of the mutated candidate to be calculated
            if Jtrial <= Cand_cost(i) 
                pop(i,:) = Trial; 
                Cand_cost(i) = Jtrial; % if the cost of the mutation is lower, replaces original
            end   
        end
        hist(gen+1) = min(Cand_cost);
    end
    [best_cost,best_i] = min(Cand_cost); 
    best_solu = pop(best_i,:);
end


