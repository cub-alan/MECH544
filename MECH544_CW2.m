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
Sim_Max = 15;     % Maximum simulation time
g = 9.81;         % Gravitational acceleration

%% Task1 - Platform and drone parameters

% Platform
% Set P.Axis_Amp and P.Rotational_Amp to zero for a stationary platform

P.Center = [0 0.40 0];  % Centre of the platform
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
P.Approuch_Velocety = 1.5; % Horizontal position gain
P.Approuch_SpeedLim = 0.6; % Maximum horizontal approach speed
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
    Horizontal_Velocity_Command =  P.Approuch_Velocety*Horizontal_Error + Platform_Velocity([1 3]);
    % Limit horizontal approach speed
    Horizontal_Speed = hypot(  Horizontal_Velocity_Command(1),Horizontal_Velocity_Command(2));
    if Horizontal_Speed > P.Approuch_SpeedLim
        Horizontal_Velocity_Command = Horizontal_Velocity_Command * (P.Approuch_SpeedLim/Horizontal_Speed);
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

%% task 2
%2. Investigation of Landing Performance: Use the simulation to investigate how changes in
%selected parameters affect the landing outcome. Possible parameters include Initial drone
%position, Initial drone orientation, Approach velocity, Descent velocity, Landing
%position, Landing timing, Platform position and/or orientation. Students should conduct a
%systematic simulation study and identify the effect of these parameters on landing
%performance.

%% Task 2 - Investigation of Landing Performance
% Parametric study built on the Task 1 simulation. The Task 1 loop is wrapped
% in run_landing() (logic unchanged, plotting removed) and called repeatedly
% while parameters are varied.
%   Part A: one-at-a-time sweeps of 11 parameters
%   Part B: two 2-D interaction sweeps
%   Part C: example trajectories

% Baseline = the Task 1 parameters defined above (P is not modified below)
P0 = P;

% Success criteria (state these in your report; change if your brief differs)
Pos_Limit = P0.Platform_Width_Half - P0.Drone_Size_Half; % drone footprint stays on deck [m]
Ori_Limit = 10;                                          % max drone-deck angle [deg]

R0 = run_landing(P0,dt,Sim_Max);
fprintf('\nTask 2 baseline: landed=%d, t=%.2f s, pos err=%.1f mm, orientation err=%.2f deg, rel. speed=%.3f m/s\n', ...
    R0.landed,R0.tLand,1000*R0.posErr,R0.oriErr,R0.relSpeed);

%% Part A - one-at-a-time sweeps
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
 mk('PlatFreq',      [0.1 0.2 0.4 0.6 0.8 1 1.5],  'Platform frequency [Hz]')];
nS = numel(sw); rows = {};
for s = 1:nS
    v = sw(s).vals; n = numel(v);
    res(s).pos = nan(1,n); res(s).ori = res(s).pos; res(s).tLand = res(s).pos;
    res(s).vrel = res(s).pos; res(s).ok = false(1,n); res(s).landed = false(1,n);
    for i = 1:n
        P_run = apply_param(P0, sw(s).name, v(i));
        R = run_landing(P_run,dt,Sim_Max);
        ok = R.landed && R.posErr <= Pos_Limit && R.oriErr <= Ori_Limit;
        res(s).pos(i) = 1000*R.posErr; res(s).ori(i) = R.oriErr;
        res(s).tLand(i) = R.tLand;     res(s).vrel(i) = R.relSpeed;
        res(s).ok(i) = ok;             res(s).landed(i) = R.landed;
        rows(end+1,:) = {sw(s).name, v(i), R.landed, 1000*R.posErr, R.oriErr, ...
                         R.tLand, R.relSpeed, ok}; %#ok<SAGROW>
    end
end
T = cell2table(rows,'VariableNames',{'Parameter','Value','Landed','PosErr_mm', ...
    'OriErr_deg','TimeToLand_s','RelTouchdownSpeed_mps','Success'});
writetable(T,'task2_results.csv');

% Figures: one per metric, one subplot per parameter
metrics = {'pos','Touchdown position error [mm]'; 'ori','Drone-deck angle at touchdown [deg]'; ...
           'tLand','Time to touchdown [s]';       'vrel','Relative speed at touchdown [m/s]'};
for m = 1:size(metrics,1)
    figure('Name',metrics{m,2},'Position',[40 40 1500 850]);
    for s = 1:nS
        subplot(3,4,s); v = sw(s).vals;
        plot(v,res(s).(metrics{m,1}),'o-','LineWidth',1.2); hold on; grid on;
        if m==1, yline(1000*Pos_Limit,'r--'); end
        if m==2, yline(Ori_Limit,'r--'); end
        yl = ylim; bad = ~res(s).landed;       % red x = did not land
        plot(v(bad), yl(1)*ones(1,nnz(bad)), 'rx','MarkerSize',9,'LineWidth',1.5);
        xlabel(sw(s).label); ylabel(metrics{m,2});
    end
    sgtitle([metrics{m,2} ' (red x = no touchdown, red dashed = success limit)']);
    saveas(gcf,sprintf('task2_sweep_%s.png',metrics{m,1}));
end

% Sensitivity summary
fprintf('\n%-16s %-9s %-22s %-18s\n','Parameter','Success','PosErr range [mm]','Land time range [s]');
for s = 1:nS
    fprintf('%-16s %d/%-7d %6.1f - %-12.1f %5.1f - %.1f\n', sw(s).name, nnz(res(s).ok), ...
        numel(res(s).ok), min(res(s).pos), max(res(s).pos), min(res(s).tLand), max(res(s).tLand));
end

%% Part B - 2-D interaction sweeps
M1 = sweep2d(P0,'ApproachSpeed',0.2:0.2:1.4,'DescentSpeed',0.1:0.1:0.7,dt,Sim_Max,Pos_Limit,Ori_Limit);
plot2d(M1,'Max approach speed [m/s]','Max descent speed [m/s]','Approach vs descent speed');
M2 = sweep2d(P0,'PlatTransScale',[0 1 2 3 4 6],'PlatRotScale',[0 1 2 3 4 6],dt,Sim_Max,Pos_Limit,Ori_Limit);
plot2d(M2,'Platform translation amp. x','Platform rotation amp. x','Platform translation vs rotation');

%% Part C - example trajectories (approach speed)
figure('Name','Trajectories'); hold on; grid on;
for v = [0.2 0.6 1.0 1.4]
    [~,Ltraj] = run_landing(apply_param(P0,'ApproachSpeed',v),dt,Sim_Max);
    plot3(Ltraj.Drone_Position(:,1),Ltraj.Drone_Position(:,3),Ltraj.Drone_Position(:,2),'DisplayName',sprintf('v_{app}=%.1f',v));
end
plot3(P0.Center(1),P0.Center(3),P0.Center(2),'ks','MarkerFaceColor','k','DisplayName','platform');
xlabel('x (m)'); ylabel('z (m)'); zlabel('y (m)'); view(35,25); legend; title('Trajectories vs approach speed');
saveas(gcf,'task2_trajectories.png');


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
        case 'ApproachSpeed',  P.Approuch_SpeedLim = v;
        case 'DescentSpeed',   P.Descent_SpeedLim = v;
        case 'SettleTime',     P.Settle_Time = v;
        case 'AreaTol',        P.Landing_Area_error = v;
        case 'PlatTransScale', P.Axis_Amp = P.Axis_Amp*v;
        case 'PlatRotScale',   P.Rotational_Amp = P.Rotational_Amp*v;
        case 'PlatFreq',       P.Freq = v;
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
            M.ok(i,j) = R.landed && R.posErr <= Pos_Limit && R.oriErr <= Ori_Limit;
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
    sgtitle(ttl); saveas(gcf,['task2_2D_' strrep(ttl,' ','_') '.png']);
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
        [Platform_Position, Platform_Orientation, Platform_Velocity] = platform_pose(P,Current_Time);
        Platform_Rotation = rot_mat(Platform_Orientation);
        Relative_Position = (Platform_Rotation'*(Drone.Position-Platform_Position)')';
        Height_Above_Deck = Relative_Position(2)-P.Drone_on_Platform;
        Horizontal_Error = Platform_Position([1 3])-Drone.Position([1 3]);
        Landing_Error = hypot(Relative_Position(1),Relative_Position(3));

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

        Horizontal_Velocity_Command = P.Approuch_Velocety*Horizontal_Error + Platform_Velocity([1 3]);
        Horizontal_Speed = hypot(Horizontal_Velocity_Command(1),Horizontal_Velocity_Command(2));
        if Horizontal_Speed > P.Approuch_SpeedLim
            Horizontal_Velocity_Command = Horizontal_Velocity_Command*(P.Approuch_SpeedLim/Horizontal_Speed);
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

        [Platform_Position_End,Platform_Orientation_End] = platform_pose(P,Current_Time+dt);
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
    R.tLand = NaN; R.posErr = NaN; R.oriErr = NaN; R.relSpeed = NaN;
    if Has_Landed
        Relative_Rotation = Platform_Rotation'*rot_mat(Drone.Orientation);
        R.tLand = Current_Time;
        R.posErr = Landing_Error;                                   % [m] from deck centre
        R.oriErr = rad2deg(acos(min(1,max(-1,(trace(Relative_Rotation)-1)/2))));
        R.relSpeed = norm(Drone.Velocity - Platform_Velocity);      % [m/s] relative to deck
    end
end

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


%% Baseline parameters (identical to Task 1)
P0.Center = [0 0.40 0];
P0.Drone_on_Platform = 0.02;
P0.Freq = 0.4;
P0.Axis_Amp = [0.02 0.03 0.02];
P0.Rotational_Amp = deg2rad([4 3 4]);
P0.Phase = [0 pi/3 pi/2 0 pi/4 pi/5];
P0.Drone_Start_Position = [1.5 1.2 0.8];
P0.Drone_Start_Orientation = deg2rad([0 60 0]);
P0.Velocity_Time_Const = 0.25;
P0.Attitude_Time_Const = 0.1;
P0.Yaw_Gain = 1;
P0.Max_Yaw_Rate = deg2rad(45);
P0.Approuch_Velocety = 1.5;
P0.Approuch_SpeedLim = 0.6;
P0.Altitude = 2;
P0.Landing_Area_error = 0.05;
P0.Settle_Time = 0.5;
P0.Descent_Gain = 1.5;
P0.Descent_SpeedLim = 0.3;
P0.Hight_Aim = -0.05;
P0.Landed = 0.02;
P0.Platform_Width_Half = 0.15;
P0.Drone_Size_Half = 0.065;

%% Success criteria (state these in your report; change if your brief differs)
Pos_Limit = P0.Platform_Width_Half - P0.Drone_Size_Half; % drone footprint stays on deck [m]
Ori_Limit = 10;                                          % max drone-deck angle [deg]

R0 = run_landing(P0,dt,Sim_Max);
fprintf('Baseline: landed=%d, t=%.2f s, pos err=%.1f mm, orientation err=%.2f deg, rel. speed=%.3f m/s\n', ...
    R0.landed,R0.tLand,1000*R0.posErr,R0.oriErr,R0.relSpeed);

%% Part A - one-at-a-time sweeps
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
 mk('PlatFreq',      [0.1 0.2 0.4 0.6 0.8 1 1.5],  'Platform frequency [Hz]')];
nS = numel(sw); rows = {};
for s = 1:nS
    v = sw(s).vals; n = numel(v);
    res(s).pos = nan(1,n); res(s).ori = res(s).pos; res(s).tLand = res(s).pos;
    res(s).vrel = res(s).pos; res(s).ok = false(1,n); res(s).landed = false(1,n);
    for i = 1:n
        P = apply_param(P0, sw(s).name, v(i));
        R = run_landing(P,dt,Sim_Max);
        ok = R.landed && R.posErr <= Pos_Limit && R.oriErr <= Ori_Limit;
        res(s).pos(i) = 1000*R.posErr; res(s).ori(i) = R.oriErr;
        res(s).tLand(i) = R.tLand;     res(s).vrel(i) = R.relSpeed;
        res(s).ok(i) = ok;             res(s).landed(i) = R.landed;
        rows(end+1,:) = {sw(s).name, v(i), R.landed, 1000*R.posErr, R.oriErr, ...
                         R.tLand, R.relSpeed, ok}; %#ok<SAGROW>
    end
end
T = cell2table(rows,'VariableNames',{'Parameter','Value','Landed','PosErr_mm', ...
    'OriErr_deg','TimeToLand_s','RelTouchdownSpeed_mps','Success'});
writetable(T,'task2_results.csv');

% Figures: one per metric, one subplot per parameter
metrics = {'pos','Touchdown position error [mm]'; 'ori','Drone-deck angle at touchdown [deg]'; ...
           'tLand','Time to touchdown [s]';       'vrel','Relative speed at touchdown [m/s]'};
for m = 1:size(metrics,1)
    figure('Name',metrics{m,2},'Position',[40 40 1500 850]);
    for s = 1:nS
        subplot(3,4,s); v = sw(s).vals;
        plot(v,res(s).(metrics{m,1}),'o-','LineWidth',1.2); hold on; grid on;
        if m==1, yline(1000*Pos_Limit,'r--'); end
        if m==2, yline(Ori_Limit,'r--'); end
        yl = ylim; bad = ~res(s).landed;       % red x = did not land
        plot(v(bad), yl(1)*ones(1,nnz(bad)), 'rx','MarkerSize',9,'LineWidth',1.5);
        xlabel(sw(s).label); ylabel(metrics{m,2});
    end
    sgtitle([metrics{m,2} ' (red x = no touchdown, red dashed = success limit)']);
    saveas(gcf,sprintf('task2_sweep_%s.png',metrics{m,1}));
end

% Sensitivity summary
fprintf('\n%-16s %-9s %-22s %-18s\n','Parameter','Success','PosErr range [mm]','Land time range [s]');
for s = 1:nS
    fprintf('%-16s %d/%-7d %6.1f - %-12.1f %5.1f - %.1f\n', sw(s).name, nnz(res(s).ok), ...
        numel(res(s).ok), min(res(s).pos), max(res(s).pos), min(res(s).tLand), max(res(s).tLand));
end

%% Part B - 2-D interaction sweeps
M1 = sweep2d(P0,'ApproachSpeed',0.2:0.2:1.4,'DescentSpeed',0.1:0.1:0.7,dt,Sim_Max,Pos_Limit,Ori_Limit);
plot2d(M1,'Max approach speed [m/s]','Max descent speed [m/s]','Approach vs descent speed');
M2 = sweep2d(P0,'PlatTransScale',[0 1 2 3 4 6],'PlatRotScale',[0 1 2 3 4 6],dt,Sim_Max,Pos_Limit,Ori_Limit);
plot2d(M2,'Platform translation amp. x','Platform rotation amp. x','Platform translation vs rotation');

%% Part C - example trajectories (approach speed)
figure('Name','Trajectories'); hold on; grid on;
for v = [0.2 0.6 1.0 1.4]
    [~,L] = run_landing(apply_param(P0,'ApproachSpeed',v),dt,Sim_Max);
    plot3(L.Drone_Position(:,1),L.Drone_Position(:,3),L.Drone_Position(:,2),'DisplayName',sprintf('v_{app}=%.1f',v));
end
plot3(P0.Center(1),P0.Center(3),P0.Center(2),'ks','MarkerFaceColor','k','DisplayName','platform');
xlabel('x (m)'); ylabel('z (m)'); zlabel('y (m)'); view(35,25); legend; title('Trajectories vs approach speed');
saveas(gcf,'task2_trajectories.png');

%% ---------------- local functions ----------------
function s = mk(name,vals,label)
    s = struct('name',name,'vals',vals,'label',label);
end

function P = apply_param(P,name,v)
    switch name
        case 'StartX',         P.Drone_Start_Position(1) = v;
        case 'StartHeight',    P.Drone_Start_Position(2) = v;
        case 'StartZ',         P.Drone_Start_Position(3) = v;
        case 'StartYaw',       P.Drone_Start_Orientation(2) = deg2rad(v);
        case 'ApproachSpeed',  P.Approuch_SpeedLim = v;
        case 'DescentSpeed',   P.Descent_SpeedLim = v;
        case 'SettleTime',     P.Settle_Time = v;
        case 'AreaTol',        P.Landing_Area_error = v;
        case 'PlatTransScale', P.Axis_Amp = P.Axis_Amp*v;
        case 'PlatRotScale',   P.Rotational_Amp = P.Rotational_Amp*v;
        case 'PlatFreq',       P.Freq = v;
        otherwise, error('Unknown parameter %s',name);
    end
end

function M = sweep2d(P0,n1,v1,n2,v2,dt,Sim_Max,Pos_Limit,Ori_Limit)
    M.v1 = v1; M.v2 = v2;
    M.pos = nan(numel(v2),numel(v1)); M.ori = M.pos; M.tLand = M.pos; M.ok = M.pos;
    for i = 1:numel(v2)
        for j = 1:numel(v1)
            P = apply_param(apply_param(P0,n1,v1(j)),n2,v2(i));
            R = run_landing(P,dt,Sim_Max);
            M.pos(i,j) = 1000*R.posErr; M.ori(i,j) = R.oriErr; M.tLand(i,j) = R.tLand;
            M.ok(i,j) = R.landed && R.posErr <= Pos_Limit && R.oriErr <= Ori_Limit;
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
    sgtitle(ttl); saveas(gcf,['task2_2D_' strrep(ttl,' ','_') '.png']);
end

function [R,L] = run_landing(P,dt,Sim_Max)
    % Task 1 simulation, unchanged logic, no plotting.
    g = 9.81;
    Max_Timestamps = round(Sim_Max/dt);
    L.Time = nan(Max_Timestamps+1,1);
    L.Drone_Position = nan(Max_Timestamps+1,3);
    L.Stage = nan(Max_Timestamps+1,1);
    Drone.Position = P.Drone_Start_Position;
    Drone.Velocity = [0 0 0];
    Drone.Orientation = P.Drone_Start_Orientation;
    Y_Hold = P.Drone_Start_Position(2);
    Time_in_Area = 0; Descending = false; Has_Landed = false;

    for k = 1:Max_Timestamps+1
        Current_Time = (k-1)*dt;
        [Platform_Position, Platform_Orientation, Platform_Velocity] = platform_pose(P,Current_Time);
        Platform_Rotation = rot_mat(Platform_Orientation);
        Relative_Position = (Platform_Rotation'*(Drone.Position-Platform_Position)')';
        Height_Above_Deck = Relative_Position(2)-P.Drone_on_Platform;
        Horizontal_Error = Platform_Position([1 3])-Drone.Position([1 3]);
        Landing_Error = hypot(Relative_Position(1),Relative_Position(3));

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

        L.Time(k) = Current_Time;
        L.Drone_Position(k,:) = Drone.Position;
        L.Stage(k) = Stage;
        if Has_Landed, break; end
        if k == Max_Timestamps+1, break; end

        Horizontal_Velocity_Command = P.Approuch_Velocety*Horizontal_Error + Platform_Velocity([1 3]);
        Horizontal_Speed = hypot(Horizontal_Velocity_Command(1),Horizontal_Velocity_Command(2));
        if Horizontal_Speed > P.Approuch_SpeedLim
            Horizontal_Velocity_Command = Horizontal_Velocity_Command*(P.Approuch_SpeedLim/Horizontal_Speed);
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

        [Platform_Position_End,Platform_Orientation_End] = platform_pose(P,Current_Time+dt);
        Platform_Rotation_End = rot_mat(Platform_Orientation_End);
        Relative_Position_End = (Platform_Rotation_End'*(Drone.Position-Platform_Position_End)')';
        Height_Above_Deck_End = Relative_Position_End(2)-P.Drone_on_Platform;
        if Descending && Height_Above_Deck_End <= P.Landed
            Has_Landed = true;
        end
    end

    L.Time = L.Time(1:k); L.Drone_Position = L.Drone_Position(1:k,:); L.Stage = L.Stage(1:k);

    % Metrics (state at the logged touchdown sample, as in Task 1)
    R.landed = Has_Landed;
    R.tLand = NaN; R.posErr = NaN; R.oriErr = NaN; R.relSpeed = NaN;
    if Has_Landed
        Relative_Rotation = Platform_Rotation'*rot_mat(Drone.Orientation);
        R.tLand = Current_Time;
        R.posErr = Landing_Error;                                   % [m] from deck centre
        R.oriErr = rad2deg(acos(min(1,max(-1,(trace(Relative_Rotation)-1)/2))));
        R.relSpeed = norm(Drone.Velocity - Platform_Velocity);      % [m/s] relative to deck
    end
end

function [Platform_Position,Platform_Orientation,Platform_Velocity] = platform_pose(P,Current_Time)
    Angular_Frequency = 2*pi*P.Freq;
    Platform_Position = P.Center + P.Axis_Amp.*sin(Angular_Frequency*Current_Time+P.Phase(1:3));
    Platform_Velocity = P.Axis_Amp.*Angular_Frequency.*cos(Angular_Frequency*Current_Time+P.Phase(1:3));
    Platform_Orientation = P.Rotational_Amp.*sin(Angular_Frequency*Current_Time+P.Phase(4:6));
end

function Rotation_Matrix = rot_mat(Angles)
    Cos_X = cos(Angles(1)); Sin_X = sin(Angles(1));
    Cos_Y = cos(Angles(2)); Sin_Y = sin(Angles(2));
    Cos_Z = cos(Angles(3)); Sin_Z = sin(Angles(3));
    Rotation_X = [1 0 0; 0 Cos_X -Sin_X; 0 Sin_X Cos_X];
    Rotation_Y = [Cos_Y 0 Sin_Y; 0 1 0; -Sin_Y 0 Cos_Y];
    Rotation_Z = [Cos_Z -Sin_Z 0; Sin_Z Cos_Z 0; 0 0 1];
    Rotation_Matrix = Rotation_Z*Rotation_X*Rotation_Y;
end

%% task 3
%3. Optimisation of the Landing Manoeuvre: Develop and implement a suitable optimisation
%approach to improve the landing performance of the drone. The optimisation should aim to
%minimise one or more defined landing errors, such as: Position error, Orientation error,
%Relative displacement between drone and platform, Combined landing error, You should
%justify the selected optimisation method, define an appropriate objective function and
%constraints, and explain the resulting optimised parameters.


%% task 4
%4. Model Validation and Performance Evaluation: Evaluate the simulation using the available
%motion-capture data. Compare simulated and experimental trajectories and quantify the
%agreement using appropriate performance measures such as maximum error, position error
%and orientation error. You should discuss the accuracy and limitations of the model and
%identify possible improvements to the simulation