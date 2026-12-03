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