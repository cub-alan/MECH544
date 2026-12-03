%% Group members name | student number 
%--------------------------------------
% Jacob Holwill       | 10859926
% Thomas McHenry      | 10863323
% William Shickle     | 10868386
% Calder Bennetts     | 10779989

%Primary Objective: Using the motion-capture data and kinematic modelling approaches introduced
%in CW1, develop an offline simulation of a Robolink CoDrone EDU flying towards and landing
%on a 6-DOF motion platform. The objective is to investigate how different flight and landing
%conditions affect landing accuracy and to use simulation and optimisation techniques to identify
%suitable conditions for achieving an accurate landing. You will use the acquired experimental data
%and/or their processed results from CW1 as the basis for developing, testing and evaluating
%simulation.
%% set up

clc;
clear;
close all;

%% task 1
%1. Development of the Landing Simulation: Develop an offline simulation representing the
%CoDrone EDU approaching and landing on the 6-DOF platform. The simulation should
%represent the relevant position and orientation of the drone and platform and reproduce the
%main stages of the landing manoeuvre. You should clearly define the assumptions,
%coordinate systems, model parameters and kinematic equations used in their simulation.


dt = 1/120;                         % s      time step (the mocap frame time of CW1)
T_max = 15;                         % s      longest simulation
g = 9.81;                           % m/s^2

% platform (set A_pos and A_ang to zero for a stationary platform)
P.c0 = [0 0.40 0];                  % m      deck centre at rest [x y z]
P.h_rest = 0.02;                    % m      drone centre height above the deck centre when it rests on the deck
P.f = 0.4;                          % Hz     motion frequency
P.A_pos = [0.02 0.03 0.02];         % m      amplitude of x, y (heave), z
P.A_ang = deg2rad([4 3 4]);         % rad    amplitude of about x, about y (yaw), about z
P.ph = [0 pi/3 pi/2 0 pi/4 pi/5];   % rad    phases of x y z, about x, about y, about z

% drone: start state
P.p0 = [1.5 1.2 0.8];               % m      start position, in hover
P.a0 = deg2rad([0 60 0]);           % rad    start orientation (a 60 deg yaw offset from the deck)

% drone: model
P.tau_v = 0.25;                     % s      velocity time constant
P.tau_att = 0.1;                    % s      attitude time constant
P.Kyaw = 1;                         % 1/s    yaw gain
P.yaw_rate = deg2rad(45);           % rad/s  yaw rate limit

% drone: approach and landing controller
P.Kh = 1.5;                         % 1/s    horizontal position gain
P.v_app = 0.6;                      % m/s    approach speed limit
P.Ky = 2;                           % 1/s    altitude hold gain (stages A, B)
P.r_gate = 0.05;                    % m      horizontal error that counts as "above the deck"
P.t_settle = 0.5;                   % s      time spent inside the gate before the descent is released
P.Kv = 1.5;                         % 1/s    descent gain
P.v_desc = 0.3;                     % m/s    descent speed limit
P.h_aim = -0.05;                    % m      height the descent aims for, below the deck
P.touch_tol = 0.02;                 % m      touchdown height above the deck (as CW1)

P.deck_half = 0.15;                 % m      half-width of the deck and
P.arm = 0.065;                      % m      half-size of the drone, both only used to draw them

% 3. Simulation

n = round(T_max/dt);
L.t = nan(n,1);                     % log: time
L.p = nan(n,3);  L.a = nan(n,3);    % drone position and orientation angles
L.cP = nan(n,3); L.aP = nan(n,3);   % platform position and orientation angles
L.h = nan(n,1);  L.stage = nan(n,1);% height above the deck, stage (1 A, 2 B, 3 C, 4 D)

p = P.p0;  v = [0 0 0];  ang = P.a0;
y_hold = P.p0(2);
t_in = 0;  descending = false;  landed = false;

for k = 1:n
    t = (k-1)*dt;
    [cP,aP,vP] = platform_pose(P,t);
    RP = rot_mat(aP);
    r = (RP'*(p - cP)')';                           % drone position in the platform frame
    h = r(2) - P.h_rest;                            % height above the deck
    e = cP([1 3]) - p([1 3]);                       % horizontal error to the deck centre

    % stage
    if hypot(e(1),e(2)) <= P.r_gate, t_in = t_in + dt; else, t_in = 0; end
    if ~descending && t_in >= P.t_settle, descending = true; end
    if landed
        stage = 4;
    elseif descending
        stage = 3;
    elseif t_in > 0
        stage = 2;
    else
        stage = 1;
    end
    L.t(k) = t;  L.p(k,:) = p;  L.a(k,:) = ang;  L.cP(k,:) = cP;  L.aP(k,:) = aP;  L.h(k) = h;  L.stage(k) = stage;
    if landed, break; end

    % velocity command
    vh = P.Kh*e + vP([1 3]);
    s = hypot(vh(1),vh(2));
    if s > P.v_app, vh = vh*P.v_app/s; end
    if descending
        vy = vP(2) - min(P.Kv*max(h - P.h_aim,0),P.v_desc);
    else
        vy = P.Ky*(y_hold - p(2));
    end

    % drone motion
    dv = ([vh(1) vy vh(2)] - v)*(dt/P.tau_v);
    a = dv/dt;
    v = v + dv;
    p = p + dt*v;

    % drone orientation
    ang(1) = ang(1) + dt*(atan(a(3)/g) - ang(1))/P.tau_att;
    ang(3) = ang(3) + dt*(-atan(a(1)/g) - ang(3))/P.tau_att;
    yaw_err = atan2(sin(aP(2)-ang(2)),cos(aP(2)-ang(2)));
    ang(2) = ang(2) + dt*max(-P.yaw_rate,min(P.yaw_rate,P.Kyaw*yaw_err));

    % touchdown, judged against the platform pose at the end of the step
    [cP1,aP1] = platform_pose(P,k*dt);
    r1 = (rot_mat(aP1)'*(p - cP1)')';
    if descending && r1(2) - P.h_rest <= P.touch_tol, landed = true; end
end

for f = fieldnames(L)'                              % keep the rows that were simulated
    L.(f{1}) = L.(f{1})(1:k,:);
end

% 4. Results

names = {'A approach','B settle','C descent','D touchdown'};
t_st = nan(1,4);
fprintf('stages of the simulated landing\n');
for s = 1:4
    i1 = find(L.stage == s,1);
    if isempty(i1)
        fprintf('  %-13s not reached\n',names{s});
    else
        t_st(s) = L.t(i1);
        fprintf('  %-13s from %.2f s\n',names{s},t_st(s));
    end
end
if landed
    RP = rot_mat(L.aP(k,:));
    r = (RP'*(L.p(k,:) - L.cP(k,:))')';
    R_rel = RP'*rot_mat(L.a(k,:));
    fprintf('touchdown at %.2f s: %.1f mm from the deck centre, %.2f deg between the drone and the deck\n', ...
            L.t(k),1000*hypot(r(1),r(3)),rad2deg(acos(min(1,max(-1,(trace(R_rel)-1)/2)))));
else
    fprintf('the drone did not touch down within %.0f s\n',T_max);
end

% figure 1: flight path by stage, with the deck and the drone drawn at the start and at touchdown
col = [0.2 0.4 0.8; 0.9 0.6 0.1; 0.2 0.7 0.3; 0.8 0.2 0.2];     % colour of each stage
sq = [-1 0 -1; 1 0 -1; 1 0 1; -1 0 1];                          % corners of a square in its own frame
figure();
hold on;
for s = 1:3
    m = L.stage == s;
    hs(s) = plot3(L.p(m,1),L.p(m,3),L.p(m,2),'.','Color',col(s,:),'MarkerSize',8);
end
for j = [1 k]
    deck  = L.cP(j,:) + P.deck_half*sq*rot_mat(L.aP(j,:))';     % c_P + R_P * corner  (row vectors, so corner*R')
    drone = L.p(j,:)  + P.arm*sq*rot_mat(L.a(j,:))';
    patch('XData',deck(:,1),'YData',deck(:,3),'ZData',deck(:,2),'FaceColor',[0.6 0.7 0.9],'FaceAlpha',0.4);
    patch('XData',drone(:,1),'YData',drone(:,3),'ZData',drone(:,2),'FaceColor',[0.9 0.4 0.3]);
end
axis equal;  grid on;  view(35,25);
xlabel('x (m)');  ylabel('z (m)');  zlabel('y (m)');
legend(hs,names(1:3),'Location','best');
title('flight path by stage; deck (blue) and drone (red) at the start and at touchdown');
hold off;

% figure 2: position and orientation of the drone and of the platform against time
pos_lab = 'xyz';
ang_lab = {'about x','yaw (about y)','about z'};
figure();
for c = 1:3
    subplot(2,3,c);
        plot(L.t,L.p(:,c),'LineWidth',1.2);  hold on;
        plot(L.t,L.cP(:,c),'--','LineWidth',1.2);
        if c == 2
            for s = 2:4
                if ~isnan(t_st(s)), xline(t_st(s),':',names{s}(1)); end
            end
        end
        xlabel('time (s)');  ylabel(sprintf('%s position (m)',pos_lab(c)));
        if c == 1, legend('drone','platform','Location','best'); end
        grid on;  hold off;
    subplot(2,3,3+c);
        plot(L.t,rad2deg(L.a(:,c)),'LineWidth',1.2);  hold on;
        plot(L.t,rad2deg(L.aP(:,c)),'--','LineWidth',1.2);
        xlabel('time (s)');  ylabel(sprintf('%s (deg)',ang_lab{c}));
        grid on;  hold off;
end
sgtitle('drone (solid) and platform (dashed): position and orientation');

% Local functions

function [pos,ang,vel] = platform_pose(P,t)
% platform position, orientation angles and velocity at time t: sinusoids about the rest pose
w = 2*pi*P.f;
pos = P.c0 + P.A_pos.*sin(w*t + P.ph(1:3));
vel = P.A_pos.*w.*cos(w*t + P.ph(1:3));
ang = P.A_ang.*sin(w*t + P.ph(4:6));
end

function R = rot_mat(a)
% rotation matrix of the angles a = [about x, about y (yaw), about z]:  R = Rz(a_z)*Rx(a_x)*Ry(a_y)
cx = cos(a(1));  sx = sin(a(1));
cy = cos(a(2));  sy = sin(a(2));
cz = cos(a(3));  sz = sin(a(3));
Rx = [1 0 0; 0 cx -sx; 0 sx cx];
Ry = [cy 0 sy; 0 1 0; -sy 0 cy];
Rz = [cz -sz 0; sz cz 0; 0 0 1];
R = Rz*Rx*Ry;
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