
clear; close all;
%% --- Arduino Setup ---
port = '/dev/cu.usbmodem1101';  % change to your Arduino COM port
baudrate = 9600;                % match the Arduino baudrate
arduinoObj = serialport(port, baudrate);
pause(2);  % give Arduino time to reset

%% --- Parameters ---
tol_pos = [1e-3, 3e-2]; % [termination, brake point], m
v_max = 0.05;           % max end effector linear velocity, m/s
v_min = 0.01;           % min end effector linear velocity, m/s
singval_threshold = 1e-3;
lambda = 1e-4;          % small regularization for weighted pseudoinverse
dt = 1e-2;              % control cycle duration, s
iter = 1000;            % max iterations per target
tol_accel = 0.15;       % distance to reach v_max, m
STEPPER_MIN_ANGLE_DEG = 1.8; % (kept for reference; not used when sending raw deltas)

% D-H parameters for 4-DoF robot
params = [[0.0445+0.073 0.0325 -0.0295 0]' ...
          [0 0.1145 0.0855 0.135]' ...
          [-pi/2 0 pi pi/2]'];
pen_len = 0.0;
history = [];

%% --- Visualization Setup ---
visualize = true;
if visualize
    figure(1);
    view(3);
    axis([-1,1,-1,1,-0.5,1.8]);
    axis equal; grid on; hold on;
    fig = gcf;
    axis_handle = fig.CurrentAxes;
    set(gcf,'CurrentAxes',axis_handle);
    set(gcf,'units','normalized','position',[0 0.05 0.5 0.75]);
end

%% --- Rectangle Parameters ---
rect_width = 0.2159;
rect_height = 0.2794;

%% --- Initial Joint Values ---
q = [0 -90 0 -90]'*pi/180;    % [q1 q2 q3 q4] in rad
q_prev = q;

% joint-2 home and hard limits (±5° from home)
q2_home = -90 * pi/180;
q2_limit = 5 * pi/180;

%% --- Weighted IK weights (tune if desired) ---
% Increase weight on joint 2 to discourage its motion.
% Make joint 3 lighter to favor it if needed.
% Default below strongly penalizes joint2 (10x).
W = diag([1, 10, 1, 1]);

%% --- Trajectory: Circular Path ---
N = 18;
circle_center = [0.155;0;0.20];
r = 0.05;
theta = -5*pi/180;

R_circle = [ cos(theta)  0  sin(theta);
             0           1  0;
            -sin(theta) 0  cos(theta)];

alpha = linspace(0,2*pi,N+1);
ca = cos(alpha); sa = sin(alpha);

circle_local = [r*ca; r*sa; zeros(1,N+1)];
circle_global = R_circle * circle_local + circle_center;

% --- Main circle targets ---
Tt_main = repmat(eye(4), 1, 1, N+1);
Tt_main(1:3,1:3,:) = repmat(R_circle, 1, 1, N+1);
Tt_main(1:3,4,:) = circle_global;

% --- Repeat points 1 → 3 again ---
repeat_idx = 1:3;
Tt_extra = Tt_main(:,:,repeat_idx);

% --- Final target list ---
Tt = cat(3, Tt_main, Tt_extra);

%% --- Rectangle in same plane ---
rect_local = [-rect_width/2 rect_width/2 rect_width/2 -rect_width/2;
              -rect_height/2 -rect_height/2 rect_height/2 rect_height/2;
               0 0 0 0];
rect_global = R_circle * rect_local + circle_center;

%% --- Main Loop: Target Iteration ---
for j = 1:size(Tt,3)
    exitflag = 0;

    frames_init = forward_kinematics(q, params, pen_len);
    Tc_init = frames_init(:,:,end);
    initial_err_pos = norm(Tt(1:3,4,j) - Tc_init(1:3,4));

    for k = 1:iter+1
        frames = forward_kinematics(q, params, pen_len);
        Tc = frames(:,:,end);

        err_pos = Tt(1:3,4,j) - Tc(1:3,4);
        norm_err_pos = norm(err_pos);

        if visualize && mod(k,5)==1
            cla(axis_handle);
            draw_coordinates(Tt(1:3,4,j), Tt(1:3,1:3,j), 15e-2, 2);
            draw_robot(frames);
            scatter3(squeeze(Tt(1,4,:)), squeeze(Tt(2,4,:)), squeeze(Tt(3,4,:)));

            patch(rect_global(1,:), rect_global(2,:), rect_global(3,:), 'y', ...
                  'FaceAlpha', 0.3, 'EdgeColor', 'k', 'LineWidth', 1.5);
            drawnow;
        end

        if norm_err_pos < tol_pos(1)
            exitflag = 1;
            pause(0.5); 
            break;
        elseif k == iter+1
            exitflag = 2;
            break;
        end

        %% --- Trapezoidal Velocity Profile ---
        dist_moved = initial_err_pos - norm_err_pos;
        if dist_moved < tol_accel
            accel_v = (v_max-v_min)*dist_moved/tol_accel + v_min;
            accel_v = min(accel_v, v_max);
        else
            accel_v = v_max;
        end

        if norm_err_pos < tol_pos(2)
            decel_v = (v_max-v_min)*(norm_err_pos-tol_pos(1))/(tol_pos(2)-tol_pos(1)) + v_min;
            decel_v = max(decel_v, v_min);
        else
            decel_v = v_max;
        end

        step_v = min(accel_v, decel_v);

        if norm_err_pos > 0
            v = step_v * err_pos / norm_err_pos;
        else
            v = zeros(3,1);
        end
        x_dot = v;

        %% --- Jacobian (correct geometric positional Jacobian) ---
        J = Jacobian_3x4(frames);   % 3x4 positional Jacobian

        %% --- Weighted IK with small regularization (stable) ---
        % q_dot = W^{-1} * J' * (J * W^{-1} * J' + lambda*I)^{-1} * x_dot
        A = J / W * J';
        A_reg = A + lambda * eye(size(A));
        q_dot = W \ (J' * (A_reg \ x_dot));   % 4x1

        %% --- Integrate & enforce joint-2 hard constraint (±5° from home) ---
        q = q + q_dot * dt;

        % clamp joint 2 to within ±5° of home
        q(2) = min(max(q(2), q2_home - q2_limit), q2_home + q2_limit);

        history = [history [q; norm_err_pos; j]];
    end

    %% --- Send delta angles to Arduino ---
    delta_q_raw = q - q_prev;
    delta_q_deg_raw = rad2deg(delta_q_raw);
    delta_str = sprintf('%f,%f,%f,%f\n', ...
                        delta_q_deg_raw(1), delta_q_deg_raw(2), ...
                        delta_q_deg_raw(3), delta_q_deg_raw(4));
    writeline(arduinoObj, delta_str);
    q_prev = q;
end

%% --- Plot Position Error ---
figure(2);
n = size(history,2);
plot(1:n, history(5,:), 'LineWidth', 2);
ylabel('Position Error (m)');
xlabel('Iteration #');
grid on;

%% --- Subfunctions ---
function frames = forward_kinematics(q, params, pen_len)
    frames = zeros(4,4,5);
    frames(:,:,1) = DH_transform(q(1), params(1,1), params(1,2), params(1,3));
    for i=2:4
        frames(:,:,i) = frames(:,:,i-1)*DH_transform(q(i), params(i,1), params(i,2), params(i,3));
    end
    T_gripper2pen = [eye(3) [0;0;pen_len]; 0 0 0 1];
    frames(:,:,5) = frames(:,:,4) * T_gripper2pen;
end

function T = DH_transform(theta, d, a, alpha)
    st = sin(theta); ct = cos(theta);
    sa = sin(alpha); ca = cos(alpha);
    T = [ct  -st*ca  st*sa  a*ct;
         st   ct*ca -ct*sa  a*st;
         0     sa    ca    d;
         0     0     0     1];
end

function J = Jacobian_3x4(frames)
    % Correct geometric positional Jacobian (3x4)
    p_end = frames(1:3,4,end);

    % base (joint 1) origin and axis
    p1 = [0;0;0];
    z1 = [0;0;1];

    % joint 2 origin and axis (frame after joint1)
    p2 = frames(1:3,4,1);
    z2 = frames(1:3,3,1);

    % joint 3 origin and axis (frame after joint2)
    p3 = frames(1:3,4,2);
    z3 = frames(1:3,3,2);

    % joint 4 origin and axis (frame after joint3)
    p4 = frames(1:3,4,3);
    z4 = frames(1:3,3,3);

    Jv1 = cross(z1, p_end - p1);
    Jv2 = cross(z2, p_end - p2);
    Jv3 = cross(z3, p_end - p3);
    Jv4 = cross(z4, p_end - p4);

    J = [Jv1 Jv2 Jv3 Jv4];  % 3x4
end

function draw_robot(frames)
    N_FRAMES = size(frames,3);
    color = 'rgbmcyk';
    linewidth = [7 6 5 4 3 2 1];
    line([0 frames(1,4,1)], [0 frames(2,4,1)], [0 frames(3,4,1)], 'LineWidth', linewidth(1), 'Color', color(1));
    for i=2:N_FRAMES
        line([frames(1,4,i-1) frames(1,4,i)], [frames(2,4,i-1) frames(2,4,i)], [frames(3,4,i-1) frames(3,4,i)], 'LineWidth', linewidth(i), 'Color', color(i));
    end
    xlabel('X'); ylabel('Y'); zlabel('Z');
end

function draw_coordinates(p,R,length,width)
    R = length .* R;
    hold on
    quiver3(p(1),p(2),p(3),R(1,1),R(2,1),R(3,1),'r','filled','LineWidth',width);
    quiver3(p(1),p(2),p(3),R(1,2),R(2,2),R(3,2),'g','filled','LineWidth',width);
    quiver3(p(1),p(2),p(3),R(1,3),R(2,3),R(3,3),'b','filled','LineWidth',width);
end
