classdef CM < handle
% TODO: add lock out region

% all threat reports are in frame of the mount base

% NOTE: for now I'm not adding a mass matrix,  we can do that later
%   Mass will be some internal default

properties
    BodyTree
    gimbal_q      % [yaw; pitch] last commanded configuration (col format)
    last_desired_q% might stablize the invers kenimatics
    len_mast      % mount point -> elevation gimbal (vertical offset)
    len_barrel    % elevation gimbal -> muzzle / tool origin
    tag           % unique identifier for this CM instance
end

methods
    function cm = CM(len_mast, len_barrel, mountTform, tag)
        %Construct an instance of this class.
        %   len_mast   -> height of the mast; yaw pivot at the mount,
        %                 elevation gimbal sits at the top
        %   len_barrel -> length of the barrel; tool ('launcher') at the tip
        %To avoid clipping ensure the mast is taller than the barrel
        arguments
            len_mast (1,1) double
            len_barrel (1,1) double
            mountTform (4,4) double = eye(4)
            tag (1,:) char = '_cm'
        end
        cm.len_mast = len_mast;
        cm.len_barrel = len_barrel;
        cm.tag = tag;

        % base
        cm.BodyTree = rigidBodyTree;
        cm.BodyTree.DataFormat = 'col';
        cm.BodyTree.BaseName = ['mount_base', tag];

        % mast: yaw pivot right where the CM mounts to the turret
        mastBody = rigidBody("mast" + tag);
        mastJoint = rigidBodyJoint(['yawJoint', tag], "revolute");
        mastJoint.JointAxis = [0 0 1];                     % spin about vertical
        setFixedTransform(mastJoint, mountTform); % pivot at the mount
        mastBody.Joint = mastJoint;
        addVisual(mastBody, "Mesh", "CMYaw.stl")
        addBody(cm.BodyTree, mastBody, cm.BodyTree.BaseName);

        % elevation gimbal at the top of the mast.
        % Right-hand rule about -y tips the +x boresight UP, so
        % positive pitch = elevation.
        barrelBody = rigidBody("barrel" + tag);
        barrelJoint = rigidBodyJoint(['pitchJoint', tag], "revolute");
        barrelJoint.JointAxis = [0 -1 0];
        setFixedTransform(barrelJoint, trvec2tform([0 0 len_mast])); % gimbal at mast top
        barrelBody.Joint = barrelJoint;
        addVisual(barrelBody, "Mesh", "CMPitch.stl")
        addBody(cm.BodyTree, barrelBody, ['mast', tag]);

        % launcher (tool): frame at the muzzle with +z out the tube.
        % offset down the x of the barrel.
        % the rotation sets the frame convention that constraintAiming aims.
        % Need +z muzzle for inversken solver to work.
        launcherBody = rigidBody(['launcher', tag]);
        launcherJoint = rigidBodyJoint(['launcherJoint', tag], "fixed");
        setFixedTransform(launcherJoint, ...
            trvec2tform([len_barrel 0 0.03]) * eul2tform([0 pi/2 0]));
        launcherBody.Joint = launcherJoint;
        addBody(cm.BodyTree, launcherBody, ['barrel', tag]);

        cm.BodyTree.Gravity = [0 0 -9.81];

        cm.gimbal_q = [0; 0];
        cm.last_desired_q = cm.gimbal_q;
    end

    function cm = set_pos(cm, yaw, pitch)
        arguments
            cm (1,1) CM
            yaw (1,1) double
            pitch (1,1) double
        end
        cm.gimbal_q = [yaw; pitch];
    end

    function [tip, ray_end] = get_ray(cm, q, threat_Fmount, overshoot)
        arguments
            cm (1,1) CM
            q (2,1) double
            threat_Fmount (1,3) double % threat in CM mount frame
            overshoot (1,1) double = 1.1
        end
        % forward kinematics to get tip
        T = getTransform(cm.BodyTree, q, ['launcher', cm.tag], cm.BodyTree.BaseName);
        tip = T(1:3, 4)';
        aim = (T(1:3, 1:3) * [0; 0; 1])'; %tube faces Z
        %use norm to get line lenght and scale past targ
        ray_len = overshoot * norm(threat_Fmount - tip);
        ray_end = tip + aim * ray_len; %lin scale aim by len
    end

    function q_target = get_targeting(cm, threat_report)
        %Solve gimbal angles that point the tube at the threat.
        %   threat_report -> [x y z] of the threat in the mount_base frame
        arguments
            cm (1,1) CM
            threat_report (1,3) double
        end
        solver = generalizedInverseKinematics( ...
            "RigidBodyTree", cm.BodyTree, "ConstraintInputs", {"aiming"});
        aimCstr = constraintAiming(['launcher', cm.tag]);
        aimCstr.TargetPoint = threat_report;
        % [q_target, solverInfo] = solver(cm.last_desired_q, aimCstr);
        [q_target, solverInfo] = solver(cm.gimbal_q, aimCstr);
        cm.last_desired_q = q_target;

        % using last desired_q fixed some of the stuck ode runs, but broke tracking
    end

    function [t,q,qdot] = sim_tracking(cm, report_times, threat_reports, t_step)
        % q is 2D gimbal_q at each t passed in with threat reports
        % threat_reports is a list of discrite threat readings from sensor
        %   over the desired time span of the sim
        % To make the ode call work I had to learn example:
        %   "ODE with Time-Dependent Terms"
        % From:
        %   https://www.mathworks.com/help/matlab/ref/ode45.html
        arguments
            cm (1,1) CM
            report_times (:,1) double
            threat_reports (:,3) double
            t_step (1,1) double
        end

        %handle that lets controller get threat at time t
        threat_at_t = @(time) interp1( ...
            report_times, threat_reports, time, 'linear');
        
        controller_handle = @(t,x) (controller(cm, t, x, threat_at_t(t)));

        [t,x] = ode45( ...
            controller_handle, ...
            report_times(1):t_step:report_times(end), ...
            [cm.gimbal_q;0;0]);

        q = x(:,1:2)';
        qdot = x(:,3:end)';
    end

    function xdot = controller(cm,t,x,threat_report)
        fprintf("T= %d\t",t);
        q = x(1:2);
        qdot = x(3:4);

        % update current position for rest of class
        % This was a crazy bug
            % before get_target would always inversKen from [0,0]
            % there are more than one solution to inversKen
            % when static threat, we would pick the same sol again and again
            % But for moving targ...
            % it could oscillate between the two
            % these two have very different numeric qs
            % which got the controller stuck in a loop
        cm.set_pos(q(1), q(2));
        
        if any(isnan(threat_report))
            q_d = q; %tracking lost, come to stop
            fprintf("== No track ==\t");
        else
            q_d = cm.get_targeting(threat_report); %hmm how will tr get passed in??
        end

        Kp = 0.04;
        Kd = 0.40;

        u = Kp * (q_d - q) - Kd * qdot; %<- @Team: feel free tp play with this
            % -Kp drives it away form desired
        fprintf("U= %d\n", u);
        M = massMatrix(cm.BodyTree, q);
        G = gravityTorque(cm.BodyTree, q);
        C = velocityProduct(cm.BodyTree, q, qdot);
        tau = M*u + C + G;

        qddot = forwardDynamics(cm.BodyTree, q, qdot, tau);
        xdot = [qdot; qddot];
    end
end
end
