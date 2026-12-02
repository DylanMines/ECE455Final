classdef CM
% TODO: add lock out region

properties
    BodyTree
    gimbal_q      % [yaw; pitch] last commanded configuration (col format)
    len_mast      % mount point -> elevation gimbal (vertical offset)
    len_barrel    % elevation gimbal -> muzzle / tool origin
end

methods
    function cm = CM(len_mast, len_barrel)
        %Construct an instance of this class.
        %   len_mast   -> height of the mast; yaw pivot at the mount,
        %                 elevation gimbal sits at the top
        %   len_barrel -> length of the barrel; tool ('launcher') at the tip
        %To avoid clipping ensure the mast is taller than the barrel
        arguments
            len_mast (1,1) double
            len_barrel (1,1) double
        end
        cm.len_mast = len_mast;
        cm.len_barrel = len_barrel;

        % base
        cm.BodyTree = rigidBodyTree;
        cm.BodyTree.DataFormat = 'col';
        cm.BodyTree.BaseName = 'mount_base';

        % mast: yaw pivot right where the CM mounts to the turret
        mastBody = rigidBody("mast");
        mastJoint = rigidBodyJoint("yawJoint", "revolute");
        mastJoint.JointAxis = [0 0 1];                     % spin about vertical
        setFixedTransform(mastJoint, trvec2tform([0 0 0])); % pivot at the mount
        mastBody.Joint = mastJoint;
        addBody(cm.BodyTree, mastBody, cm.BodyTree.BaseName);

        % elevation gimbal at the top of the mast.
        % Right-hand rule about -y tips the +x boresight UP, so
        % positive pitch = elevation.
        barrelBody = rigidBody("barrel");
        barrelJoint = rigidBodyJoint("pitchJoint", "revolute");
        barrelJoint.JointAxis = [0 -1 0];
        setFixedTransform(barrelJoint, trvec2tform([0 0 len_mast])); % gimbal at mast top
        barrelBody.Joint = barrelJoint;
        addBody(cm.BodyTree, barrelBody, "mast");

        % launcher (tool): frame at the muzzle with +z out the tube.
        % offset down the x of the barrel.
        % the rotation sets the frame convention that constraintAiming aims.
        % Need +z muzzle for inversken solver to work.
        launcherBody = rigidBody("launcher");
        launcherJoint = rigidBodyJoint("launcherJoint", "fixed");
        setFixedTransform(launcherJoint, ...
            trvec2tform([len_barrel 0 0]) * eul2tform([0 pi/2 0]));
        launcherBody.Joint = launcherJoint;
        addBody(cm.BodyTree, launcherBody, "barrel");

        cm.gimbal_q = [0; 0];
    end

    function set_pos(cm, yaw, pitch)
        arguments
            cm (1,1) CM
            yaw (1,1) double
            pitch (1,1) double
        end
        cm.gimbal_q = [yaw; pitch];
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
        aimCstr = constraintAiming("launcher");
        aimCstr.TargetPoint = threat_report;
        [q_target, solverInfo] = solver(cm.gimbal_q, aimCstr);
        %TODO maybe we will care about solverInfo in some use case. TBD
        %TODO lock out region
    end
end
end
