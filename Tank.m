classdef Tank
    %Tank tankect with BodyTree representation. The tank has a hull, a turret, two countermeasures, and a sensor arrangement. The sensor arrangement can be either a single sensor on top of the hull or four sensors at the corners of the hull.

    properties
        BodyTree
        cm1
    end

    methods
        function tank = Tank(sensorArragement)
            %Construct an instance of this class. Usage: tnak(1) or tank(4)
            %   Create a new tank tankect. sensorArragement is either 1
            %   (360) or 4 (corners). 
            arguments
                sensorArragement (1,1) {mustBeMember(sensorArragement, [1, 4])} = 1
            end
            % base
            tank.BodyTree = rigidBodyTree;
            tank.BodyTree.DataFormat = 'col';
            tank.BodyTree.BaseName = 'base';

            % hull frame
                baseBody = rigidBody("hull");
                addVisual(baseBody, "Mesh", "Hull.stl")
                addBody(tank.BodyTree,baseBody,tank.BodyTree.BaseName)
            
            % turret frame
                turretBody = rigidBody("turret");
                addVisual(turretBody, "Mesh", "Turret.stl")
                turretJoint = rigidBodyJoint("turretJoint","revolute");
                setFixedTransform(turretJoint,trvec2tform([0, 0, 0.62]));
                turretBody.Joint = turretJoint;
                addBody(tank.BodyTree,turretBody,"hull");

            %FIXME: replace cms with new cm class
            % Countermeasure 1
                cm1Mount = rigidBody("cm1Mount");
                cm1MountJoint = rigidBodyJoint("cm1MountJoint", "fixed");
                setFixedTransform(cm1MountJoint,trvec2tform([0.25, 0, 0.3]));
                cm1Mount.Joint = cm1MountJoint;
                addBody(tank.BodyTree, cm1Mount, "turret");
                
                tank.cm1 = CM();
                addSubtree(tank.BodyTree, "cm1Mount", tank.cm1.BodyTree);

            % Countermeasure 1 old
                % cm1Yaw = rigidBody("cm1Yaw");
                % addVisual(cm1Yaw, "Mesh", "CMYaw.stl")
                % cm1YawJoint = rigidBodyJoint("cm1YawJoint","revolute");
                % setFixedTransform(cm1YawJoint,trvec2tform([0.25, 0, 0.3]));
                % cm1Yaw.Joint = cm1YawJoint;
                % addBody(tank.BodyTree,cm1Yaw,"turret");

                % cm1Pitch = rigidBody("cm1Pitch");
                % addVisual(cm1Pitch, "Mesh", "CMPitch.stl")
                % cm1PitchJoint = rigidBodyJoint("cm1PitchJoint","revolute");
                % setFixedTransform(cm1PitchJoint,trvec2tform([0, 0, 0.4]));
                % cm1Pitch.Joint = cm1PitchJoint;
                % addBody(tank.BodyTree,cm1Pitch,"cm1Yaw");
                %
                % cm1 = rigidBody("cm1");
                % cm1Joint = rigidBodyJoint("cm1Joint","fixed");
                % setFixedTransform(cm1Joint,trvec2tform([0.4, 0, 0.03]));
                % cm1.Joint = cm1Joint;
                % addBody(tank.BodyTree,cm1,"cm1Pitch");

            % Countermeasure 2 old
                cm2Yaw = rigidBody("cm2Yaw");
                cm2YawJoint = rigidBodyJoint("cm2YawJoint","revolute");
                setFixedTransform(cm2YawJoint,trvec2tform([-0.5, 0, 0.5]));
                cm2Yaw.Joint = cm2YawJoint;
                addBody(tank.BodyTree,cm2Yaw,"turret");

                cm2Pitch = rigidBody("cm2Pitch");
                cm2PitchJoint = rigidBodyJoint("cm2PitchJoint","revolute");
                setFixedTransform(cm2PitchJoint,trvec2tform([0, 0, 0])); % wrist singularity here 
                cm2Pitch.Joint = cm2PitchJoint;
                addBody(tank.BodyTree,cm2Pitch,"cm2Yaw");

                cm2 = rigidBody("cm2");
                cm2Joint = rigidBodyJoint("cm2Joint","fixed");
                setFixedTransform(cm2Joint,trvec2tform([0, -0.2, 0]));
                cm2.Joint = cm2Joint;
                addBody(tank.BodyTree,cm2,"cm2Pitch");

            % Sensors
                if sensorArragement == 1
                    sensor = rigidBody("sensor");
                    sensorJoint = rigidBodyJoint("sensorJoint","fixed");
                    setFixedTransform(sensorJoint,trvec2tform([0, 0, 0.5]));
                    sensor.Joint = sensorJoint;
                    addBody(tank.BodyTree,sensor,"hull");
                elseif sensorArragement == 4
                    for i = 1:4
                        sensor = rigidBody("sensor" + i);
                        sensorJoint = rigidBodyJoint("sensor" + i + "Joint","fixed");
                        angle = (i-1)*pi/2 + pi/4;
                        setFixedTransform(sensorJoint,trvec2tform([0.5*cos(angle), 0.5*sin(angle), 0.5]));
                        sensor.Joint = sensorJoint;
                        addBody(tank.BodyTree,sensor,"hull");
                    end
                end

        end
        function transform = getFrameTransform(tank, frame, configuration)
            arguments
                tank (1,1) Tank
                frame (1,1) string
                configuration = homeConfiguration(tank.BodyTree)
            end
            transform = getTransform(tank.BodyTree, configuration, 'base', frame);
        end

        %for now just for single 360 sensor
        %returns threat as seen by sensor in Hull Frame
        function threat_report = get_threat_report(tank, threat_gps, configuration);
            arguments
                tank (1,1) Tank
                threat_gps (1,3) double
                configuration = homeConfiguration(tank.BodyTree)
            end
            s = 'sensor'; % later do sensor selection
            sensor_transfrom = tank.getFrameTransform(s, configuration);

            point_sensor = sensor_transfrom * [threat_gps.';1];
            hull_transform = getTransform( ...
                tank.BodyTree, configuration, s, 'hull');
            threat_report = (hull_transform * point_sensor)
            threat_report = threat_report(1:3);
        end      

        %Convert threat report to frame of CM base.
        function tr_handoff = assign_cm(tank, threat_report, cm_mount, configuration);
            arguments
                tank (1,1) Tank
                threat_report (1,3) double
                cm_mount (1,1) string
                configuration = homeConfiguration(tank.BodyTree)
            end
            
            transform = getTransform( ...
                tank.BodyTree, configuration, 'hull', cm_mount);
            tr_handoff = (transform * [threat_report.';1]);
            tr_handoff = tr_handoff(1:3);
        end

        % Main Sim Function
        function results = defeat(tank, threat_gps, configuration)
            arguments
                tank (1,1) Tank
                threat_gps (1,3) double
                configuration = homeConfiguration(tank.BodyTree)
            end
            threat_report = tank.get_threat_report(threat_gps, configuration);
            fprintf("Threat @GPS[%.3f %.3f %.3f] seen by tank as @HUL[%.3f%.3f%.3f]", ...
                threat_gps, threat_report);

            %give TR to CM; for now hard sel CM1
            threat_cm = tank.assign_cm(threat_report, "cm1Mount", configuration);

            %TODO run sim to get all Time points; for now just snap
            q_aim = tank.cm1.get_targeting(threat_cm);
            
            %get ray and convert to GPS
            [tip, ray_end] = tank.cm1.get_ray(q_aim, threat_cm);
            transform = getTransform(tank.BodyTree, configuration, "cm1Mount" ,"base");
            tip = (transform * [tip.';1]);
            tip = tip(1:3);
            ray_end = (transform * [ray_end.';1]);
            ray_end = ray_end(1:3);

            results = [1, q_aim.', 0, tip.', ray_end.']; %[time, q, qdot, [ray]]
        end

        %% TO BE DELETED
        function target_pos = get_targeting(tank, threat_report, cm, configuration);
            arguments
                tank (1,1) Tank
                threat_report (1,3) double
                cm (1,1) string
                configuration = homeConfiguration(tank.BodyTree)
            end
            cm_transfrom = getTransform(tank.BodyTree, configuration, 'sensor', cm);
            point_report = cm_transfrom * [threat_report.' ; 1];
            target_pos = point_report(1:3).';
        end

        %% TO BE DELETED
        function thowaway_example_1(tank, threat_gps, configuration);
            arguments
                tank(1,1) Tank
                threat_gps (1,3) double
                configuration = homeConfiguration(tank.BodyTree)
            end
            fprintf("\nThreat at GPS [%.3f %.3f %.3f]\n", threat_gps);
            threat_report = tank.get_threat_report(threat_gps, configuration);
            fprintf("\nthreat seen by sensors at [%.3f %.3f %.3f]\n", threat_report);
            target_pos = tank.get_targeting(threat_report, 'cm1', configuration);
            fprintf("\nThreat at seen by Counter Measure 1 at [%.3f %.3f %.3f]\n", target_pos);

            %check and display
            checkT = getTransform(tank.BodyTree, configuration, 'cm1', 'base'); %cm to GPS
            cm_pos = checkT(1:3, 4); %start
            checkEnd = checkT * [target_pos.'; 1]; %end
            
            figure;
            %show tank
            ftank = show(tank.BodyTree, configuration);
            hold(ftank, 'on');

            %show threat
            plot3(ftank, threat_gps(1), threat_gps(2), threat_gps(3), ...
                'ro', 'MarkerFaceColor', 'y', 'MarkerSize', 8);
            text(ftank, threat_gps(1), threat_gps(2), threat_gps(3), ' Threat');

            %show trace
            plot3(ftank, ...
                [cm_pos(1), checkEnd(1)], ...
                [cm_pos(2), checkEnd(2)], ...
                [cm_pos(3), checkEnd(3)], ...
                'r-', 'LineWidth', 2);

            axis(ftank, 'equal');
            axis(ftank, 'padded');
            grid(ftank, 'on');
            hold(ftank, 'off');
        end
    end
end
