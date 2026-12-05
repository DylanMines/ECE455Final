classdef Tank
    %Tank tankect with BodyTree representation. The tank has a hull, a turret, two countermeasures, and a sensor arrangement. The sensor arrangement can be either a single sensor on top of the hull or four sensors at the corners of the hull.

    properties
        BodyTree
        CMs
    end

    properties (Constant)
        FOVNormals = [1 1 1; 1 -1 1; -1 1 1; -1 -1 1]
        FOVThreshold = 5
    end

    methods
        function tank = Tank(len_mast, len_barrel, sensorArragement, hide_cm2)
            %Construct an instance of this class. Usage: tnak(1) or tank(4)
            %   Create a new tank tankect. sensorArragement is either 1
            %   (360) or 4 (corners). 
            arguments
                %Length of mast and barrel should remain 0.4 to line up with graphical elements
                len_mast (1,1) double = 0.4
                len_barrel (1,1) double = 0.4
                sensorArragement (1,1) {mustBeMember(sensorArragement, [1, 4])} = 1
                hide_cm2 (1,1) logical = false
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

            % Countermeasure 1
            cm1 = CM(len_mast, len_barrel, trvec2tform([0.25 0 0.3]), '_cm1');
            addSubtree(tank.BodyTree, "turret", cm1.BodyTree);

            % Countermeasure 2
            if ~hide_cm2
                cm2 = CM(len_mast, len_barrel, trvec2tform([-0.25 0 0.3]) * axang2tform([0 0 1 pi]), '_cm2');
                addSubtree(tank.BodyTree, "turret", cm2.BodyTree);
                tank.CMs = {cm1, cm2};
            else
                tank.CMs = {cm1};
            end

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

        %Only use with 2 CMs, if 1 CM then assume 360 degree coverage
        function available = can_intercept(tank, target_sensor, sensor, configuration)
            arguments
                tank (1,1) Tank
                target_sensor (1,3) double
                sensor (1,1) string
                configuration = homeConfiguration(tank.BodyTree)
            end
            T_hull_sensor = getTransform(tank.BodyTree, configuration, sensor, "hull");
            target_hull_hom = T_hull_sensor * [target_sensor(:); 1];
            p = target_hull_hom(1:3);
            H1 = tank.FOVNormals(1:2, :);
            H2 = tank.FOVNormals(3:4, :);
            K = tank.FOVThreshold * ones(2, 1);

            cm1_available = all(-H1 * p <= -K);
            cm2_available = all(-H2 * p <= -K);
            available = [cm1_available, cm2_available];
        end


        %for now just for single 360 sensor
        %returns threat as seen by sensor
        function threat_report = get_threat_report(tank, threat_gps, configuration);
            arguments
                tank (1,1) Tank
                threat_gps (1,3) double
                configuration = homeConfiguration(tank.BodyTree)
            end
            sensor_transfrom = tank.getFrameTransform('sensor', configuration);

            point_sensor = sensor_transfrom * [threat_gps.';1];
            threat_report = point_sensor(1:3).';
        end      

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
        
        %CM targeting is done in base frame(turret once attached), convert sensor -> turret then input to CM targeting
        function target_turret = sensor_to_turret(tank, target_sensor, sensor, configuration)
            arguments
                tank (1,1) Tank
                target_sensor (1,3) double
                sensor (1,1) string
                configuration = homeConfiguration(tank.BodyTree)
            end

            T_turret_sensor = getTransform( ...
                tank.BodyTree, configuration, sensor, "turret");

            point_turret = T_turret_sensor * [target_sensor.'; 1];
            target_turret = point_turret(1:3).';
        end

        function thowaway_example_1(tank, threat_gps, configuration);
            arguments
                tank(1,1) Tank
                threat_gps (1,3) double
                configuration = homeConfiguration(tank.BodyTree)
            end
            fprintf("\nThreat at GPS [%.3f %.3f %.3f]\n", threat_gps);
            threat_report = tank.get_threat_report(threat_gps, configuration);
            fprintf("\nthreat seen by sensors at [%.3f %.3f %.3f]\n", threat_report);
            target_pos = tank.get_targeting(threat_report, 'launcher_cm1', configuration);
            fprintf("\nThreat at seen by Counter Measure 1 at [%.3f %.3f %.3f]\n", target_pos);

            %check and display
            checkT = getTransform(tank.BodyTree, configuration, 'launcher_cm1', 'base'); %cm to GPS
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
