classdef Tank
    %Tank tankect with BodyTree representation. The tank has a hull, a turret, two countermeasures, and a sensor arrangement. The sensor arrangement can be either a single sensor on top of the hull or four sensors at the corners of the hull.

    properties
        BodyTree
        CMs
        Sensors
        configuration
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

            tank.configuration = homeConfiguration(tank.BodyTree);

            % Sensors
            if sensorArragement == 1
                sensor = rigidBody("sensor1");
                sensorJoint = rigidBodyJoint("sensorJoint","fixed");
                setFixedTransform(sensorJoint,trvec2tform([0, 0, 0.5]));
                sensor.Joint = sensorJoint;
                addBody(tank.BodyTree,sensor,"hull");
                sensor1 = Sensor( ...
                    "sensor1", ...
                    getTransform( ...
                        tank.BodyTree, ... 
                        tank.configuration, ...
                        'base', 'sensor1'), ...
                    180);
                tank.Sensors = {sensor1};
            elseif sensorArragement == 4
                for i = 1:4
                    sensor = rigidBody("sensor" + i);
                    sensorJoint = rigidBodyJoint("sensor" + i + "Joint","fixed");
                    %translate to corner of tank
                    %rotate so z+ is sensor center view and Y+ is up
                    %this took me some struggles
                    t3d_corner = [0.4 1.3 0.7;
                                -0.4 1.3 0.7;
                                -0.4 -1.2 0.5;
                                0.4 -1.20 0.5];
                    angle = (i-1)*pi/2 + pi/4;
                    setFixedTransform( ...
                        sensorJoint,trvec2tform(t3d_corner(i,:)) * ...
                        eul2tform([angle, pi/2, pi/2], 'ZXY'));

                    sensor.Joint = sensorJoint;
                    addBody(tank.BodyTree,sensor,"hull");
                    s = Sensor( ...
                        "sensor"+i, ...
                        getTransform( ...
                            tank.BodyTree, ... 
                            tank.configuration, ...
                            "base", "sensor"+i), ...
                        60);
                    tank.Sensors{i} = s;
                end
            end
        end

        function set_tank_config(tank, configuration)
            arguments
                tank (1,1) Tank
                configuration (1,:) double
            end
            tank.configuration = configuration;
        end

        function pos = get_sensor_pos(tank)
            arguments
                tank (1,1) Tank
            end
            pos = {};
            for i = 1:numel(tank.Sensors)
                pos{end+1} = tank.Sensors{i}.getPositionGPS();
            end
        end

        function new_point = frame_transfer(tank, start_frame, end_frame, poi)
            arguments
                tank (1,1) Tank
                start_frame (1,1) string
                end_frame (1,1) string
                poi (1,3) double
            end
            t = getTransform(tank.BodyTree, tank.configuration, ...
                start_frame, end_frame);
            new_point = t * [poi.'; 1];
            new_point = new_point(1:3).';
        end

        function drawSensors(tank, ax, threat_gps, dPlot)
            % Create-or-update every sensor's dot + FOV on ax, colored
            % by whether that sensor currently detects threat_gps.
            arguments
                tank (1,1) Tank
                ax (1,1) matlab.graphics.axis.Axes
                threat_gps (1,3) double
                dPlot (1,1) double {mustBePositive}
            end
            for i = 1:numel(tank.Sensors)
                tank.Sensors{i}.drawFOV(ax, threat_gps, dPlot);
            end
        end

        %Only use with 2 CMs, if 1 CM then assume 360 degree coverage
        function available = can_intercept(tank, target_turret)
            arguments
                tank (1,1) Tank
                target_turret (1,3) double
            end
            to_base = getTransform(tank.BodyTree, tank.configuration, 'turret', 'base');
            zone_to_base = to_base;
            zone_to_base(3,4) = 0;
            target_base = to_base * [target_turret.'; 1];
            target_zone = zone_to_base \ target_base;
            p = target_zone(1:3);
            H1 = tank.FOVNormals(1:2, :);
            H2 = tank.FOVNormals(3:4, :);
            K = tank.FOVThreshold * ones(2, 1);

            cm1_available = any(-H1 * p <= -K);
            cm2_available = any(-H2 * p <= -K);
            available = [cm1_available, cm2_available];
        end

        %returns threat in TURRET frame and name of sensors that see the threat
        function [threat_report, sensors_idx] = get_threat_report(tank, threat_gps);
            arguments
                tank (1,1) Tank
                threat_gps (1,3) double
            end
            sensors_idx = [];
            sensor_detects = {};
            threat_report = NaN(1,3);

            for i = 1:numel(tank.Sensors)
                s = tank.Sensors{i};
                [detect, sensor_detect] = s.detect(threat_gps);
                if detect
                    sensors_idx(end+1) = i;
                    sensor_detects{end+1} = sensor_detect;
                    fprintf("%s spots threat @[%.3f, %.3f, %.3f] in its own frame\n", ...
                        "sensor"+i, sensor_detect);
                else
                    fprintf("%s ~~NO THREAT~~\n", "sensor"+i);
                end
            end

            if ~isempty(sensor_detects)
                % first detect -> Turret Frame
                threat_report = tank.frame_transfer( ...
                    "sensor"+sensors_idx(1), "turret", sensor_detects{1});
            end
        end      
    end
end
