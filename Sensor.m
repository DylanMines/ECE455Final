classdef Sensor < handle
properties
    name
    transform_gps2sensor % fixed assuming tank not moving
    transform_sensor2gps % fixed assuming tank not moving
    halfAngle
    dotHandle = []
    fovHandle = []
    drawAxes = []
    lastDPlot = NaN
end

methods
    function sensor = Sensor(name, transform_gps2sensor, halfAngle)
        sensor.name = name;
        sensor.transform_gps2sensor = transform_gps2sensor;
        sensor.transform_sensor2gps = inv(transform_gps2sensor);
        sensor.halfAngle = halfAngle;
    end

    function pos = getPositionGPS(sensor)
        pos = sensor.transform_sensor2gps(1:3,4);
    end

    function verts = getFOVVerticesWorld(sensor, dPlot)
        % verts: 5x3 GPS/base coordinates [apex; far corners...]
        % local sensor axes: [transverse, up, forward]
        arguments
            sensor (1,1) Sensor
            dPlot (1,1) double {mustBePositive}
        end
        tanHalf = tand(sensor.halfAngle);
        hx = dPlot*tanHalf;
        hy = hx; % square pyramid: one halfAngle governs both axes
        local = [0  0  0;
                -hx -hy dPlot;
                 hx -hy dPlot;
                 hx  hy dPlot;
                -hx  hy dPlot];
        hom = sensor.transform_sensor2gps * [local.'; ones(1,5)];
        verts = hom(1:3,:).';
    end

    function drawFOV(sensor, ax, threat_gps, dPlot)
        % Create-or-update this sensor's dot + FOV frustum on ax.
        % Color is green when this sensor currently detects threat_gps.
        arguments
            sensor (1,1) Sensor
            ax (1,1) matlab.graphics.axis.Axes
            threat_gps (1,3) double
            dPlot (1,1) double {mustBePositive}
        end

        detected = sensor.detect(threat_gps);
        if detected
            color = [0 1 0];
        else
            color = [0.55 0.55 0.55];
        end

        needCreate = isempty(sensor.dotHandle) || isempty(sensor.fovHandle) ...
            || ~isvalid(sensor.dotHandle) || ~isvalid(sensor.fovHandle) ...
            || isempty(sensor.drawAxes) || ~isvalid(sensor.drawAxes) ...
            || sensor.drawAxes ~= ax;

        if needCreate
            if ~isempty(sensor.dotHandle) && isvalid(sensor.dotHandle)
                delete(sensor.dotHandle);
            end
            if ~isempty(sensor.fovHandle) && isvalid(sensor.fovHandle)
                delete(sensor.fovHandle);
            end
            pos = sensor.getPositionGPS();
            sensor.dotHandle = scatter3(ax, pos(1), pos(2), pos(3), 90, ...
                color, 'filled', 'MarkerEdgeColor', 'k');
            sensor.fovHandle = patch(ax, ...
                'Vertices', sensor.getFOVVerticesWorld(dPlot), ...
                'Faces', [1 2 3; 1 3 4; 1 4 5; 1 5 2; 2 3 4; 2 4 5], ...
                'FaceColor', color, 'FaceAlpha', 0.08, ...
                'EdgeColor', color, 'EdgeAlpha', 0.45);
            sensor.drawAxes = ax;
            sensor.lastDPlot = dPlot;
        elseif dPlot ~= sensor.lastDPlot
            set(sensor.fovHandle, 'Vertices', sensor.getFOVVerticesWorld(dPlot));
            sensor.lastDPlot = dPlot;
        end

        set(sensor.dotHandle, 'CData', color);
        set(sensor.fovHandle, 'FaceColor', color, 'EdgeColor', color);
    end



    % I want the sensor orition to be [heading, elvation, forward]
        % ie Sensor looks down the Z+
    function [detected, sensor_detect] = detect(sensor, threat_gps)
        arguments
            sensor  (1,1) Sensor
            threat_gps (1,3) double
        end
        sensor_detect = sensor.transform_gps2sensor * [threat_gps.';1];
        sensor_detect = sensor_detect(1:3).';

        if sensor.halfAngle == 180
            detected = true;
            return
        end
        %check if in field of view.
        tanHalf = tand(sensor.halfAngle);
        H = [1 0 -tanHalf;
            -1 0 -tanHalf;
             0 -1 -tanHalf;
             0 1 -tanHalf];
        k = zeros(4,1);
        detected = all(H*sensor_detect.' <= k) && ...
            sensor_detect(3).' > 0; %can't be behind sensor
    end
%-
end
end
    
