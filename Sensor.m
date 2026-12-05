classdef Sensor
properties
    transform_gps2sensor % fixed assuming tank not moving
    halfAngle
end

methods
    function sensor = Sensor(transform_gps2sensor, halfAngle)
        sensor.transform_gps2sensor = transform_gps2sensor;
        sensor.halfAngle = halfAngle;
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
    
