classdef Plotter < handle
    %PLOTTER Summary of this class goes here
    %   Detailed explanation goes here

    properties
        distanceFromTarget
    end

    methods
        function obj = Plotter(size)
            %PLOTTER Construct an instance of this class
            %   Detailed explanation goes here
            obj.distanceFromTarget = NaN(size, 2);
        end

        function recordDistance(obj, distance, index, time)
            %METHOD1 Summary of this method goes here
            %   Detailed explanation goes here
            obj.distanceFromTarget(time, index) = distance;
        end

        function plotResults(obj, t, q, qdot, t_step)
            disp("Total time to intercept: ")
            disp(length(t)*t_step)
            % plot results
            numCM = 1;
            if any(obj.distanceFromTarget(:, 2))
                numCM = 2;
            end
            figure(2)
            subplot(2 + numCM,1,1)
            plot(t,q,'linewidth',2)
            title("Configuration Q")
            xlabel('$t$', 'Interpreter','latex')
            legend('$q_1$', '$q_2$', 'interpreter', 'latex')

            subplot(2 + numCM,1,2)
            plot(t,qdot,'linewidth',2)
            title("Configuration Q dot")
            xlabel('$t$', 'Interpreter','latex')
            legend('$\dot{q}_1$', '$\dot{q}_2$', 'interpreter', 'latex')
            subplot(2 + numCM,1,3)
            plot(t*t_step, obj.distanceFromTarget(:, 1), 'linewidth', 2)
            title("Distance error of targetting")
            xlabel('$t$', 'Interpreter','latex')
            ylabel('$distanceFromTarget$', 'Interpreter','latex')

            if numCM == 2
                subplot(2 + numCM,1,4)
                plot(t*t_step, obj.distanceFromTarget(:, 2), 'linewidth', 2)
                title("Distance error of targetting")
                xlabel('$t$', 'Interpreter','latex')
                ylabel('$distanceFromTarget$', 'Interpreter','latex')
            end
        end
    end
end