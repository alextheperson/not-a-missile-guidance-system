classdef KalmanFilter
    %KALMANFILTER Runs a step-wise configurable kalman filter on some data.
    %   Each timestep, it create an estimate of where the system state will
    %   go next, with some uncertainty. It then receives a measurement,
    %   also with some uncertainty. Finally, it combines those two
    %   measurements together, proportionally based on their respective 
    %   uncertainties.

    properties
        Options KalmanOptions

        State double
        StateCov double
    end

    methods
        function obj = KalmanFilter(options)
            %KALMANFILTER Construct a Kalman Filter with the specified
            %   options.

            arguments
                options KalmanOptions
            end

            options.validate();

            obj.Options = options;
        end

        function [state, stateCov, obj] = init(obj, state, stateCov)
            %INIT Manually advance the kalman filter

            arguments
                obj KalmanFilter
                state double
                stateCov double
            end

            obj.State = state;
            obj.StateCov = stateCov;
        end

        function [state, stateCov, obj] = step(obj, measurement, measuermentCov, deltaTime)
            %STEP Take another measurement and use it to advance the state
            %   of the filter.

            arguments
                obj KalmanFilter
                measurement double
                measuermentCov double
                deltaTime double
            end

            % Compute the state estimate
            [estState, estStateCov] = obj.estimate(deltaTime);

            % Compute the kalman gain
            kGain = obj.kGain(measuermentCov, estStateCov);

            % Compute the new state
            state = estState + kGain * (measurement - obj.Options.StateConversion * estState);
            stateCov = estStateCov - kGain * obj.Options.StateConversion * estStateCov;

            obj.State = state;
            obj.StateCov = stateCov;
        end

        function [estState, estStateCov] = estimate(obj, deltaTime)
            %ESTIMATE Estimate the state (and uncertainty) `deltaTime` into the future.

            arguments
                obj KalmanFilter
                deltaTime double
            end

            % get the state transition matrix
            stateTransition = obj.Options.StateTransition(deltaTime);

            % estimate the next state (and uncertainty)
            estState = stateTransition * obj.State;
            estStateCov = stateTransition * obj.StateCov * stateTransition' + obj.Options.NoiseCov;
        end

        function gain = kGain(obj, measurementCov, estStateCov)
            %KGAIN Compute the Kalman Gain based on the uncertainty of the
            %   measurement and the uncertainty of the state estimate.

            arguments
                obj KalmanFilter
                measurementCov double
                estStateCov double
            end

            stateConversion = obj.Options.StateConversion;

            gain = estStateCov * stateConversion' * inv(stateConversion * estStateCov * stateConversion' + measurementCov);
        end
    end
end