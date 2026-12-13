classdef KalmanOptions
    %KALMANOPTIONS All of the setup options for a m-by-n Kalman Filter.
    %
    %   MeasurementSize - The number of rows in each measurement
    %   StateSize       - The number of rows in the state
    %
    %   StateTransition - A function that returns a square matrix used to
    %       approximate the state in the next timestep.
    %
    %   StateConversion - A rectangular matrix used to convert from
    %       state-space to measurement space.
    %
    %   NoiseCov        - An approximation of the covariance matrix of
    %       system noise. It is used to add uncertainty to the future state
    %       estimate.

    properties
        MeasurementSize (1,1) double
        StateSize (1,1) double

        StateTransition
        StateConversion double
        NoiseCov double
    end

    methods
        function obj = KalmanOptions(measurementSize, stateSize)
            %KALMANOPTIONS Construct a set of options for an m-by-n Kalman
            %   Filter.
            %
            %   measurementSize - also known as `m`, is the number of rows
            %       in each measurement.
            %   staetSize       - also known as `n`, is the number of rows
            %       of state

            arguments
                measurementSize (1,1) double
                stateSize (1,1) double
            end

            obj.MeasurementSize = measurementSize;
            obj.StateSize = stateSize;

            % Add invalid default values
            obj.StateTransition = @(dt) [];
            obj.StateConversion = [];
            % Add a valid noise covariance matrix so that it is optional
            obj.NoiseCov = ones(obj.StateSize);
        end

        function obj = transition(obj, transitionMatrix)
            %TRANSITION set the state transition matrix function
            %   The state transition matrix transforms a state vector into
            %   a likely state vector for the next timestep. Because this
            %   often relies on the time, use a function handle here that
            %   returns a matrix when given Δtime.

            arguments
                obj KalmanOptions
                transitionMatrix
            end
            
            % check that it is the correct size of matrix
            dimensions = size(transitionMatrix(1));
            errMsg = sprintf("The transition function returns a matrix of the wrong size. (expected %.f by %.f)", obj.StateSize, obj.StateSize);
            assert(dimensions(1) == obj.StateSize && dimensions(2) == obj.StateSize, errMsg);

            obj.StateTransition = transitionMatrix;
        end

        function obj = conversion(obj, conversionMatrix)
            %CONVERSION Set the state conversion matrix
            %   The state conversion matrix reduces the state from
            %   state-space (ℝ^n) to measurement-space (ℝ^m). It is often
            %   just a rectangular matrix with ones along the main
            %   diagonal.

            arguments
                obj KalmanOptions
                conversionMatrix double
            end

            % check that it is the correct size of matrix
            dimensions = size(conversionMatrix);
            errMsg = sprintf("The state conversion matrix is the wrong size. (expected %.f by %.f)", obj.MeasurementSize, obj.StateSize);
            assert(dimensions(1) == obj.MeasurementSize && dimensions(2) == obj.StateSize, errMsg);

            obj.StateConversion = conversionMatrix;
        end

        function obj = noise(obj, noiseCov)
            %NOISE Set the noise covariance matrix
            %   The noise covariance matrix is used to add uncertainty to
            %   the state estimation. It will improve the filter to make it
            %   more accurate, but it will work without one.

            arguments
                obj KalmanOptions
                noiseCov double
            end

            % check that it is the correct size of matrix
            dimensions = size(noiseCov);
            errMsg = sprintf("The noise covariance matrix is the wrong size. (expected %.f by %.f)", obj.StateSize, obj.StateSize);
            assert(dimensions(1) == obj.StateSize && dimensions(2) == obj.StateSize, errMsg);

            obj.NoiseCov = noiseCov;
        end

        function validate(obj)
            %VALID Check if the options are valid, and panic if they aren't
            %   Functionally, all this does is check the dimensions of each
            %   matrix option with the configured measurement ad state
            %   sizes.
            
            assert(isequal(size(obj.StateTransition(1)), [obj.StateSize obj.StateSize]), "Transition Matix is wrong size size")
            assert(isequal(size(obj.StateConversion), [obj.MeasurementSize obj.StateSize]), "Conversion Matrix is wrong size")
            assert(isequal(size(obj.NoiseCov), [obj.StateSize obj.StateSize]), "Noise Cov Matrix is wrong size")
        end
    end
end