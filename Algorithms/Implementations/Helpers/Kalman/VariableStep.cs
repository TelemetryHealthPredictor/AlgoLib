using ParameterDataLib;

namespace AlgoLib.Algorithms.Implementations.Helpers.Kalman
{
    internal readonly record struct VariableStep(ParameterData Measurement)
    {
        public double DeltaT { get; init; }

        public Innovation Innovation { get; init; }
    }
}
