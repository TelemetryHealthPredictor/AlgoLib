using AlgoLib.Algorithms.Abstractions;
using AlgoLib.Algorithms.Implementations.Helpers.Kalman;
using AlgoLib.Data.Result_Objects;
using MathNet.Numerics.LinearAlgebra;
using ParameterDataLib;
using ThpUtils.Naming;

namespace AlgoLib.Algorithms.Implementations
{
    public class KalmanFilter : IKalmanFilter
    {
        private const ulong StabilizationMs = 60_000;

        private enum Stage
        {
            None,
            Predicted,
            Innovated,
            Updated,
            NoiseAdapted
        }

        private readonly string[] _parameterNames;
        private readonly IReadOnlySet<string> _wrapAroundParameters;

        private KalmanVariableGroup? _variables;

        private ulong? _lastFrameTimestamp;
        private ulong? _settlingStartTimestamp;

        private Stage _stage;
        private ulong _stepTimestamp;
        private double _frameDeltaT;

        public KalmanFilter(NamingData namingData)
        {
            _parameterNames = namingData.ParameterNames;
            _wrapAroundParameters = namingData.WrapAroundParameters;
        }

        public void Init(Vector<double> qc, Matrix<double> r0, double forgettingFactor)
        {
            ValidateBaseline(qc, r0);

            _variables = new KalmanVariableGroup(_parameterNames, _wrapAroundParameters, qc, r0, forgettingFactor);

            _stage = Stage.None;
            _lastFrameTimestamp = null;
            _settlingStartTimestamp = null;
        }

        public void Predict(ParameterData[] measurements)
        {
            KalmanVariableGroup variables = RequireVariables();

            _stage = Stage.None;
            variables.StartStep(measurements);

            if (measurements.Length == 0)
                return;

            UpdateTiming(measurements[0].TimestampMS, variables);

            variables.Predict();

            _stage = Stage.Predicted;
        }

        public void ComputeInnovation()
        {
            KalmanVariableGroup variables = RequireVariables();
            if (_stage != Stage.Predicted)
                return;

            variables.ComputeInnovation();

            _stage = Stage.Innovated;
        }

        public void Update()
        {
            KalmanVariableGroup variables = RequireVariables();
            if (_stage != Stage.Innovated)
                return;

            variables.Update();

            _stage = Stage.Updated;
        }

        public Vector<double>? ComputeZScores()
        {
            KalmanVariableGroup variables = RequireVariables();
            if (!IsUpdated())
                return null;

            variables.ComputeZScores();

            if (!IsStabilized())
                return null;

            Vector<double> zScores = variables.CollectZScores();

            if (zScores.Exists(double.IsNaN))
            {
                throw new NotFiniteNumberException();
            }

            return zScores;
        }

        public void SageHusa()
        {
            KalmanVariableGroup variables = RequireVariables();
            if (_stage != Stage.Updated)
                return;

            if (!IsUpdated() || !IsStabilized())
                return;

            variables.AdaptProcessNoise();

            _stage = Stage.NoiseAdapted;
        }

        public KalmanFilterResult? GetStepResult()
        {
            KalmanVariableGroup variables = RequireVariables();
            if (!IsUpdated() || !IsStabilized())
                return null;

            return new KalmanFilterResult()
            {
                ParameterZScores = variables.CollectZScores(),
                IndicesMeasured = variables.CollectMeasuredIndices(),
                ParameterValues = variables.CollectEstimates(),
                DeltaT = _frameDeltaT,
                TimestampMs = _stepTimestamp
            };
        }

        private KalmanVariableGroup RequireVariables()
        {
            return _variables
                ?? throw new InvalidOperationException($"{nameof(Init)} must be called first.");
        }

        private void ValidateBaseline(Vector<double> qc, Matrix<double> r0)
        {
            int count = _parameterNames.Length;

            if (qc.Count != count)
            {
                throw new ArgumentException($"Expected {count} Qc values, got {qc.Count}.", nameof(qc));
            }

            if (r0.RowCount != count || r0.ColumnCount != count)
            {
                throw new ArgumentException(
                    $"Expected R0 of {count} x {count}, got {r0.RowCount} x {r0.ColumnCount}.", nameof(r0));
            }

            for (int i = 0; i < count; i++)
            {
                for (int j = 0; j < count; j++)
                {
                    if (i != j && r0[i, j] != 0.0)
                        throw new ArgumentException($"R0 must be diagonal, but R0[{i}, {j}] = {r0[i, j]}.", nameof(r0));
                }
            }
        }

        private void UpdateTiming(ulong timestamp, KalmanVariableGroup variables)
        {
            _stepTimestamp = timestamp;
            _frameDeltaT = ComputeFrameDeltaT(timestamp);

            if (_settlingStartTimestamp is null && variables.AllHaveEstimates)
            {
                _settlingStartTimestamp = timestamp;
            }
        }

        private double ComputeFrameDeltaT(ulong timestamp)
        {
            if (_lastFrameTimestamp is not ulong lastTimestamp)
            {
                _lastFrameTimestamp = timestamp;
                return 0.0;
            }

            if (timestamp <= lastTimestamp)
                return 0.0;

            _lastFrameTimestamp = timestamp;
            return (timestamp - lastTimestamp) / 1000.0;
        }

        private bool IsUpdated()
        {
            return _stage is Stage.Updated or Stage.NoiseAdapted;
        }

        private bool IsStabilized()
        {
            return _settlingStartTimestamp is ulong start
                && _stepTimestamp >= start
                && _stepTimestamp - start >= StabilizationMs;
        }
    }
}