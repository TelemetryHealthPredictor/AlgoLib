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
        private readonly IReadOnlySet<string> _circularParameters;

        private bool _isInitialized;
        private Dictionary<string, KalmanFilterVariable> _variables = [];

        private ulong? _lastFrameTimestamp;
        private ulong? _settlingStartTimestamp;

        private Stage _stage;
        private ulong _stepTimestamp;
        private double _frameDeltaT;

        // The variables this step applies to, in batch order. First readings aren't included.
        private readonly List<KalmanFilterVariable> _measured = [];

        public KalmanFilter(NamingData namingData)
        {
            _parameterNames = namingData.ParameterNames;
            _circularParameters = namingData.CircularParameters;
        }

        public void Init(Vector<double> qc, Matrix<double> r0, double forgettingFactor)
        {
            ValidateBaseline(qc, r0);

            _variables = CreateVariables(qc, r0, forgettingFactor);
            ClearStep();

            _lastFrameTimestamp = null;
            _settlingStartTimestamp = null;

            _isInitialized = true;
        }

        public void Predict(ParameterData[] measurements)
        {
            EnsureInitialized();
            ClearStep();

            if (measurements.Length == 0)
                return;

            SetMeasurements(measurements);
            UpdateTiming(measurements[0].TimestampMS);

            foreach (KalmanFilterVariable variable in _measured)
            {
                variable.Predict();
            }

            _stage = Stage.Predicted;
        }

        public void ComputeInnovation()
        {
            EnsureInitialized();
            if (_stage != Stage.Predicted)
                return;

            foreach (KalmanFilterVariable variable in _measured)
            {
                variable.ComputeInnovation();
            }

            _stage = Stage.Innovated;
        }

        public void Update()
        {
            EnsureInitialized();
            if (_stage != Stage.Innovated)
                return;

            foreach (KalmanFilterVariable variable in _measured)
            {
                variable.Update();
            }

            _stage = Stage.Updated;
        }

        public Vector<double>? ComputeZScores()
        {
            EnsureInitialized();
            if (!IsUpdated())
                return null;

            foreach (KalmanFilterVariable variable in _measured)
            {
                variable.ComputeZScore();
            }

            if (!IsStabilized())
                return null;

            Vector<double> zScores = CollectZScores();

            if (zScores.Exists(double.IsNaN))
            {
                throw new NotFiniteNumberException();
            }

            return zScores;
        }

        public void SageHusa()
        {
            EnsureInitialized();
            if (_stage != Stage.Updated)
                return;

            if (!IsUpdated() || !IsStabilized())
                return;

            foreach (KalmanFilterVariable variable in _measured)
            {
                variable.AdaptProcessNoise();
            }

            _stage = Stage.NoiseAdapted;
        }

        public KalmanFilterResult? GetStepResult()
        {
            EnsureInitialized();
            if (!IsUpdated() || !IsStabilized())
                return null;

            return new KalmanFilterResult()
            {
                ParameterZScores = CollectZScores(),
                IndicesMeasured = [.. _measured.Select(variable => variable.Index)],
                ParameterValues = CollectEstimates(),
                DeltaT = _frameDeltaT,
                TimestampMs = _stepTimestamp
            };
        }

        private void EnsureInitialized()
        {
            if (!_isInitialized)
                throw new InvalidOperationException($"{nameof(Init)} must be called first.");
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

        private Dictionary<string, KalmanFilterVariable> CreateVariables(
            Vector<double> qc, Matrix<double> r0, double forgettingFactor)
        {
            Dictionary<string, KalmanFilterVariable> variables = new(_parameterNames.Length);

            for (int i = 0; i < _parameterNames.Length; i++)
            {
                bool isCircular = _circularParameters.Contains(_parameterNames[i]);
                KalmanFilterVariable variable = new(i, qc[i], r0[i, i], forgettingFactor, isCircular);

                if (!variables.TryAdd(_parameterNames[i], variable))
                {
                    throw new InvalidOperationException(
                        $"Parameter name '{_parameterNames[i]}' appears more than once.");
                }
            }

            return variables;
        }

        private void ClearStep()
        {
            _stage = Stage.None;
            _measured.Clear();

            foreach (KalmanFilterVariable variable in _variables.Values)
            {
                variable.ClearStep();
            }
        }

        private void SetMeasurements(ParameterData[] measurements)
        {
            foreach (ParameterData measurement in measurements)
            {
                if (!_variables.TryGetValue(measurement.Name, out KalmanFilterVariable? variable))
                    continue;

                bool isFirstReading = !variable.HasEstimate;

                variable.SetMeasurement(measurement);

                if (!isFirstReading)
                {
                    _measured.Add(variable);
                }
            }
        }

        private void UpdateTiming(ulong timestamp)
        {
            _stepTimestamp = timestamp;
            _frameDeltaT = ComputeFrameDeltaT(timestamp);

            if (_settlingStartTimestamp is null && AllParametersMeasured())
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

        private bool AllParametersMeasured()
        {
            return _variables.Values.All(variable => variable.HasEstimate);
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

        private Vector<double> CollectZScores()
        {
            double[] zScores = new double[_parameterNames.Length];

            foreach (KalmanFilterVariable variable in _variables.Values)
            {
                zScores[variable.Index] = variable.ZScore;
            }

            return Vector<double>.Build.Dense(zScores);
        }

        private double[] CollectEstimates()
        {
            double[] estimates = new double[_parameterNames.Length];

            foreach (KalmanFilterVariable variable in _variables.Values)
            {
                estimates[variable.Index] = variable.EstimatedValue;
            }

            return estimates;
        }
    }
}
