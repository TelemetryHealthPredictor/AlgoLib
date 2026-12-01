using AlgoLib.Algorithms.Abstractions;
using AlgoLib.Algorithms.Implementations.Helpers.Cusum;
using AlgoLib.Data.Result_Objects;
using ThpUtils.Naming;

namespace AlgoLib.Algorithms.Implementations
{
    public class Cusum : ICusum
    {
        private enum Stage
        {
            None,
            Recalculated,
            AnomaliesComputed,
            RawComputed
        }

        // Parameter order of every array Cusum receives and returns.
        // Also turns a parameter's index into its key in _variables.
        private readonly string[] _parameterNames;

        // ---- One per parameter, keyed by name. Replaced by Init ----
        private bool _isInitialized;
        private Dictionary<string, CusumVariable> _variables = [];

        // ---- Current step only ----
        private Stage _stage;
        private KalmanFilterResult? _kalmanResult;
        private readonly List<string> _anomalousNames = [];
        private readonly List<double> _anomalousValues = [];
        private double _cusumRaw;

        public Cusum(NamingData namingData)
        {
            _parameterNames = namingData.ParameterNames;
        }

        /// <summary>Sets the baseline values and resets the CUSUM as if it never ran.</summary>
        /// <param name="slacks">Slack (K) per parameter, in units of standard deviations.</param>
        /// <param name="thresholds">
        /// Decision threshold (h) per parameter, in units of standard deviations.
        /// Can be empty if only <see cref="RecalculateCusums"/> will be used.
        /// </param>
        public void Init(double[] slacks, double[] thresholds)
        {
            ValidateBaseline(slacks, thresholds);

            // If creating the variables fails, the previous variables and step stay as they were
            _variables = CreateVariables(slacks, thresholds);
            ClearStep();

            _isInitialized = true;
        }

        public double[] RecalculateCusums(KalmanFilterResult kalmanResult)
        {
            EnsureInitialized();

            ClearStep();
            _kalmanResult = kalmanResult;

            foreach (int i in kalmanResult.IndicesMeasured)
            {
                GetVariable(i).Update(kalmanResult.ParameterZScores[i]);
            }

            double[] result = new double[_parameterNames.Length];
            for (int i = 0; i < result.Length; i++)
            {
                result[i] = GetVariable(i).Value;
            }

            _stage = Stage.Recalculated;
            return result;
        }

        public void ComputeAnomalies()
        {
            KalmanFilterResult kalmanResult = Require(Stage.Recalculated, nameof(RecalculateCusums));

            _anomalousNames.Clear();
            _anomalousValues.Clear();

            for (int i = 0; i < _parameterNames.Length; i++)
            {
                if (GetVariable(i).IsAnomalous)
                {
                    _anomalousNames.Add(_parameterNames[i]);
                    _anomalousValues.Add(kalmanResult.ParameterValues[i]);
                }
            }

            _stage = Stage.AnomaliesComputed;
        }

        public double ComputeCusumRaw()
        {
            KalmanFilterResult kalmanResult = Require(Stage.AnomaliesComputed, nameof(ComputeAnomalies));

            _cusumRaw = 0;
            foreach (CusumVariable variable in _variables.Values)
            {
                _cusumRaw += variable.Excess;
            }

            _stage = Stage.RawComputed;

            return _cusumRaw;
        }

        public CusumResult GetStepResult()
        {
            KalmanFilterResult kalmanResult = Require(Stage.RawComputed, nameof(ComputeCusumRaw));

            return new CusumResult()
            {
                AnomalousParameterNames = [.. _anomalousNames],
                AnomalousParameterValues = [.. _anomalousValues],
                CusumRaw = _cusumRaw,
                TimestampMs = kalmanResult.TimestampMs
            };
        }

        private void ValidateBaseline(double[] slacks, double[] thresholds)
        {
            if (slacks.Length != _parameterNames.Length)
            {
                throw new ArgumentException(
                    $"Expected {_parameterNames.Length} slacks, got {slacks.Length}.", nameof(slacks));
            }

            if (thresholds.Length != 0 && thresholds.Length != _parameterNames.Length)
            {
                throw new ArgumentException(
                    $"Expected 0 or {_parameterNames.Length} thresholds, got {thresholds.Length}.", nameof(thresholds));
            }
        }

        private Dictionary<string, CusumVariable> CreateVariables(double[] slacks, double[] thresholds)
        {
            Dictionary<string, CusumVariable> variables = new(_parameterNames.Length);

            for (int i = 0; i < _parameterNames.Length; i++)
            {
                double? threshold = thresholds.Length == 0 ? null : thresholds[i];

                if (!variables.TryAdd(_parameterNames[i], new CusumVariable(slacks[i], threshold)))
                {
                    throw new InvalidOperationException(
                        $"Parameter name '{_parameterNames[i]}' appears more than once.");
                }
            }

            return variables;
        }

        private CusumVariable GetVariable(int parameterIndex)
        {
            return _variables[_parameterNames[parameterIndex]];
        }

        private void EnsureInitialized()
        {
            if (!_isInitialized)
                throw new InvalidOperationException($"{nameof(Init)} must be called first.");
        }

        private KalmanFilterResult Require(Stage required, string requiredStep)
        {
            EnsureInitialized();

            if (_stage < required)
                throw new InvalidOperationException($"{requiredStep} must be called first.");

            return _kalmanResult!;
        }

        private void ClearStep()
        {
            _stage = Stage.None;
            _kalmanResult = null;
            _anomalousNames.Clear();
            _anomalousValues.Clear();
            _cusumRaw = 0.0;
        }
    }
}