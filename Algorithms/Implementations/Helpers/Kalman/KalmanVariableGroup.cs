using MathNet.Numerics.LinearAlgebra;
using ParameterDataLib;

namespace AlgoLib.Algorithms.Implementations.Helpers.Kalman
{
    internal sealed class KalmanVariableGroup
    {
        private readonly Dictionary<string, KalmanFilterVariable> _variablesByName;

        // The variables this step applies to, in batch order. First readings aren't included.
        private readonly List<KalmanFilterVariable> _measured = [];

        public KalmanVariableGroup
        (
            string[] parameterNames,
            IReadOnlySet<string> wrapAroundParameters,
            Vector<double> qc,
            Matrix<double> r0,
            double forgettingFactor
        )
        {
            _variablesByName = new(parameterNames.Length);

            for (int i = 0; i < parameterNames.Length; i++)
            {
                string name = parameterNames[i];
                bool isWrapAround = wrapAroundParameters.Contains(name);

                if (!_variablesByName.TryAdd(name, new(i, qc[i], r0[i, i], forgettingFactor, isWrapAround)))
                    throw new InvalidOperationException($"Parameter name '{name}' appears more than once.");
            }
        }

        public bool AllHaveEstimates => _variablesByName.Values.All(variable => variable.HasEstimate);

        public void StartStep(ParameterData[] measurements)
        {
            ClearStep();

            foreach (ParameterData measurement in measurements)
            {
                if (!_variablesByName.TryGetValue(measurement.Name, out KalmanFilterVariable? variable))
                    continue;

                bool isFirstReading = !variable.HasEstimate;

                variable.SetMeasurement(measurement);

                if (!isFirstReading)
                {
                    _measured.Add(variable);
                }
            }
        }

        public void Predict()
        {
            foreach (KalmanFilterVariable variable in _measured)
            {
                variable.Predict();
            }
        }

        public void ComputeInnovation()
        {
            foreach (KalmanFilterVariable variable in _measured)
            {
                variable.ComputeInnovation();
            }
        }

        public void Update()
        {
            foreach (KalmanFilterVariable variable in _measured)
            {
                variable.Update();
            }
        }

        public void ComputeZScores()
        {
            foreach (KalmanFilterVariable variable in _measured)
            {
                variable.ComputeZScore();
            }
        }

        public void AdaptProcessNoise()
        {
            foreach (KalmanFilterVariable variable in _measured)
            {
                variable.AdaptProcessNoise();
            }
        }

        public Vector<double> CollectZScores()
        {
            double[] zScores = new double[_variablesByName.Count];

            foreach (KalmanFilterVariable variable in _variablesByName.Values)
            {
                zScores[variable.Index] = variable.ZScore;
            }

            return Vector<double>.Build.Dense(zScores);
        }

        public double[] CollectEstimates()
        {
            double[] estimates = new double[_variablesByName.Count];

            foreach (KalmanFilterVariable variable in _variablesByName.Values)
            {
                estimates[variable.Index] = variable.EstimatedValue;
            }

            return estimates;
        }

        public int[] CollectMeasuredIndices()
        {
            return [.. _measured.Select(variable => variable.Index)];
        }

        private void ClearStep()
        {
            _measured.Clear();

            foreach (KalmanFilterVariable variable in _variablesByName.Values)
            {
                variable.ClearStep();
            }
        }
    }
}
