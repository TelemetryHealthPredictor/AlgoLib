using AlgoLib.Algorithms.Abstractions;
using AlgoLib.Data.Result_Objects;
using MathNet.Numerics.LinearAlgebra;
using ThpUtils.Naming;

namespace AlgoLib.Algorithms.Implementations
{
    public class Mahalanobis : IMahalanobis
    {
        // An exact tie can take the number of suspects above this
        private const int SuspectCountToStopAt = 3;

        private readonly string[] _parameterNames;
        private readonly int _parameterCount;

        // ---- Baseline, set by Init ----
        private bool _isInitialized;
        private double _stepSize;
        private Matrix<double> _correlationMatrixInversed = null!;
        private double _distanceSquaredThreshold;

        // ---- Current step only (null until ComputeD2 is called) ----
        private KalmanFilterResult? _kalmanResult;
        private double _distanceSquared;
        private Dictionary<string, double> _outliers = [];

        public Mahalanobis(NamingData namingData)
        {
            _parameterNames = namingData.ParameterNames;
            _parameterCount = _parameterNames.Length;
        }

        /// <summary>Sets the baseline values and discards the current step's state.</summary>
        /// <param name="stepSize">
        /// How far a z-score is moved towards its mean in each iteration of finding outlier parameters,
        /// as a fraction of the z-score. Must be above 0 and at most 1 to call FindOutlierParameters.
        /// </param>
        /// <param name="covarianceMatrix">Covariance of the parameters' Z-scores.</param>
        /// <param name="distanceSquaredThreshold">A set of Z-scores is anomalous if MD^2 crosses this threshold.</param>
        public void Init(double stepSize, Matrix<double> covarianceMatrix, double distanceSquaredThreshold)
        {
            _stepSize = stepSize;
            _correlationMatrixInversed = CovarianceToCorrelationInversed(covarianceMatrix);
            _distanceSquaredThreshold = distanceSquaredThreshold;

            _kalmanResult = null;
            _distanceSquared = 0.0;
            _outliers = [];

            _isInitialized = true;
        }

        public double ComputeD2(KalmanFilterResult kalmanResult)
        {
            EnsureInitialized();

            _kalmanResult = kalmanResult;
            _outliers = [];
            _distanceSquared = GetDistanceSquared(kalmanResult.ParameterZScores);

            if (_distanceSquared < 0.0)
                LogNegativeDistanceSquared(kalmanResult.ParameterZScores);

            return _distanceSquared;
        }

        public bool IsAnomaly()
        {
            EnsureComputed();
            return _distanceSquared > _distanceSquaredThreshold;
        }

        public void FindOutlierParameters()
        {
            KalmanFilterResult kalmanResult = EnsureComputed();
            EnsureValidStepSize();

            if (!IsAnomaly())
                return;

            HashSet<int> suspects = FindSuspects(kalmanResult.ParameterZScores);

            _outliers = suspects.ToDictionary(i => _parameterNames[i], i => kalmanResult.ParameterValues[i]);
        }

        public MahalanobisResult GetResult()
        {
            KalmanFilterResult kalmanResult = EnsureComputed();

            return new MahalanobisResult()
            {
                DistanceSquared = _distanceSquared,
                OutlierParameters = _outliers,
                DeltaT = kalmanResult.DeltaT,
                TimestampMs = kalmanResult.TimestampMs
            };
        }

        private void EnsureInitialized()
        {
            if (!_isInitialized)
                throw new InvalidOperationException($"{nameof(Init)} must be called first.");
        }

        private KalmanFilterResult EnsureComputed()
        {
            EnsureInitialized();

            return _kalmanResult
                ?? throw new InvalidOperationException($"{nameof(ComputeD2)} must be called first.");
        }

        /// <summary>
        /// Checked here rather than in Init, because Init is also used with a step size of 0
        /// when only the distance is needed. With a step size of 0, the search would never end.
        /// </summary>
        private void EnsureValidStepSize()
        {
            if (_stepSize is not (> 0.0 and <= 1.0))
                throw new InvalidOperationException(
                    $"The step size must be above 0 and at most 1 to find outlier parameters, but it is {_stepSize}.");
        }

        /// <summary>
        /// Finds the indices of the parameters that explain an anomalous distance.
        /// Based on the Shapley Cell Detector (Algorithm 1 in https://arxiv.org/abs/2210.10063),
        /// with two early stops: the distance is checked after every shrink,
        /// and the search ends once there are <see cref="SuspectCountToStopAt"/> or more suspects.
        /// </summary>
        private HashSet<int> FindSuspects(Vector<double> zScores)
        {
            Vector<double> adjustedZScores = zScores.Clone();
            Vector<double> contributions = GetShapleyContributions(adjustedZScores);
            HashSet<int> suspects = [];

            // The caller has already checked for an anomaly, so there is always at least one suspect,
            // even if rounding puts the sum of the contributions just below the threshold.
            do
            {
                AddLargestContributors(suspects, contributions);

                if (suspects.Count >= SuspectCountToStopAt)
                    break;

                contributions = ShrinkWhileSuspectsDominate(adjustedZScores, suspects, contributions);
            }
            while (IsAboveThreshold(contributions));

            return suspects;
        }

        /// <summary>Adds every parameter that has the largest contribution (more than one if there's an exact tie).</summary>
        private void AddLargestContributors(HashSet<int> suspects, Vector<double> contributions)
        {
            double largestContribution = contributions.Maximum();

            for (int i = 0; i < _parameterCount; i++)
            {
                if (contributions[i] == largestContribution)
                    suspects.Add(i);
            }
        }

        /// <summary>
        /// Shrinks the suspects' z-scores in <paramref name="adjustedZScores"/> until the suspects
        /// no longer dominate, or the distance is no longer above its threshold.
        /// </summary>
        /// <returns>The contributions after the last shrink.</returns>
        private Vector<double> ShrinkWhileSuspectsDominate
        (
            Vector<double> adjustedZScores,
            HashSet<int> suspects,
            Vector<double> contributions
        )
        {
            while (IsAboveThreshold(contributions) && DoSuspectsDominate(suspects, contributions))
            {
                ShrinkSuspects(adjustedZScores, suspects);
                contributions = GetShapleyContributions(adjustedZScores);
            }

            return contributions;
        }

        /// <summary>The contributions add up to the squared distance.</summary>
        private bool IsAboveThreshold(Vector<double> contributions)
        {
            return contributions.Sum() > _distanceSquaredThreshold;
        }

        /// <returns>Whether the largest suspect contribution is above every other parameter's contribution.</returns>
        private bool DoSuspectsDominate(HashSet<int> suspects, Vector<double> contributions)
        {
            double largestSuspectContribution = double.NegativeInfinity;
            double largestOtherContribution = double.NegativeInfinity;

            for (int i = 0; i < _parameterCount; i++)
            {
                if (suspects.Contains(i))
                    largestSuspectContribution = Math.Max(largestSuspectContribution, contributions[i]);
                else
                    largestOtherContribution = Math.Max(largestOtherContribution, contributions[i]);
            }

            return largestSuspectContribution > largestOtherContribution;
        }

        /// <summary>Moves each suspect's z-score towards its mean (0) by the step size.</summary>
        private void ShrinkSuspects(Vector<double> adjustedZScores, HashSet<int> suspects)
        {
            foreach (int i in suspects)
                adjustedZScores[i] -= adjustedZScores[i] * _stepSize;
        }

        private double GetDistanceSquared(Vector<double> zScores)
        {
            return zScores.DotProduct(_correlationMatrixInversed * zScores);
        }

        /// <summary>
        /// φ = (x − μ) ∘ Ω(x − μ), with μ = 0 because the inputs are z-scores.
        /// Each entry is that parameter's contribution to the Mahalanobis Distance.
        /// </summary>
        private Vector<double> GetShapleyContributions(Vector<double> zScores)
        {
            return zScores.PointwiseMultiply(_correlationMatrixInversed * zScores);
        }

        private static Matrix<double> CovarianceToCorrelationInversed(Matrix<double> covariance)
        {
            Vector<double> standardDeviations = covariance.Diagonal().Map(Math.Sqrt);
            return Matrix<double>.Build.Dense(covariance.RowCount, covariance.ColumnCount,
                (i, j) => covariance[i, j] / (standardDeviations[i] * standardDeviations[j])).Inverse();
        }


        private void LogNegativeDistanceSquared(Vector<double> zScores)
        {
            Matrix<double> inverseTranspose = _correlationMatrixInversed.Transpose();
            Matrix<double> symmetrized = (_correlationMatrixInversed + inverseTranspose) / 2.0;

            double minEigenvalue = symmetrized.Evd().EigenValues
                .Select((System.Numerics.Complex eigenvalue) => eigenvalue.Real)
                .Min();

            double asymmetry = (_correlationMatrixInversed - inverseTranspose).InfinityNorm();

            Console.WriteLine("=== Negative D2 detected ===");
            Console.WriteLine($"D2 = {_distanceSquared:R}");
            Console.WriteLine($"Min eigenvalue of inverse correlation matrix = {minEigenvalue:R}");
            Console.WriteLine($"Asymmetry of inverse correlation matrix (infinity norm) = {asymmetry:R}");
            Console.WriteLine($"Matrix dimension = {_correlationMatrixInversed.RowCount}, z-score count = {zScores.Count}, parameter name count = {_parameterNames.Length}");
            Console.WriteLine("Z-scores:");

            for (int i = 0; i < zScores.Count; i++)
            {
                string name = i < _parameterNames.Length ? _parameterNames[i] : "<no name>";
                Console.WriteLine($"  [{i}] {name} = {zScores[i]:R}");
            }

            Console.WriteLine("=== End ===");
        }
    }
}