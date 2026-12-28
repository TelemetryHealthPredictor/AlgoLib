using AlgoLib.Algorithms.Abstractions;
using AlgoLib.Data.Result_Objects;
using MathNet.Numerics.LinearAlgebra;
using Microsoft.Extensions.Logging;
using ThpUtils.Naming;

namespace AlgoLib.Algorithms.Implementations
{
    public class Mahalanobis : IMahalanobis
    {
        private const int SuspectCountToStopAt = 3;

        private readonly string[] _parameterNames;
        private readonly int _parameterCount;
        private readonly ILogger<Mahalanobis> _logger;

        private bool _isInitialized;
        private double _stepSize;
        private Matrix<double> _correlationMatrixInversed = null!;
        private double _distanceSquaredThreshold;

        private KalmanFilterResult? _kalmanResult;
        private double _distanceSquared;
        private Dictionary<string, double> _outliers = [];

        public Mahalanobis(NamingData namingData, ILogger<Mahalanobis> logger)
        {
            _parameterNames = namingData.ParameterNames;
            _parameterCount = _parameterNames.Length;
            _logger = logger;
        }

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

        private void EnsureValidStepSize()
        {
            if (_stepSize is not (> 0.0 and <= 1.0))
                throw new InvalidOperationException(
                    $"The step size must be above 0 and at most 1 to find outlier parameters, but it is {_stepSize}.");
        }

        private HashSet<int> FindSuspects(Vector<double> zScores)
        {
            Vector<double> adjustedZScores = zScores.Clone();
            Vector<double> contributions = GetShapleyContributions(adjustedZScores);
            HashSet<int> suspects = [];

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

        private void AddLargestContributors(HashSet<int> suspects, Vector<double> contributions)
        {
            double largestContribution = contributions.Maximum();

            for (int i = 0; i < _parameterCount; i++)
            {
                if (contributions[i] == largestContribution)
                    suspects.Add(i);
            }
        }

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

        private bool IsAboveThreshold(Vector<double> contributions)
        {
            return contributions.Sum() > _distanceSquaredThreshold;
        }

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

        private void ShrinkSuspects(Vector<double> adjustedZScores, HashSet<int> suspects)
        {
            foreach (int i in suspects)
                adjustedZScores[i] -= adjustedZScores[i] * _stepSize;
        }

        private double GetDistanceSquared(Vector<double> zScores)
        {
            return zScores.DotProduct(_correlationMatrixInversed * zScores);
        }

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
            if (!_logger.IsEnabled(LogLevel.Warning))
                return;

            Matrix<double> inverseTranspose = _correlationMatrixInversed.Transpose();
            Matrix<double> symmetrized = (_correlationMatrixInversed + inverseTranspose) / 2.0;

            double minEigenvalue = symmetrized.Evd().EigenValues
                .Select((System.Numerics.Complex eigenvalue) => eigenvalue.Real)
                .Min();

            double asymmetry = (_correlationMatrixInversed - inverseTranspose).InfinityNorm();

            string namedZScores = string.Join(", ", zScores.Select((zScore, i) =>
                $"{(i < _parameterNames.Length ? _parameterNames[i] : "<no name>")} = {zScore:R}"));

            _logger.LogWarning(
                "The squared Mahalanobis distance is negative: {DistanceSquared}. " +
                "Inverse correlation matrix: dimension {MatrixDimension}, min eigenvalue {MinEigenvalue}, asymmetry (infinity norm) {Asymmetry}. " +
                "{ZScoreCount} z-scores, {ParameterNameCount} parameter names. Z-scores: {ZScores}",
                _distanceSquared, _correlationMatrixInversed.RowCount, minEigenvalue, asymmetry,
                zScores.Count, _parameterNames.Length, namedZScores);
        }
    }
}