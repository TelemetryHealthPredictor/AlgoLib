namespace AlgoLib.Algorithms.Implementations.Helpers.Cusum
{
    /// <summary>The two-sided CUSUM of one parameter.</summary>
    internal sealed class CusumVariable
    {
        private readonly double _slack;       // K
        private readonly double? _threshold;  // h, null if it hasn't been calculated yet

        private double _positiveCusum;
        private double _negativeCusum;

        /// <param name="slack">Slack (K), in units of standard deviations.</param>
        /// <param name="threshold">
        /// Decision threshold (h), in units of standard deviations.
        /// Without one, only <see cref="Update"/> and <see cref="Value"/> can be used.
        /// </param>
        public CusumVariable(double slack, double? threshold)
        {
            _slack = slack;
            _threshold = threshold;
        }

        /// <summary>The larger of the positive and negative CUSUMs.</summary>
        public double Value => Math.Max(_positiveCusum, _negativeCusum);

        /// <summary>Whether the CUSUM is above its threshold.</summary>
        /// <exception cref="InvalidOperationException">There is no threshold.</exception>
        public bool IsAnomalous => ThresholdRatio > 1.0;

        /// <summary>How far the CUSUM is above its threshold, as a fraction of it. 0 if it isn't anomalous.</summary>
        /// <exception cref="InvalidOperationException">There is no threshold.</exception>
        // Not Math.Max(0, ratio - 1): when the CUSUM and the threshold are both 0, the ratio is NaN,
        // and Math.Max would return NaN.
        public double Excess => IsAnomalous ? ThresholdRatio - 1.0 : 0.0;

        private double ThresholdRatio => Value / RequireThreshold();

        public void Update(double zScore)
        {
            _positiveCusum = Math.Max(0.0, _positiveCusum + zScore - _slack);
            _negativeCusum = Math.Max(0.0, _negativeCusum - zScore - _slack);
        }

        private double RequireThreshold()
        {
            return _threshold
                ?? throw new InvalidOperationException("This CUSUM was created without a threshold.");
        }
    }
}
