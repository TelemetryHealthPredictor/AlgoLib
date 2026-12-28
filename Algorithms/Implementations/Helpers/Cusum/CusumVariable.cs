namespace AlgoLib.Algorithms.Implementations.Helpers.Cusum
{
    internal sealed class CusumVariable
    {
        private readonly double _slack;
        private readonly double? _threshold;

        private double _positiveCusum;
        private double _negativeCusum;

        public CusumVariable(double slack, double? threshold)
        {
            _slack = slack;
            _threshold = threshold;
        }

        public double Value => Math.Max(_positiveCusum, _negativeCusum);

        public bool IsAnomalous => ThresholdRatio > 1.0;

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
