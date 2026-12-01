namespace AlgoLib.Algorithms.Implementations.Helpers.Kalman
{
    internal sealed class ProcessNoise
    {
        private const double MinShareOfStartingQc = 0.1;
        private const double MaxShareOfStartingQc = 10.0;
        private const double AbsoluteMinQc = 1e-9;

        private readonly double _minQc;
        private readonly double _maxQc;
        private readonly double _forgettingFactor;

        public ProcessNoise(double startingQc, double forgettingFactor)
        {
            Qc = startingQc;
            _minQc = Math.Max(MinShareOfStartingQc * startingQc, AbsoluteMinQc);

            // With a tiny starting Qc, the maximum could be below AbsoluteMinQc, and Math.Clamp would throw
            _maxQc = Math.Max(MaxShareOfStartingQc * startingQc, _minQc);
            _forgettingFactor = forgettingFactor;
        }

        public double Qc { get; private set; }

        public void Adapt(Innovation innovation, double deltaT)
        {
            if (deltaT <= 0.0)
                return;

            double d = 1.0 - Math.Pow(_forgettingFactor, deltaT);
            double k = innovation.Gain;

            double correction = k * k * (innovation.Value * innovation.Value - innovation.Variance) / deltaT;

            Qc = Math.Clamp(Qc + d * correction, _minQc, _maxQc);
        }
    }
}
