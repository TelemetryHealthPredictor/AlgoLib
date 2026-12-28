namespace AlgoLib.Algorithms.Implementations.Helpers.Kalman
{
    public sealed class StateEstimate
    {
        private const double FullTurn = 360.0;

        private readonly bool _isWrapAround;

        private double _variance;
        private ulong _timestampMs;

        public StateEstimate(double value, double variance, ulong timestampMs, bool isWrapAround)
        {
            Value = value;
            _variance = variance;
            _timestampMs = timestampMs;
            _isWrapAround = isWrapAround;
        }

        public double Value { get; private set; }

        public double Predict(ulong timestampMs, double qc)
        {
            if (timestampMs <= _timestampMs)
                return 0.0;

            double deltaT = (timestampMs - _timestampMs) / 1000.0;

            _variance += qc * deltaT;
            _timestampMs = timestampMs;

            return deltaT;
        }

        public Innovation ComputeInnovation(double reading, double measurementNoise)
        {
            return new Innovation(Wrap(reading - Value), _variance, measurementNoise);
        }

        public void Update(Innovation innovation)
        {
            double k = innovation.Gain;
            double oneMinusK = 1.0 - k;

            Value = Wrap(Value + k * innovation.Value);

            _variance = oneMinusK * innovation.PredictedVariance * oneMinusK
                + k * innovation.MeasurementNoise * k;
        }

        private double Wrap(double value)
        {
            return _isWrapAround ? value - FullTurn * Math.Round(value / FullTurn) : value;
        }
    }
}
