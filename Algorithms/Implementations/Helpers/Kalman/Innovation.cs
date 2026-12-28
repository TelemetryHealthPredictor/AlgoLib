namespace AlgoLib.Algorithms.Implementations.Helpers.Kalman
{
    public readonly record struct Innovation(double Value, double PredictedVariance, double MeasurementNoise)
    {
        public double Variance => PredictedVariance + MeasurementNoise;

        public double Gain => PredictedVariance / Variance;

        public double ZScore => Variance > 0 ? Value / Math.Sqrt(Variance) : 0.0;
    }
}
