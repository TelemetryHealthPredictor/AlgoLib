using ParameterDataLib;

namespace AlgoLib.Algorithms.Implementations.Helpers.Kalman
{
    internal sealed class KalmanFilterVariable
    {
        private readonly double _measurementNoise;
        private readonly ProcessNoise _processNoise;
        private readonly bool _isWrapAround;

        private StateEstimate? _estimate;
        private VariableStep? _step;

        public KalmanFilterVariable
        (
            int index,
            double startingQc,
            double measurementNoise,
            double forgettingFactor,
            bool isWrapAround
        )
        {
            Index = index;
            _measurementNoise = measurementNoise;
            _processNoise = new ProcessNoise(startingQc, forgettingFactor);
            _isWrapAround = isWrapAround;
        }

        public int Index { get; }

        public bool HasEstimate => _estimate is not null;

        public double EstimatedValue => Estimate.Value;

        public double ZScore { get; private set; }

        private StateEstimate Estimate => _estimate
            ?? throw new InvalidOperationException("This variable hasn't been measured yet.");

        private VariableStep Step => _step
            ?? throw new InvalidOperationException("This variable has no measurement in the current step.");

        public void SetMeasurement(ParameterData measurement)
        {
            if (_step is not null)
            {
                throw new ArgumentException(
                    $"Parameter '{measurement.Name}' appears more than once in one batch.", nameof(measurement));
            }

            _step = new VariableStep(measurement);
            _estimate ??= new StateEstimate(
                measurement.Value, _measurementNoise, measurement.TimestampMS, _isWrapAround);
        }

        public void Predict()
        {
            VariableStep step = Step;
            _step = step with { DeltaT = Estimate.Predict(step.Measurement.TimestampMS, _processNoise.Qc) };
        }

        public void ComputeInnovation()
        {
            VariableStep step = Step;
            _step = step with { Innovation = Estimate.ComputeInnovation(step.Measurement.Value, _measurementNoise) };
        }

        public void Update() => Estimate.Update(Step.Innovation);

        public void ComputeZScore() => ZScore = Step.Innovation.ZScore;

        public void AdaptProcessNoise()
        {
            VariableStep step = Step;
            _processNoise.Adapt(step.Innovation, step.DeltaT);
        }

        public void ClearStep() => _step = null;
    }
}
