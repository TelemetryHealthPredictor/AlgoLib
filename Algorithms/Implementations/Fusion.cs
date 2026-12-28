using AlgoLib.Algorithms.Abstractions;
using AlgoLib.Data;
using AlgoLib.Data.Result_Objects;
using AlgoLib.Utilities;
using ThpUtils.Enums;

namespace AlgoLib.Algorithms.Implementations
{
    public class Fusion : IFusion
    {
        private const double MaxScore = 100.0;
        private const double MinScore = 1.0;

        private bool _isInitialized;
        private OrderedThresholds _cusumThresholds = null!;
        private OrderedThresholds _d2Thresholds = null!;
        private double[] _thresholdScores = [];
        private double _d2Weight;
        private double _tDecay;
        private (HealthState State, double Entry, double Exit)[] _stateThresholds = [];

        private double _decayedHealthScore = MaxScore;
        private HealthState _state = HealthState.Normal;
        private ScoreLosses? _lastScoreLosses;

        public ScoreLosses LastScoreLosses =>
            _lastScoreLosses ?? throw new InvalidOperationException($"No frame has been scored since {nameof(Init)}.");

        public void Init
        (
            double[] cusumThresholds,
            double[] d2Thresholds,
            double[] thresholdScores,
            double d2Weight,
            double tDecay,
            HealthStateThresholds stateThresholds
        )
        {
            if (cusumThresholds.Length != d2Thresholds.Length)
                throw new ArgumentException(
                    $"{nameof(cusumThresholds)} ({cusumThresholds.Length}) and {nameof(d2Thresholds)} ({d2Thresholds.Length}) must be the same length.");

            EnsureValid(thresholdScores, d2Thresholds.Length);
            EnsureValid(stateThresholds);

            _cusumThresholds = new OrderedThresholds(cusumThresholds);
            _d2Thresholds = new OrderedThresholds(d2Thresholds);
            _thresholdScores = [.. thresholdScores];
            _d2Weight = d2Weight;
            _tDecay = tDecay;
            _stateThresholds =
            [
                (HealthState.Critical, stateThresholds.CriticalEntry, stateThresholds.CriticalExit),
                (HealthState.Alert, stateThresholds.AlertEntry, stateThresholds.AlertExit),
                (HealthState.Watch, stateThresholds.WatchEntry, stateThresholds.WatchExit)
            ];

            _decayedHealthScore = MaxScore;
            _state = HealthState.Normal;
            _lastScoreLosses = null;

            _isInitialized = true;
        }

        public AlgorithmResult FusionDelegate(Tuple<MahalanobisResult, CusumResult> combinedResult)
        {
            if (!_isInitialized)
                throw new InvalidOperationException($"{nameof(Init)} must be called first.");

            MahalanobisResult mahalanobis = combinedResult.Item1;
            CusumResult cusum = combinedResult.Item2;

            if (mahalanobis.TimestampMs != cusum.TimestampMs)
                throw new InvalidOperationException(
                    $"The Mahalanobis result ({mahalanobis.TimestampMs} ms) and the CUSUM result ({cusum.TimestampMs} ms) are from different frames.");

            double standardizedMahalanobis = Standardize(_d2Thresholds, mahalanobis.DistanceSquared);
            double standardizedCusum = Standardize(_cusumThresholds, cusum.CusumRaw);

            double preDecayScore = _d2Weight * standardizedMahalanobis + (1 - _d2Weight) * standardizedCusum;

            _lastScoreLosses = new ScoreLosses()
            {
                D2 = _d2Weight * (MaxScore - standardizedMahalanobis),
                CusumRaw = (1 - _d2Weight) * (MaxScore - standardizedCusum)
            };

            HealthState oldState = _state;

            UpdateHealthScore(preDecayScore, mahalanobis.DeltaT);
            UpdateState();

            return new AlgorithmResult()
            {
                TimestampMs = mahalanobis.TimestampMs,
                HealthScore = (int)Math.Round(_decayedHealthScore),
                State = _state,
                StateChange = _state == oldState ? null : CreateStateChange(oldState, mahalanobis, cusum)
            };
        }

        private static void EnsureValid(double[] thresholdScores, int thresholdCount)
        {
            if (thresholdScores.Length != thresholdCount || thresholdCount < 2)
                throw new ArgumentException(
                    $"Expected one score per threshold ({thresholdCount}, at least 2), got {thresholdScores.Length}.", nameof(thresholdScores));

            bool doScoresDecrease = thresholdScores.Zip(thresholdScores.Skip(1)).All(pair => pair.First > pair.Second);

            if (!(doScoresDecrease && thresholdScores[0] == MaxScore && thresholdScores[^1] >= MinScore))
                throw new ArgumentException(
                    $"The scores must start at {MaxScore}, decrease at every threshold and end at {MinScore} or above, " +
                    $"but they are {string.Join(", ", thresholdScores)}.", nameof(thresholdScores));
        }

        private static void EnsureValid(HealthStateThresholds thresholds)
        {
            bool doEntriesDecrease = thresholds.WatchEntry > thresholds.AlertEntry
                                  && thresholds.AlertEntry > thresholds.CriticalEntry;

            if (!doEntriesDecrease)
                throw new ArgumentException("The entry values must decrease from Watch to Alert to Critical.", nameof(thresholds));

            bool areExitsAboveEntries = thresholds.WatchExit > thresholds.WatchEntry
                                     && thresholds.AlertExit > thresholds.AlertEntry
                                     && thresholds.CriticalExit > thresholds.CriticalEntry;

            if (!areExitsAboveEntries)
                throw new ArgumentException("Each state's exit value must be above its entry value.", nameof(thresholds));
        }

        private double Standardize(OrderedThresholds thresholds, double value)
        {
            double position = thresholds.GetPosition(value);

            int lower = Math.Min((int)position, _thresholdScores.Length - 2);

            double lowerScore = _thresholdScores[lower];
            double upperScore = _thresholdScores[lower + 1];

            return lowerScore + (position - lower) * (upperScore - lowerScore);
        }

        private void UpdateHealthScore(double preDecayScore, double deltaT)
        {
            double score = preDecayScore;

            if (_tDecay > 0)
            {
                double dt = Math.Max(0, deltaT);
                double recovering = MaxScore - (MaxScore - _decayedHealthScore) * Math.Exp(-dt / _tDecay);
                score = Math.Min(preDecayScore, recovering);
            }

            _decayedHealthScore = score;
        }

        private void UpdateState()
        {
            foreach ((HealthState state, double entry, double exit) in _stateThresholds)
            {
                bool isEntered = _decayedHealthScore < entry;

                bool isHeld = state <= _state && _decayedHealthScore <= exit;

                if (isEntered || isHeld)
                {
                    _state = state;
                    return;
                }
            }

            _state = HealthState.Normal;
        }

        private StateChange CreateStateChange(HealthState oldState, MahalanobisResult mahalanobis, CusumResult cusum)
        {
            bool gotWorse = _state > oldState;

            return new StateChange()
            {
                OldState = oldState,
                NewState = _state,
                SlowDriftParameters = gotWorse ? [.. cusum.AnomalousParameterNames] : null,
                SuspiciousParameters = gotWorse ? [.. mahalanobis.OutlierParameters.Keys] : null
            };
        }
    }
}