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
        private AnchorLadder _cusumLadder = null!;
        private AnchorLadder _d2Ladder = null!;
        private double[] _anchorScores = []; // one per ladder anchor
        private double _d2Weight;
        private double _tDecay;
        private (HealthState State, double Entry, double Exit)[] _stateThresholds = []; // most severe first

        private double _decayedHealthScore = MaxScore;
        private HealthState _state = HealthState.Normal;
        private ScoreLosses? _lastScoreLosses;

        public ScoreLosses LastScoreLosses =>
            _lastScoreLosses ?? throw new InvalidOperationException($"No frame has been scored since {nameof(Init)}.");

        public void Init
        (
            double[] cusumThresholds,
            double[] d2Thresholds,
            double[] anchorScores,
            double d2Weight,
            double tDecay,
            HealthStateThresholds stateThresholds
        )
        {
            if (cusumThresholds.Length != d2Thresholds.Length)
                throw new ArgumentException(
                    $"{nameof(cusumThresholds)} ({cusumThresholds.Length}) and {nameof(d2Thresholds)} ({d2Thresholds.Length}) must be the same length.");

            EnsureValid(anchorScores, d2Thresholds.Length);
            EnsureValid(stateThresholds);

            _cusumLadder = new AnchorLadder(cusumThresholds);
            _d2Ladder = new AnchorLadder(d2Thresholds);
            _anchorScores = [.. anchorScores];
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

            double standardizedMahalanobis = Standardize(_d2Ladder, mahalanobis.DistanceSquared);
            double standardizedCusum = Standardize(_cusumLadder, cusum.CusumRaw);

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

        private static void EnsureValid(double[] anchorScores, int anchorCount)
        {
            if (anchorScores.Length != anchorCount || anchorCount < 2)
                throw new ArgumentException(
                    $"Expected one score per ladder anchor ({anchorCount}, at least 2), got {anchorScores.Length}.", nameof(anchorScores));

            bool doScoresDecrease = anchorScores.Zip(anchorScores.Skip(1)).All(pair => pair.First > pair.Second);

            // Written so that NaN fails too
            if (!(doScoresDecrease && anchorScores[0] == MaxScore && anchorScores[^1] >= MinScore))
                throw new ArgumentException(
                    $"The scores must start at {MaxScore}, decrease at every anchor and end at {MinScore} or above, " +
                    $"but they are {string.Join(", ", anchorScores)}.", nameof(anchorScores));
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

        /// <summary>
        /// A value at an anchor gets that anchor's score. Between two anchors, the score is the same
        /// share of the way between their scores. For example, at level 1.25, it's a quarter of the way
        /// from the second anchor's score to the third's.
        /// </summary>
        private double Standardize(AnchorLadder ladder, double value)
        {
            double level = ladder.GetLevel(value);

            // The last anchor has no anchor after it, so it uses the last two anchors, all the way to the second
            int lower = Math.Min((int)level, _anchorScores.Length - 2);

            double lowerScore = _anchorScores[lower];
            double upperScore = _anchorScores[lower + 1];

            return lowerScore + (level - lower) * (upperScore - lowerScore);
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