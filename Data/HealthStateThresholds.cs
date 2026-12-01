namespace AlgoLib.Data
{
    public class HealthStateThresholds
    {
        public required double WatchEntry { get; init; }
        public required double WatchExit { get; init; }

        public required double AlertEntry { get; init; }
        public required double AlertExit { get; init; }

        public required double CriticalEntry { get; init; }
        public required double CriticalExit { get; init; }
    }
}
