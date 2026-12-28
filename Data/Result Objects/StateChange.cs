using ThpUtils.Enums;

namespace AlgoLib.Data.Result_Objects
{
    public class StateChange
    {
        public required HealthState OldState { get; init; }
        public required HealthState NewState { get; init; }

        public required string[]? SlowDriftParameters { get; init; }

        public required string[]? SuspiciousParameters { get; init; }
    }
}
