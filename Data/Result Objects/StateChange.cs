using ThpUtils.Enums;

namespace AlgoLib.Data.Result_Objects
{
    /// <summary>
    /// A change from one health state to another.
    /// The parameter names are those found in the frame where the state changed.
    /// </summary>
    public class StateChange
    {
        public required HealthState OldState { get; init; }
        public required HealthState NewState { get; init; }

        /// <summary>Names of the parameters with slow drift (CUSUM). Null if the state improved.</summary>
        public required string[]? SlowDriftParameters { get; init; }

        /// <summary>Names of the parameters with suspicious values (Mahalanobis). Null if the state improved.</summary>
        public required string[]? SuspiciousParameters { get; init; }
    }
}
