using System;
using System.Collections.Generic;
using System.Text;
using ThpUtils.Enums;

namespace AlgoLib.Data.Result_Objects
{
    public class AlgorithmResult
    {
        /// <summary>Timestamp of the frame this score belongs to (ms).</summary>
        public required ulong TimestampMs { get; init; }

        public required int HealthScore { get; init; }
        public required HealthState State { get; init; }

        public required StateChange? StateChange { get; init; }
    }
}
