using System;
using System.Collections.Generic;
using System.Text;

namespace AlgoLib.Data.Result_Objects
{
    public class MahalanobisResult
    {
        public required double DistanceSquared { get; init; }
        public required Dictionary<string, double> OutlierParameters { get; init; }
        public required double DeltaT { get; init; }

        /// <summary>Timestamp of the frame, copied from the Kalman result (ms).</summary>
        public required ulong TimestampMs { get; init; }
    }
}
