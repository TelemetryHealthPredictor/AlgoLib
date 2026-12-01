namespace AlgoLib.Data.Result_Objects
{
    /// <summary>
    /// How many points each signal took off the health score in one frame, before decay.
    /// The two add up to 100 minus the score before decay.
    /// </summary>
    public class ScoreLosses
    {
        /// <summary>D2Weight × (100 − d² score).</summary>
        public required double D2 { get; init; }

        /// <summary>(1 − D2Weight) × (100 − cusumRaw score).</summary>
        public required double CusumRaw { get; init; }
    }
}
