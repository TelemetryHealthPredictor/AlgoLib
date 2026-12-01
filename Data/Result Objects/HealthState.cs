namespace AlgoLib.Data.Result_Objects
{
    /// <summary>Ordered from least to most severe, so states can be compared with &lt; and &gt;.</summary>
    public enum HealthState
    {
        Normal = 0,
        Watch = 1,
        Alert = 2,
        Critical = 3
    }
}
