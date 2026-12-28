using System;
using System.Collections.Generic;
using System.Text;
using AlgoLib.Data;
using AlgoLib.Data.Result_Objects;

namespace AlgoLib.Algorithms.Abstractions
{
    public interface IFusion
    {
        public void Init
        (
            double[] cusumThresholds,
            double[] d2Thresholds,
            double[] thresholdScores,
            double d2Weight,
            double tDecay,
            HealthStateThresholds stateThresholds
        );

        public AlgorithmResult FusionDelegate(Tuple<MahalanobisResult, CusumResult> combinedResult);

        public ScoreLosses LastScoreLosses { get; }
    }
}
