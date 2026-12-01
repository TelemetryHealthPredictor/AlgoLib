using System;
using System.Collections.Generic;
using System.Text;
using AlgoLib.Data;
using AlgoLib.Data.Result_Objects;

namespace AlgoLib.Algorithms.Abstractions
{
    public interface IFusion
    {
        /// <param name="anchorScores">
        /// The health score of each ladder anchor, in the same order as the ladders. Both ladders use it.
        /// </param>
        public void Init
        (
            double[] cusumThresholds,
            double[] d2Thresholds,
            double[] anchorScores,
            double d2Weight,
            double tDecay,
            HealthStateThresholds stateThresholds
        );

        /// <exception cref="InvalidOperationException">The Mahalanobis and CUSUM results are from different frames.</exception>
        public AlgorithmResult FusionDelegate(Tuple<MahalanobisResult, CusumResult> combinedResult);

        /// <summary>
        /// Score losses of the latest frame passed to <see cref="FusionDelegate"/>. Not part of
        /// AlgorithmResult; read it right after FusionDelegate, before the next frame.
        /// </summary>
        /// <exception cref="InvalidOperationException">No frame has been scored since Init.</exception>
        public ScoreLosses LastScoreLosses { get; }
    }
}
