using System;
using System.Collections.Generic;
using System.Text;
using AlgoLib.Data.Result_Objects;

namespace AlgoLib.Algorithms.Abstractions
{
    public interface ICusum
    {
        public void Init(double[] slacks, double[] thresholds);

        public double[] RecalculateCusums(KalmanFilterResult kalmanResult);

        public void ComputeAnomalies();

        public double ComputeCusumRaw();

        public CusumResult GetStepResult();
    }
}
