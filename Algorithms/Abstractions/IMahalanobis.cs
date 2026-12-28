using System;
using System.Collections.Generic;
using System.Text;
using AlgoLib.Data.Result_Objects;
using MathNet.Numerics.LinearAlgebra;

namespace AlgoLib.Algorithms.Abstractions
{
    public interface IMahalanobis
    {
        public void Init(double stepSize, Matrix<double> covarianceMatrix, double distanceSquaredThreshold);

        public double ComputeD2(KalmanFilterResult kalmanResult);

        public bool IsAnomaly();

        public void FindOutlierParameters();

        public MahalanobisResult GetResult();
    }
}
