using System;
using System.Collections.Generic;
using System.Text;

namespace AlgoLib.Utilities
{
    public class OrderedThresholds
    {
        private readonly double[] _distinctThresholds;
        private readonly double[] _lowestIndexPerThreshold;
        private readonly double[] _highestIndexPerThreshold;

        public int LastIndex { get; }

        public OrderedThresholds(double[] thresholds)
        {
            LastIndex = thresholds.Length - 1;

            List<double> distinctThresholds = [];
            List<double> lowestIndices = [];
            List<double> highestIndices = [];

            for (int thresholdIndex = 0; thresholdIndex < thresholds.Length; thresholdIndex++)
            {
                if (distinctThresholds.Count > 0 && thresholds[thresholdIndex] == distinctThresholds[^1])
                {
                    highestIndices[^1] = thresholdIndex;
                }
                else
                {
                    distinctThresholds.Add(thresholds[thresholdIndex]);
                    lowestIndices.Add(thresholdIndex);
                    highestIndices.Add(thresholdIndex);
                }
            }

            _distinctThresholds = distinctThresholds.ToArray();
            _lowestIndexPerThreshold = lowestIndices.ToArray();
            _highestIndexPerThreshold = highestIndices.ToArray();
        }

        public double GetPosition(double value)
        {
            int lastDistinctIndex = _distinctThresholds.Length - 1;

            if (value <= _distinctThresholds[0])
            {
                return _lowestIndexPerThreshold[0];
            }

            if (value >= _distinctThresholds[lastDistinctIndex])
            {
                return _highestIndexPerThreshold[lastDistinctIndex];
            }

            int segmentIndex = 0;
            while (_distinctThresholds[segmentIndex + 1] <= value)
            {
                segmentIndex++;
            }

            if (value == _distinctThresholds[segmentIndex])
            {
                return _lowestIndexPerThreshold[segmentIndex];
            }

            double fractionAlongSegment = (value - _distinctThresholds[segmentIndex])
                                        / (_distinctThresholds[segmentIndex + 1] - _distinctThresholds[segmentIndex]);

            return _highestIndexPerThreshold[segmentIndex]
                 + fractionAlongSegment * (_lowestIndexPerThreshold[segmentIndex + 1] - _highestIndexPerThreshold[segmentIndex]);
        }
    }
}
