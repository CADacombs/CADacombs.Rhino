using System;
using Rhino;

namespace CADacombs.Core.Curves
{
    public static class ConvertToArcOptions
    {
        private static double? _tanTol;
        private static double? _minNewCrvLen;
        private static double? _minArcBulge;

        private static double GetDocAbsTol() =>
            RhinoDoc.ActiveDoc != null && RhinoDoc.ActiveDoc.ModelAbsoluteTolerance > 0.0
                ? RhinoDoc.ActiveDoc.ModelAbsoluteTolerance
                : 1e-3;

        public static bool TolByRatio { get; set; } = false;
        public static double TolRatio { get; set; } = 1000.0;
        public static double DevTol { get; set; } = 1e-6;

        public static double TanTol
        {
            get => _tanTol ?? (RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelAngleToleranceDegrees : 1.0);
            set => _tanTol = value;
        }

        public static double MinNewCrvLen
        {
            get => _minNewCrvLen ?? Math.Round(100.0 * GetDocAbsTol(), 12);
            set => _minNewCrvLen = value;
        }

        public static double MinArcBulge
        {
            get => _minArcBulge ?? Math.Round(10.0 * GetDocAbsTol(), 12);
            set => _minArcBulge = value;
        }

        public static bool PolycurveModeSegments { get; set; } = true;
        public static bool DeleteInput { get; set; } = true;

        // Backward-compatible alias for any callers referencing Replace
        public static bool Replace
        {
            get => DeleteInput;
            set => DeleteInput = value;
        }

        public static bool Echo { get; set; } = true;
    }
}
