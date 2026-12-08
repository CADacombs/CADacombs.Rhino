using Rhino;

namespace CADacombs.Core.Curves
{
    public static class ConvertToLineOptions
    {
        private static double? _minNewCrvLen;

        public static bool TolByRatio { get; set; } = false;
        public static double TolRatio { get; set; } = 100.0;
        public static double DevTol { get; set; } = 1e-6;

        public static double MinNewCrvLen
        {
            get => _minNewCrvLen ?? (100.0 * (RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelAbsoluteTolerance : 1e-3));
            set => _minNewCrvLen = value;
        }

        public static bool PolycurveModeSegments { get; set; } = true;
        public static bool ProcessArcs { get; set; } = false;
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
