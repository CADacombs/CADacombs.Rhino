using System;
using System.Collections.Generic;
using System.Linq;
using Eto.Drawing;
using Rhino;

namespace CADacombs.Core.Curves
{
    public static class SimplifyCrvOptions
    {
        public static Point? WindowLocation { get; set; } = null;

        public static double DistanceTolerance { get; set; } = -1.0;
        public static double MinKinkAngle { get; set; } = -1.0;
        public static double LineDistanceTolerance { get; set; } = -1.0;
        public static double ArcBulgeTolerance { get; set; } = -1.0;
        public static double MinSegmentLength { get; set; } = -1.0;

        // 0 = Simpler curve types, 1 = Joint continuity
        public static int PriorityMode { get; set; } = 0;

        // Bezier target degrees: 2 through 7
        public static List<int> TargetDegrees { get; set; } = new List<int> { 2, 3, 5 };

        // Uniform multi-span target degrees: 3 through 5
        public static List<int> UniformTargetDegrees { get; set; } = new List<int> { 3, 5 };

        public static bool ConvertLines { get; set; } = true;
        public static bool ConvertArcs { get; set; } = true;
        public static bool ConvertBeziers { get; set; } = true;
        public static bool MakeUniform { get; set; } = true;

        // 0 = Do not split, 1 = Split at geometric kinks, 2 = Split at kinks and curvature breaks
        public static int KnotSplitMode { get; set; } = 2;

        public static bool SmoothJoints { get; set; } = true;
        // 0 = G1 only, 1 = G2 w/ G1 fallback, 2 = G2 only
        public static int SmoothJointsMode { get; set; } = 1;

        // 0.2.12-alpha Joint Smoothing Sub-Options
        // 0 = Lock, 1 = Keep as line / Keep as arc, 2 = Convert to NURBS
        public static int SmoothLineMode { get; set; } = 1;
        public static int SmoothArcMode { get; set; } = 1;

        // 0 = Lock, 1 = Extend/Trim, 2 = Deform
        public static int SmoothNurbsMode { get; set; } = 2;

        // 0 = Deg, 1 = Span ct, 2 = None
        public static int SmoothIncrAsNeeded { get; set; } = 0;

        // 0 = None, 1 = Position, 2 = Tangency, 3 = Curvature
        public static int SmoothPreserveOpenEnds { get; set; } = 2;

        public static bool SmoothPreventExtraInflections { get; set; } = true;
        public static bool SmoothPreserveInternalContinuity { get; set; } = true;
        public static int SmoothMaxInternalContinuity { get; set; } = 2;

        public static bool MergePolylines { get; set; } = true;
        public static bool DeleteInput { get; set; } = true;

        public static int PreviewThickness { get; set; } = 5;
        public static int AutoPreviewTimeout { get; set; } = 3;

        private static double GetDocAbsTol() =>
            RhinoDoc.ActiveDoc != null && RhinoDoc.ActiveDoc.ModelAbsoluteTolerance > 0.0
                ? RhinoDoc.ActiveDoc.ModelAbsoluteTolerance
                : 1e-3;

        public static double GetDefaultLineTol()
            => Math.Round(0.001 * GetDocAbsTol(), 12);

        public static double GetDefaultArcBulgeTol()
            => Math.Round(10.0 * GetDocAbsTol(), 12);

        public static double GetDefaultDistTol()
            => Math.Round(0.1 * GetDocAbsTol(), 12);

        public static double GetDefaultMinSegLength()
            => Math.Round(100.0 * GetDocAbsTol(), 12);

        private static List<int> ParseDegreeList(string csv, int minDeg, int maxDeg, List<int> fallback)
        {
            if (csv == null) return new List<int>(fallback);
            var parsed = new List<int>();
            foreach (string part in csv.Split(new[] { ',', ' ', ';' }, StringSplitOptions.RemoveEmptyEntries))
            {
                if (int.TryParse(part, out int d) && d >= minDeg && d <= maxDeg && !parsed.Contains(d))
                    parsed.Add(d);
            }
            parsed.Sort();
            return parsed;
        }

        public static void Load(Rhino.PersistentSettings settings)
        {
            DistanceTolerance = settings.GetDouble("SimpCrv_DistTol", DistanceTolerance);
            MinKinkAngle = settings.GetDouble("SimpCrv_AngleTol", MinKinkAngle);
            LineDistanceTolerance = settings.GetDouble("SimpCrv_LineDistTol", LineDistanceTolerance);
            ArcBulgeTolerance = settings.GetDouble("SimpCrv_ArcBulgeTol", ArcBulgeTolerance);
            MinSegmentLength = settings.GetDouble("SimpCrv_MinSegLen", MinSegmentLength);

            PriorityMode = Math.Max(0, Math.Min(1, settings.GetInteger("SimpCrv_PriorityMode", PriorityMode)));

            string bezCsv = settings.GetString("SimpCrv_TargetDegrees", string.Join(",", TargetDegrees));
            TargetDegrees = ParseDegreeList(bezCsv, 2, 7, new List<int> { 2, 3, 5 });

            string uniCsv = settings.GetString("SimpCrv_UniformTargetDegrees", string.Join(",", UniformTargetDegrees));
            UniformTargetDegrees = ParseDegreeList(uniCsv, 3, 5, new List<int> { 3, 5 });

            ConvertLines = settings.GetBool("SimpCrv_ConvertLines", ConvertLines);
            ConvertArcs = settings.GetBool("SimpCrv_ConvertArcs", ConvertArcs);
            ConvertBeziers = settings.GetBool("SimpCrv_ConvertBeziers", ConvertBeziers);
            MakeUniform = settings.GetBool("SimpCrv_MakeUniform", MakeUniform);

            KnotSplitMode = Math.Max(0, Math.Min(2, settings.GetInteger("SimpCrv_KnotSplitMode", KnotSplitMode)));

            SmoothJoints = settings.GetBool("SimpCrv_SmoothJoints", SmoothJoints);
            SmoothJointsMode = Math.Max(0, Math.Min(2, settings.GetInteger("SimpCrv_SmoothJointsMode", SmoothJointsMode)));

            SmoothLineMode = Math.Max(0, Math.Min(2, settings.GetInteger("SimpCrv_SmoothLineMode", SmoothLineMode)));
            SmoothArcMode = Math.Max(0, Math.Min(2, settings.GetInteger("SimpCrv_SmoothArcMode", SmoothArcMode)));
            SmoothNurbsMode = Math.Max(0, Math.Min(2, settings.GetInteger("SimpCrv_SmoothNurbsMode", SmoothNurbsMode)));
            SmoothIncrAsNeeded = Math.Max(0, Math.Min(2, settings.GetInteger("SimpCrv_SmoothIncrAsNeeded", SmoothIncrAsNeeded)));
            SmoothPreserveOpenEnds = Math.Max(0, Math.Min(3, settings.GetInteger("SimpCrv_SmoothPreserveOpenEnds", SmoothPreserveOpenEnds)));
            SmoothPreventExtraInflections = settings.GetBool("SimpCrv_SmoothPreventExtraInflections", SmoothPreventExtraInflections);
            SmoothPreserveInternalContinuity = settings.GetBool("SimpCrv_SmoothPreserveInternalContinuity", SmoothPreserveInternalContinuity);
            SmoothMaxInternalContinuity = settings.GetInteger("SimpCrv_SmoothMaxInternalContinuity", SmoothMaxInternalContinuity) == 3 ? 3 : 2;

            MergePolylines = settings.GetBool("SimpCrv_MergePolylines", MergePolylines);
            DeleteInput = settings.GetBool("SimpCrv_DeleteInput", DeleteInput);

            PreviewThickness = Math.Max(1, Math.Min(100, settings.GetInteger("SimpCrv_PreviewThickness", PreviewThickness)));
            AutoPreviewTimeout = Math.Max(1, Math.Min(60, settings.GetInteger("SimpCrv_AutoPreviewTimeout", AutoPreviewTimeout)));

            int x = settings.GetInteger("SimpCrv_WindowX", -1);
            int y = settings.GetInteger("SimpCrv_WindowY", -1);
            if (x != -1 && y != -1) WindowLocation = new Point(x, y);
        }

        public static void Save(Rhino.PersistentSettings settings)
        {
            settings.SetDouble("SimpCrv_DistTol", DistanceTolerance);
            settings.SetDouble("SimpCrv_AngleTol", MinKinkAngle);
            settings.SetDouble("SimpCrv_LineDistTol", LineDistanceTolerance);
            settings.SetDouble("SimpCrv_ArcBulgeTol", ArcBulgeTolerance);
            settings.SetDouble("SimpCrv_MinSegLen", MinSegmentLength);

            settings.SetInteger("SimpCrv_PriorityMode", PriorityMode);

            settings.SetString("SimpCrv_TargetDegrees", string.Join(",", TargetDegrees.Where(d => d >= 2 && d <= 7).Distinct().OrderBy(d => d)));
            settings.SetString("SimpCrv_UniformTargetDegrees", string.Join(",", UniformTargetDegrees.Where(d => d >= 3 && d <= 5).Distinct().OrderBy(d => d)));

            settings.SetBool("SimpCrv_ConvertLines", ConvertLines);
            settings.SetBool("SimpCrv_ConvertArcs", ConvertArcs);
            settings.SetBool("SimpCrv_ConvertBeziers", ConvertBeziers);
            settings.SetBool("SimpCrv_MakeUniform", MakeUniform);

            settings.SetInteger("SimpCrv_KnotSplitMode", KnotSplitMode);

            settings.SetBool("SimpCrv_SmoothJoints", SmoothJoints);
            settings.SetInteger("SimpCrv_SmoothJointsMode", SmoothJointsMode);

            settings.SetInteger("SimpCrv_SmoothLineMode", SmoothLineMode);
            settings.SetInteger("SimpCrv_SmoothArcMode", SmoothArcMode);
            settings.SetInteger("SimpCrv_SmoothNurbsMode", SmoothNurbsMode);
            settings.SetInteger("SimpCrv_SmoothIncrAsNeeded", SmoothIncrAsNeeded);
            settings.SetInteger("SimpCrv_SmoothPreserveOpenEnds", SmoothPreserveOpenEnds);
            settings.SetBool("SimpCrv_SmoothPreventExtraInflections", SmoothPreventExtraInflections);
            settings.SetBool("SimpCrv_SmoothPreserveInternalContinuity", SmoothPreserveInternalContinuity);
            settings.SetInteger("SimpCrv_SmoothMaxInternalContinuity", SmoothMaxInternalContinuity);

            settings.SetBool("SimpCrv_MergePolylines", MergePolylines);
            settings.SetBool("SimpCrv_DeleteInput", DeleteInput);

            settings.SetInteger("SimpCrv_PreviewThickness", PreviewThickness);
            settings.SetInteger("SimpCrv_AutoPreviewTimeout", AutoPreviewTimeout);

            if (WindowLocation.HasValue)
            {
                settings.SetInteger("SimpCrv_WindowX", WindowLocation.Value.X);
                settings.SetInteger("SimpCrv_WindowY", WindowLocation.Value.Y);
            }
        }
    }
}