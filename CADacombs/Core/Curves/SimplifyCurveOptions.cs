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

        public static UnitSystem LastUnitSystem { get; set; } = UnitSystem.Unset;
        public static double LastMetersPerUnit { get; set; } = 0.0;

        public static double DistanceTolerance { get; set; } = -1.0;
        public static double MinKinkAngle { get; set; } = -1.0;
        public static double LineDistanceTolerance { get; set; } = -1.0;
        public static double ArcBulgeTolerance { get; set; } = -1.0;
        public static double MinSegmentLength { get; set; } = -1.0;

        // 0 = Simpler curve types, 1 = Joint continuity
        public static int PriorityMode { get; set; } = 0;
        // Soft-reserve % (5..95) of MaxDistDev for the priority stage when both conversions and smoothing are enabled
        public static int PriorityBudgetPct { get; set; } = 75;

        // Bezier target degrees: 2 through 7 (plus optional MatchInputDegree)
        public static List<int> TargetDegrees { get; set; } = new List<int> { 2, 3, 5 };
        public static bool BezierMatchInputDegree { get; set; } = false;

        // Uniform multi-span target degrees: 3 through 5 (plus IncreaseSpansAsNeeded)
        public static List<int> UniformTargetDegrees { get; set; } = new List<int> { 3, 5 };
        public static bool UniformIncreaseSpans { get; set; } = true;

        public static bool ConvertLines { get; set; } = true;
        public static bool ConvertArcs { get; set; } = true;
        public static bool ConvertBeziers { get; set; } = true;
        public static bool MakeUniform { get; set; } = true;

        // Shared NURBS rationality, arc-shape, & conic preservation controls
        public static bool ConvertToNonrational { get; set; } = true;
        public static bool PreserveArcShapedCurves { get; set; } = true;
        public static bool PreserveOtherRationalConics { get; set; } = true;

        // 0 = Do not split, 1 = Split at geometric kinks, 2 = Split at kinks and curvature breaks
        public static int KnotSplitMode { get; set; } = 2;

        public static bool SmoothJoints { get; set; } = true;
        // 0 = G1 only, 1 = G2 w/ G1 fallback, 2 = G2 only, 3 = G3 w/ G2, G1 fallback, 4 = G3 only
        public static int SmoothJointsMode { get; set; } = 1;

        // 0.2.12-alpha Joint Smoothing Sub-Options
        // 0 = Lock, 1 = Keep as line / Keep as arc, 2 = Convert to NURBS
        public static int SmoothLineMode { get; set; } = 1;
        public static int SmoothArcMode { get; set; } = 1;

        // 0 = Lock, 1 = Extend/Trim, 2 = Deform
        public static int SmoothNurbsMode { get; set; } = 2;

        // 0 = Deg, 1 = Span ct, 2 = None
        public static int SmoothIncrAsNeeded { get; set; } = 0;

        // 0 = None, 1 = Position, 2 = Tangency, 3 = Curvature, 4 = G3
        public static int SmoothPreserveOpenEnds { get; set; } = 2;

        public static bool SmoothPreventExtraInflections { get; set; } = true;
        public static bool SmoothPreserveInternalContinuity { get; set; } = true;
        public static int SmoothMaxInternalContinuity { get; set; } = 2;

        public static bool MergePolylines { get; set; } = true;
        public static bool AbsorbMicroSegments { get; set; } = true;
        public static bool DeleteInput { get; set; } = true;
        public static bool DuplicateAttributes { get; set; } = true;

        public static int PreviewThickness { get; set; } = 5;
        // Solve timeout in seconds (0 = no limit, default 10)
        public static int AutoPreviewTimeout { get; set; } = 10;

        // Viewport diagnostic overlay options (0 = All, 1 = Unmet / fallback, 2 = Off)
        public static int JointPinMode { get; set; } = 0;
        public static bool ShowInternalKnotDots { get; set; } = true;
        public static bool ShowMaxDevCallout { get; set; } = true;
        public static bool ShowControlPolygons { get; set; } = true;

        public static double GetDefaultLineTol(RhinoDoc doc = null)
            => CurveConvertUtils.CleanScaledDouble(0.001 * CurveConvertUtils.GetDocAbsTol(doc));

        public static double GetDefaultArcBulgeTol(RhinoDoc doc = null)
            => CurveConvertUtils.GetDefaultMinArcBulge(doc);

        public static double GetDefaultDistTol(RhinoDoc doc = null)
            => CurveConvertUtils.GetDefaultDevTol(doc);

        public static double GetDefaultMinSegLength(RhinoDoc doc = null)
            => CurveConvertUtils.GetDefaultMinCurveLength(doc);

        /// <summary>
        /// Rescales any initialized sticky distance tolerances when the active document's unit system
        /// changes, and initializes any unset tolerances from the active document.
        /// </summary>
        public static bool EnsureDefaultsAndSyncUnits(RhinoDoc doc = null)
        {
            RhinoDoc active = doc ?? RhinoDoc.ActiveDoc;
            bool rescaled = false;

            double scale = CurveConvertUtils.GetUnitScaleForDocument(
                LastUnitSystem, LastMetersPerUnit, active,
                out UnitSystem curUnits, out double curMpu);

            bool unitChanged = LastUnitSystem != UnitSystem.Unset &&
                               LastUnitSystem != UnitSystem.None &&
                               curUnits != UnitSystem.Unset &&
                               curUnits != UnitSystem.None &&
                               ((LastUnitSystem != curUnits) ||
                                (curUnits == UnitSystem.CustomUnits &&
                                 Math.Abs(LastMetersPerUnit - curMpu) > 1e-12 * Math.Max(1.0, curMpu)));

            if (unitChanged && Math.Abs(scale - 1.0) > 1e-12)
            {
                if (DistanceTolerance > 0.0)
                    DistanceTolerance = CurveConvertUtils.CleanScaledDouble(DistanceTolerance * scale);
                if (LineDistanceTolerance > 0.0)
                    LineDistanceTolerance = CurveConvertUtils.CleanScaledDouble(LineDistanceTolerance * scale);
                if (ArcBulgeTolerance > 0.0)
                    ArcBulgeTolerance = CurveConvertUtils.CleanScaledDouble(ArcBulgeTolerance * scale);
                if (MinSegmentLength > 0.0)
                    MinSegmentLength = CurveConvertUtils.CleanScaledDouble(MinSegmentLength * scale);
                rescaled = true;
            }

            if (DistanceTolerance < 0.0)
                DistanceTolerance = GetDefaultDistTol(active);
            if (MinKinkAngle < 0.0)
                MinKinkAngle = 5.0;
            if (LineDistanceTolerance < 0.0)
                LineDistanceTolerance = GetDefaultLineTol(active);
            if (ArcBulgeTolerance < 0.0)
                ArcBulgeTolerance = GetDefaultArcBulgeTol(active);
            if (MinSegmentLength < 0.0)
                MinSegmentLength = GetDefaultMinSegLength(active);

            if (curUnits != UnitSystem.Unset)
            {
                LastUnitSystem = curUnits;
                LastMetersPerUnit = curMpu;
            }

            return rescaled;
        }

        public static void ResetToDefaults(RhinoDoc doc = null)
        {
            RhinoDoc active = doc ?? RhinoDoc.ActiveDoc;

            DistanceTolerance = GetDefaultDistTol(active);
            MinKinkAngle = 5.0;
            LineDistanceTolerance = GetDefaultLineTol(active);
            ArcBulgeTolerance = GetDefaultArcBulgeTol(active);
            MinSegmentLength = GetDefaultMinSegLength(active);

            PriorityMode = 0;
            PriorityBudgetPct = 75;

            TargetDegrees = new List<int> { 2, 3, 5 };
            BezierMatchInputDegree = false;

            UniformTargetDegrees = new List<int> { 3, 5 };
            UniformIncreaseSpans = true;

            ConvertLines = true;
            ConvertArcs = true;
            ConvertBeziers = true;
            MakeUniform = true;

            ConvertToNonrational = true;
            PreserveArcShapedCurves = true;
            PreserveOtherRationalConics = true;

            KnotSplitMode = 2;

            SmoothJoints = true;
            SmoothJointsMode = 1;
            SmoothLineMode = 1;
            SmoothArcMode = 1;
            SmoothNurbsMode = 2;
            SmoothIncrAsNeeded = 0;
            SmoothPreserveOpenEnds = 2;
            SmoothPreventExtraInflections = true;
            SmoothPreserveInternalContinuity = true;
            SmoothMaxInternalContinuity = 2;

            MergePolylines = true;
            AbsorbMicroSegments = true;
            DeleteInput = true;
            DuplicateAttributes = true;

            PreviewThickness = 5;
            AutoPreviewTimeout = 10;
            JointPinMode = 0;
            ShowInternalKnotDots = true;
            ShowMaxDevCallout = true;
            ShowControlPolygons = true;

            CurveConvertUtils.CaptureDocumentUnits(active, out UnitSystem curUnits, out double curMpu);
            LastUnitSystem = curUnits;
            LastMetersPerUnit = curMpu;
        }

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
            int savedUnits = settings.GetInteger("SimpCrv_LastUnitSystem", (int)LastUnitSystem);
            LastUnitSystem = (savedUnits >= byte.MinValue &&
                              savedUnits <= byte.MaxValue &&
                              Enum.IsDefined(typeof(UnitSystem), (byte)savedUnits))
                ? (UnitSystem)savedUnits
                : UnitSystem.Unset;
            LastMetersPerUnit = settings.GetDouble("SimpCrv_LastMetersPerUnit", LastMetersPerUnit);

            DistanceTolerance = settings.GetDouble("SimpCrv_DistTol", DistanceTolerance);
            MinKinkAngle = settings.GetDouble("SimpCrv_AngleTol", MinKinkAngle);
            LineDistanceTolerance = settings.GetDouble("SimpCrv_LineDistTol", LineDistanceTolerance);
            ArcBulgeTolerance = settings.GetDouble("SimpCrv_ArcBulgeTol", ArcBulgeTolerance);
            MinSegmentLength = settings.GetDouble("SimpCrv_MinSegLen", MinSegmentLength);

            PriorityMode = Math.Max(0, Math.Min(1, settings.GetInteger("SimpCrv_PriorityMode", PriorityMode)));
            PriorityBudgetPct = Math.Max(5, Math.Min(95, settings.GetInteger("SimpCrv_PriorityBudgetPct", PriorityBudgetPct)));

            string bezCsv = settings.GetString("SimpCrv_TargetDegrees", string.Join(",", TargetDegrees));
            TargetDegrees = ParseDegreeList(bezCsv, 2, 7, new List<int> { 2, 3, 5 });
            BezierMatchInputDegree = settings.GetBool("SimpCrv_BezierMatchInputDeg", BezierMatchInputDegree);

            string uniCsv = settings.GetString("SimpCrv_UniformTargetDegrees", string.Join(",", UniformTargetDegrees));
            UniformTargetDegrees = ParseDegreeList(uniCsv, 3, 5, new List<int> { 3, 5 });
            UniformIncreaseSpans = settings.GetBool("SimpCrv_UniformIncreaseSpans", UniformIncreaseSpans);

            ConvertLines = settings.GetBool("SimpCrv_ConvertLines", ConvertLines);
            ConvertArcs = settings.GetBool("SimpCrv_ConvertArcs", ConvertArcs);
            ConvertBeziers = settings.GetBool("SimpCrv_ConvertBeziers", ConvertBeziers);
            MakeUniform = settings.GetBool("SimpCrv_MakeUniform", MakeUniform);

            ConvertToNonrational = settings.GetBool("SimpCrv_ConvertToNonrational", ConvertToNonrational);
            PreserveArcShapedCurves = settings.GetBool("SimpCrv_PreserveArcShaped", PreserveArcShapedCurves);
            PreserveOtherRationalConics = settings.GetBool("SimpCrv_PreserveOtherConics", PreserveOtherRationalConics);

            KnotSplitMode = Math.Max(0, Math.Min(2, settings.GetInteger("SimpCrv_KnotSplitMode", KnotSplitMode)));

            SmoothJoints = settings.GetBool("SimpCrv_SmoothJoints", SmoothJoints);
            SmoothJointsMode = Math.Max(0, Math.Min(4, settings.GetInteger("SimpCrv_SmoothJointsMode", SmoothJointsMode)));

            SmoothLineMode = Math.Max(0, Math.Min(2, settings.GetInteger("SimpCrv_SmoothLineMode", SmoothLineMode)));
            SmoothArcMode = Math.Max(0, Math.Min(2, settings.GetInteger("SimpCrv_SmoothArcMode", SmoothArcMode)));
            SmoothNurbsMode = Math.Max(0, Math.Min(2, settings.GetInteger("SimpCrv_SmoothNurbsMode", SmoothNurbsMode)));
            SmoothIncrAsNeeded = Math.Max(0, Math.Min(2, settings.GetInteger("SimpCrv_SmoothIncrAsNeeded", SmoothIncrAsNeeded)));
            SmoothPreserveOpenEnds = Math.Max(0, Math.Min(4, settings.GetInteger("SimpCrv_SmoothPreserveOpenEnds", SmoothPreserveOpenEnds)));
            SmoothPreventExtraInflections = settings.GetBool("SimpCrv_SmoothPreventExtraInflections", SmoothPreventExtraInflections);
            SmoothPreserveInternalContinuity = settings.GetBool("SimpCrv_SmoothPreserveInternalContinuity", SmoothPreserveInternalContinuity);
            SmoothMaxInternalContinuity = settings.GetInteger("SimpCrv_SmoothMaxInternalContinuity", SmoothMaxInternalContinuity) == 3 ? 3 : 2;

            MergePolylines = settings.GetBool("SimpCrv_MergePolylines", MergePolylines);
            AbsorbMicroSegments = settings.GetBool("SimpCrv_AbsorbMicroSegments", AbsorbMicroSegments);
            DeleteInput = settings.GetBool("SimpCrv_DeleteInput", DeleteInput);
            DuplicateAttributes = settings.GetBool("SimpCrv_DuplicateAttributes", DuplicateAttributes);

            PreviewThickness = Math.Max(1, Math.Min(100, settings.GetInteger("SimpCrv_PreviewThickness", PreviewThickness)));
            AutoPreviewTimeout = Math.Max(0, Math.Min(300, settings.GetInteger("SimpCrv_AutoPreviewTimeout", AutoPreviewTimeout)));
            JointPinMode = Math.Max(0, Math.Min(2, settings.GetInteger("SimpCrv_JointPinMode", JointPinMode)));
            ShowInternalKnotDots = settings.GetBool("SimpCrv_ShowInternalKnotDots", ShowInternalKnotDots);
            ShowMaxDevCallout = settings.GetBool("SimpCrv_ShowMaxDevCallout", ShowMaxDevCallout);
            ShowControlPolygons = settings.GetBool("SimpCrv_ShowControlPolygons", ShowControlPolygons);

            int x = settings.GetInteger("SimpCrv_WindowX", -1);
            int y = settings.GetInteger("SimpCrv_WindowY", -1);
            if (x != -1 && y != -1) WindowLocation = new Point(x, y);
        }

        public static void Save(Rhino.PersistentSettings settings)
        {
            settings.SetInteger("SimpCrv_LastUnitSystem", (int)LastUnitSystem);
            settings.SetDouble("SimpCrv_LastMetersPerUnit", LastMetersPerUnit);

            settings.SetDouble("SimpCrv_DistTol", DistanceTolerance);
            settings.SetDouble("SimpCrv_AngleTol", MinKinkAngle);
            settings.SetDouble("SimpCrv_LineDistTol", LineDistanceTolerance);
            settings.SetDouble("SimpCrv_ArcBulgeTol", ArcBulgeTolerance);
            settings.SetDouble("SimpCrv_MinSegLen", MinSegmentLength);

            settings.SetInteger("SimpCrv_PriorityMode", PriorityMode);
            settings.SetInteger("SimpCrv_PriorityBudgetPct", PriorityBudgetPct);

            settings.SetString("SimpCrv_TargetDegrees", string.Join(",", TargetDegrees.Where(d => d >= 2 && d <= 7).Distinct().OrderBy(d => d)));
            settings.SetBool("SimpCrv_BezierMatchInputDeg", BezierMatchInputDegree);

            settings.SetString("SimpCrv_UniformTargetDegrees", string.Join(",", UniformTargetDegrees.Where(d => d >= 3 && d <= 5).Distinct().OrderBy(d => d)));
            settings.SetBool("SimpCrv_UniformIncreaseSpans", UniformIncreaseSpans);

            settings.SetBool("SimpCrv_ConvertLines", ConvertLines);
            settings.SetBool("SimpCrv_ConvertArcs", ConvertArcs);
            settings.SetBool("SimpCrv_ConvertBeziers", ConvertBeziers);
            settings.SetBool("SimpCrv_MakeUniform", MakeUniform);

            settings.SetBool("SimpCrv_ConvertToNonrational", ConvertToNonrational);
            settings.SetBool("SimpCrv_PreserveArcShaped", PreserveArcShapedCurves);
            settings.SetBool("SimpCrv_PreserveOtherConics", PreserveOtherRationalConics);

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
            settings.SetBool("SimpCrv_AbsorbMicroSegments", AbsorbMicroSegments);
            settings.SetBool("SimpCrv_DeleteInput", DeleteInput);
            settings.SetBool("SimpCrv_DuplicateAttributes", DuplicateAttributes);

            settings.SetInteger("SimpCrv_PreviewThickness", PreviewThickness);
            settings.SetInteger("SimpCrv_AutoPreviewTimeout", AutoPreviewTimeout);
            settings.SetInteger("SimpCrv_JointPinMode", JointPinMode);
            settings.SetBool("SimpCrv_ShowInternalKnotDots", ShowInternalKnotDots);
            settings.SetBool("SimpCrv_ShowMaxDevCallout", ShowMaxDevCallout);
            settings.SetBool("SimpCrv_ShowControlPolygons", ShowControlPolygons);

            if (WindowLocation.HasValue)
            {
                settings.SetInteger("SimpCrv_WindowX", WindowLocation.Value.X);
                settings.SetInteger("SimpCrv_WindowY", WindowLocation.Value.Y);
            }
        }
    }
}
