using System;
using Eto.Drawing;
using Rhino;

namespace CADacombs.Core.Curves
{
    public static class SmoothCrvJointsOptions
    {
        public static Point? WindowLocation { get; set; } = null;
        public static int WindowHeight { get; set; } = -1;

        public static UnitSystem LastUnitSystem { get; set; } = UnitSystem.Unset;
        public static double LastMetersPerUnit { get; set; } = 0.0;

        // 0: G1, 1: G2WithG1Fallback, 2: G2Only, 3: G3WithG2G1Fallback, 4: G3Only
        public static int ContinuityMode { get; set; } = 0;

        public static double MinKinkAngle { get; set; } = 5.0;

        public static bool SkipIfAlreadyAtContinuity { get; set; } = true;

        // Lower limits for geometric perfection
        public static double PosTol { get; set; } = -1.0;
        public static double SkipAngleTolDeg { get; set; } = MatchCrvOptions.DefaultAngleTolDeg;
        public static double SkipCurvTolPct { get; set; } = MatchCrvOptions.DefaultCurvatureMagTolPct;

        public static bool LimitCrvDev { get; set; } = false;
        public static double DevTol { get; set; } = -1.0;

        // 0 = Lock, 1 = KeepAsLine / KeepAsArc, 2 = ConvertToNURBS
        public static int LineMode { get; set; } = 1;
        public static int ArcMode { get; set; } = 1;

        // 0 = Lock, 1 = ExtendTrim, 2 = Deform
        public static int NurbsMode { get; set; } = 2;

        // 0 = Deg, 1 = SpanCt, 2 = None
        public static int IncrAsNeeded { get; set; } = 0;

        // 0 = None, 1 = Position, 2 = Tangency, 3 = Curvature, 4 = G3
        public static int PreserveOpenEnds { get; set; } = 2;

        // Multi-curve chaining & micro-gap joining
        public static bool JoinSeparateCurves { get; set; } = true;
        public static double MaxJoinGap { get; set; } = -1.0;

        public static bool PreventExtraInflections { get; set; } = true;
        public static bool PreserveInternalContinuity { get; set; } = true;

        // 2 = G2, 3 = G3
        public static int MaxInternalContinuity { get; set; } = 2;

        public static int PreviewThickness { get; set; } = 5;
        public static int AutoPreviewTimeout { get; set; } = 3;

        // Viewport diagnostic overlay options (0 = All, 1 = Unmet / fallback, 2 = Off)
        public static int JointPinMode { get; set; } = 0;
        public static bool ShowInternalKnotDots { get; set; } = true;
        public static bool ShowMaxDevCallout { get; set; } = true;
        public static bool ShowControlPolygons { get; set; } = true;

        public static bool ReportToClipboard { get; set; } = true;
        public static bool DeleteInput { get; set; } = true;
        public static bool DuplicateAttributes { get; set; } = true;

        public static bool Echo { get; set; } = true;
        public static bool Debug { get; set; } = false;

        public static double GetDefaultPosTol() => RhinoMath.ZeroTolerance;
        public static double GetDefaultAngleTolDeg() => MatchCrvOptions.DefaultAngleTolDeg;
        public static double GetDefaultCurvMagTolPct() => MatchCrvOptions.DefaultCurvatureMagTolPct;
        public static double GetDefaultDevTol(RhinoDoc doc = null)
            => CurveConvertUtils.GetDefaultDevTol(doc);
        public static double GetDefaultMaxJoinGap(RhinoDoc doc = null)
            => CurveConvertUtils.CleanScaledDouble(2.0 * CurveConvertUtils.GetDocAbsTol(doc));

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
                if (DevTol > 0.0)
                    DevTol = CurveConvertUtils.CleanScaledDouble(DevTol * scale);
                if (MaxJoinGap > 0.0)
                    MaxJoinGap = CurveConvertUtils.CleanScaledDouble(MaxJoinGap * scale);

                // Keep RhinoMath.ZeroTolerance exact as a unitless floating-point zero threshold,
                // while rescaling any user-specified physical position tolerance.
                if (PosTol > 10.0 * RhinoMath.ZeroTolerance)
                    PosTol = CurveConvertUtils.CleanScaledDouble(PosTol * scale);

                rescaled = true;
            }

            if (DevTol <= 0.0)
                DevTol = GetDefaultDevTol(active);
            if (MaxJoinGap <= 0.0)
                MaxJoinGap = GetDefaultMaxJoinGap(active);
            if (PosTol <= 0.0)
                PosTol = GetDefaultPosTol();
            if (SkipAngleTolDeg <= 0.0)
                SkipAngleTolDeg = GetDefaultAngleTolDeg();
            if (SkipCurvTolPct <= 0.0)
                SkipCurvTolPct = GetDefaultCurvMagTolPct();
            if (MinKinkAngle <= 0.0)
                MinKinkAngle = 5.0;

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

            ContinuityMode = 0;
            PreserveOpenEnds = 2;
            MinKinkAngle = 5.0;

            LineMode = 1;
            ArcMode = 1;
            NurbsMode = 2;

            LimitCrvDev = false;
            DevTol = GetDefaultDevTol(active);
            JoinSeparateCurves = true;
            MaxJoinGap = GetDefaultMaxJoinGap(active);

            IncrAsNeeded = 0;
            PreventExtraInflections = true;
            PreserveInternalContinuity = true;
            MaxInternalContinuity = 2;

            SkipIfAlreadyAtContinuity = true;
            PosTol = GetDefaultPosTol();
            SkipAngleTolDeg = GetDefaultAngleTolDeg();
            SkipCurvTolPct = GetDefaultCurvMagTolPct();

            DeleteInput = true;
            DuplicateAttributes = true;

            PreviewThickness = 5;
            AutoPreviewTimeout = 3;
            JointPinMode = 0;
            ShowInternalKnotDots = true;
            ShowMaxDevCallout = true;
            ShowControlPolygons = true;

            CurveConvertUtils.CaptureDocumentUnits(active, out UnitSystem curUnits, out double curMpu);
            LastUnitSystem = curUnits;
            LastMetersPerUnit = curMpu;
        }

        public static void Load(Rhino.PersistentSettings settings)
        {
            int savedUnits = settings.GetInteger("SmoothJoints_LastUnitSystem", (int)LastUnitSystem);
            LastUnitSystem = (savedUnits >= byte.MinValue &&
                              savedUnits <= byte.MaxValue &&
                              Enum.IsDefined(typeof(UnitSystem), (byte)savedUnits))
                ? (UnitSystem)savedUnits
                : UnitSystem.Unset;
            LastMetersPerUnit = settings.GetDouble("SmoothJoints_LastMetersPerUnit", LastMetersPerUnit);

            ContinuityMode = Math.Max(0, Math.Min(4, settings.GetInteger("SmoothJoints_ContinuityMode", ContinuityMode)));

            MinKinkAngle = settings.GetDouble("SmoothJoints_MinKinkAngle", MinKinkAngle);
            if (MinKinkAngle <= 0.0) MinKinkAngle = 5.0;

            SkipIfAlreadyAtContinuity = settings.GetBool("SmoothJoints_SkipIfAlready", SkipIfAlreadyAtContinuity);

            PosTol = settings.GetDouble("SmoothJoints_PosTol", PosTol);
            if (PosTol <= 0.0) PosTol = GetDefaultPosTol();

            SkipAngleTolDeg = settings.GetDouble("SmoothJoints_SkipAngleTolDeg", SkipAngleTolDeg);
            if (SkipAngleTolDeg <= 0.0) SkipAngleTolDeg = GetDefaultAngleTolDeg();

            SkipCurvTolPct = settings.GetDouble("SmoothJoints_SkipCurvTolPct", SkipCurvTolPct);
            if (SkipCurvTolPct <= 0.0) SkipCurvTolPct = GetDefaultCurvMagTolPct();

            LimitCrvDev = settings.GetBool("SmoothJoints_LimitCrvDev", LimitCrvDev);

            DevTol = settings.GetDouble("SmoothJoints_DevTol", DevTol);
            if (DevTol <= 0.0) DevTol = GetDefaultDevTol();

            LineMode = Math.Max(0, Math.Min(2, settings.GetInteger("SmoothJoints_LineMode", LineMode)));
            ArcMode = Math.Max(0, Math.Min(2, settings.GetInteger("SmoothJoints_ArcMode", ArcMode)));
            NurbsMode = Math.Max(0, Math.Min(2, settings.GetInteger("SmoothJoints_NurbsMode", NurbsMode)));
            IncrAsNeeded = Math.Max(0, Math.Min(2, settings.GetInteger("SmoothJoints_IncrAsNeeded", IncrAsNeeded)));
            PreserveOpenEnds = Math.Max(0, Math.Min(4, settings.GetInteger("SmoothJoints_PreserveOpenEnds", PreserveOpenEnds)));

            JoinSeparateCurves = settings.GetBool("SmoothJoints_JoinSeparateCurves", JoinSeparateCurves);
            MaxJoinGap = settings.GetDouble("SmoothJoints_MaxJoinGap", MaxJoinGap);
            if (MaxJoinGap <= 0.0) MaxJoinGap = GetDefaultMaxJoinGap();

            PreventExtraInflections = settings.GetBool("SmoothJoints_PreventExtraInflections", PreventExtraInflections);
            PreserveInternalContinuity = settings.GetBool("SmoothJoints_PreserveInternalContinuity", PreserveInternalContinuity);
            MaxInternalContinuity = settings.GetInteger("SmoothJoints_MaxInternalContinuity", MaxInternalContinuity) == 3 ? 3 : 2;

            PreviewThickness = Math.Max(1, Math.Min(100, settings.GetInteger("SmoothJoints_PreviewThickness", PreviewThickness)));
            AutoPreviewTimeout = Math.Max(1, Math.Min(60, settings.GetInteger("SmoothJoints_AutoPreviewTimeout", AutoPreviewTimeout)));
            JointPinMode = Math.Max(0, Math.Min(2, settings.GetInteger("SmoothJoints_JointPinMode", JointPinMode)));
            ShowInternalKnotDots = settings.GetBool("SmoothJoints_ShowInternalKnotDots", ShowInternalKnotDots);
            ShowMaxDevCallout = settings.GetBool("SmoothJoints_ShowMaxDevCallout", ShowMaxDevCallout);
            ShowControlPolygons = settings.GetBool("SmoothJoints_ShowControlPolygons", ShowControlPolygons);

            DeleteInput = settings.GetBool("SmoothJoints_DeleteInput", DeleteInput);
            DuplicateAttributes = settings.GetBool("SmoothJoints_DuplicateAttributes", DuplicateAttributes);

            int x = settings.GetInteger("SmoothJoints_WindowX", -1);
            int y = settings.GetInteger("SmoothJoints_WindowY", -1);
            if (x != -1 && y != -1) WindowLocation = new Point(x, y);

            WindowHeight = settings.GetInteger("SmoothJoints_WindowHeight", WindowHeight);
        }

        public static void Save(Rhino.PersistentSettings settings)
        {
            settings.SetInteger("SmoothJoints_LastUnitSystem", (int)LastUnitSystem);
            settings.SetDouble("SmoothJoints_LastMetersPerUnit", LastMetersPerUnit);

            settings.SetInteger("SmoothJoints_ContinuityMode", ContinuityMode);
            settings.SetDouble("SmoothJoints_MinKinkAngle", MinKinkAngle);
            settings.SetBool("SmoothJoints_SkipIfAlready", SkipIfAlreadyAtContinuity);
            settings.SetDouble("SmoothJoints_PosTol", PosTol);
            settings.SetDouble("SmoothJoints_SkipAngleTolDeg", SkipAngleTolDeg);
            settings.SetDouble("SmoothJoints_SkipCurvTolPct", SkipCurvTolPct);
            settings.SetBool("SmoothJoints_LimitCrvDev", LimitCrvDev);
            settings.SetDouble("SmoothJoints_DevTol", DevTol);

            settings.SetInteger("SmoothJoints_LineMode", LineMode);
            settings.SetInteger("SmoothJoints_ArcMode", ArcMode);
            settings.SetInteger("SmoothJoints_NurbsMode", NurbsMode);
            settings.SetInteger("SmoothJoints_IncrAsNeeded", IncrAsNeeded);
            settings.SetInteger("SmoothJoints_PreserveOpenEnds", PreserveOpenEnds);
            settings.SetBool("SmoothJoints_JoinSeparateCurves", JoinSeparateCurves);
            settings.SetDouble("SmoothJoints_MaxJoinGap", MaxJoinGap);
            settings.SetBool("SmoothJoints_PreventExtraInflections", PreventExtraInflections);
            settings.SetBool("SmoothJoints_PreserveInternalContinuity", PreserveInternalContinuity);
            settings.SetInteger("SmoothJoints_MaxInternalContinuity", MaxInternalContinuity);

            settings.SetInteger("SmoothJoints_PreviewThickness", PreviewThickness);
            settings.SetInteger("SmoothJoints_AutoPreviewTimeout", AutoPreviewTimeout);
            settings.SetInteger("SmoothJoints_JointPinMode", JointPinMode);
            settings.SetBool("SmoothJoints_ShowInternalKnotDots", ShowInternalKnotDots);
            settings.SetBool("SmoothJoints_ShowMaxDevCallout", ShowMaxDevCallout);
            settings.SetBool("SmoothJoints_ShowControlPolygons", ShowControlPolygons);

            settings.SetBool("SmoothJoints_DeleteInput", DeleteInput);
            settings.SetBool("SmoothJoints_DuplicateAttributes", DuplicateAttributes);

            if (WindowLocation.HasValue)
            {
                settings.SetInteger("SmoothJoints_WindowX", WindowLocation.Value.X);
                settings.SetInteger("SmoothJoints_WindowY", WindowLocation.Value.Y);
            }

            if (WindowHeight > 0)
            {
                settings.SetInteger("SmoothJoints_WindowHeight", WindowHeight);
            }
        }
    }
}
