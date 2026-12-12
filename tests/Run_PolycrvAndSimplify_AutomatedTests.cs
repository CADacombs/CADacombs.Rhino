// #! csharp
#pragma warning disable CS1701, CS1702
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using Rhino;
using Rhino.Geometry;
using Rhino.PlugIns;

// ==============================================================================
// CADacombs 0.2.12-alpha — Automated Mathematical & Invariant Test Suite
// Usage: Open in Rhino 8 _ScriptEditor and click Run (after building CADacombs).
// Dynamically binds to the loaded CADacombs assembly (zero hardcoded paths, no
// .rhp file locking) and executes 38 mathematical, topological, and memory-safety
// invariant tests across PolyCurveSmoothingSolver and SimplifyCrvLogic.
// ==============================================================================

PolycrvAutomatedTestSuite.Run();

sealed class PolycrvAutomatedTestSuite
{
    private const double DefaultAngleTolDeg = 1.2074182697257333e-06;
    private const double DefaultCurvTolPct = 1e-8;
    private const double VerifyPosTol = 1e-6;
    private const double VerifyG1AngleDeg = 1e-4;
    private const double VerifyG2CurvPct = 1e-3;

    public delegate Curve Solve20Delegate(
        PolyCurve polyCurve,
        int continuityMode,
        double minKinkAngle,
        double skipAngleTolDeg,
        double skipCurvTolPct,
        double devTol,
        bool skipIfAlreadyAtContinuity,
        bool limitCrvDev,
        int lineMode,
        int arcMode,
        int nurbsMode,
        int incrAsNeeded,
        bool preventExtraInflections,
        bool preserveInternalContinuity,
        int maxInternalContinuity,
        int preserveOpenEnds,
        double posTol,
        Curve globalRefCurve,
        double globalDevTol,
        bool debug);

    public delegate Curve Solve9Delegate(
        PolyCurve polyCurve,
        int continuityMode,
        double minKinkAngle,
        double skipAngleTolDeg,
        double skipCurvTolPct,
        double devTol,
        bool skipIfAlreadyAtContinuity,
        bool limitCrvDev,
        bool debug);

    public delegate (Curve ResultCurve, int OriginalSegments, int NewSegments, double MaxDev) ExecutePipeline23Delegate(
        Curve inputCurve,
        double distTol,
        double minKinkAngleDeg,
        double lineTol,
        double arcBulgeTol,
        double minSegLen,
        bool doSpansToLines,
        bool doSpansToArcs,
        bool doSmoothJoints,
        int smoothJointsMode,
        bool doSpansToBeziers,
        List<int> targetDegrees,
        bool doMakeUniform,
        int knotSplitMode,
        bool doPolylineOutput,
        int smoothLineMode,
        int smoothArcMode,
        int smoothNurbsMode,
        int smoothIncrAsNeeded,
        bool smoothPreventExtraInflections,
        bool smoothPreserveInternalContinuity,
        int smoothMaxInternalContinuity,
        int smoothPreserveOpenEnds);

    public delegate bool AreCurvesAtContinuityDelegate(
        Curve cA,
        bool bT1WorkEndA,
        Curve cB,
        bool bT1WorkEndB,
        int targetContinuity,
        double posTol,
        double angleTolDeg,
        double curvatureMagTolPct);

    public delegate (Curve ResultCurve, int OriginalSegments, int NewSegments, double MaxDev) ExecutePipeline30Delegate(
        Curve inputCurve,
        double distTol,
        double minKinkAngleDeg,
        double lineTol,
        double arcBulgeTol,
        double minSegLen,
        bool doSpansToLines,
        bool doSpansToArcs,
        bool doSmoothJoints,
        int smoothJointsMode,
        bool doSpansToBeziers,
        List<int> targetDegrees,
        bool doMakeUniform,
        int knotSplitMode,
        bool doPolylineOutput,
        int smoothLineMode,
        int smoothArcMode,
        int smoothNurbsMode,
        int smoothIncrAsNeeded,
        bool smoothPreventExtraInflections,
        bool smoothPreserveInternalContinuity,
        int smoothMaxInternalContinuity,
        int smoothPreserveOpenEnds,
        List<int> uniformTargetDegrees,
        int priorityMode,
        bool bezierMatchInputDegree,
        bool uniformIncreaseSpans,
        bool convertToNonrational,
        bool preserveArcShapedCurves,
        bool preserveOtherRationalConics);

    public delegate (Curve ResultCurve, int OriginalSegments, int NewSegments, double MaxDev) ExecutePipeline31Delegate(
        Curve inputCurve,
        double distTol,
        double minKinkAngleDeg,
        double lineTol,
        double arcBulgeTol,
        double minSegLen,
        bool doSpansToLines,
        bool doSpansToArcs,
        bool doSmoothJoints,
        int smoothJointsMode,
        bool doSpansToBeziers,
        List<int> targetDegrees,
        bool doMakeUniform,
        int knotSplitMode,
        bool doPolylineOutput,
        int smoothLineMode,
        int smoothArcMode,
        int smoothNurbsMode,
        int smoothIncrAsNeeded,
        bool smoothPreventExtraInflections,
        bool smoothPreserveInternalContinuity,
        int smoothMaxInternalContinuity,
        int smoothPreserveOpenEnds,
        List<int> uniformTargetDegrees,
        int priorityMode,
        bool bezierMatchInputDegree,
        bool uniformIncreaseSpans,
        bool convertToNonrational,
        bool preserveArcShapedCurves,
        bool preserveOtherRationalConics,
        bool absorbMicroSegments);

    private sealed class BoundApi
    {
        public Assembly Assembly;
        public Solve20Delegate Solve;
        public Solve9Delegate SolveLegacy;
        public MethodInfo SolveSegmentChainMethod;
        public ExecutePipeline23Delegate ExecutePipeline;
        public ExecutePipeline30Delegate ExecutePipeline30;
        public ExecutePipeline31Delegate ExecutePipeline31;
        public Func<Curve, Curve, double> GetMaxDev;
        public AreCurvesAtContinuityDelegate AreAtContinuity;
        public Type LineOptionsType;
        public Type SimplifyOptionsType;
        public Type SmoothOptionsType;
        public Type OverlayHelperType;
        public Type PinModeEnumType;
        public Type ConnectLogicType;
    }

    private sealed class AssertionFailedException : Exception
    {
        public AssertionFailedException(string msg) : base(msg) { }
    }

    public static void Run()
    {
        RhinoApp.WriteLine("==========================================================================");
        RhinoApp.WriteLine(" CADacombs 0.2.12-alpha — PolyCurve & SimplifyCrv Automated Test Runner");
        RhinoApp.WriteLine("==========================================================================");

        BoundApi api;
        try
        {
            api = BindCADacombsApi();
            RhinoApp.WriteLine($"Bound Assembly : {api.Assembly.FullName}");
            RhinoApp.WriteLine($"Location       : {api.Assembly.Location}");
            RhinoApp.WriteLine("--------------------------------------------------------------------------");
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"[FATAL] Failed to bind CADacombs 0.2.12-alpha API: {ex.Message}");
            return;
        }

        var tests = new List<(string Name, Action<BoundApi> Body)>
        {
            // Group 1: Coupled 3-Segment Analytical Arc Refilleting
            ("T01_Refillet_LineArcLine_90Deg", T01_Refillet_LineArcLine_90Deg),
            ("T02_Refillet_ParallelUTurnSlot_180Deg", T02_Refillet_ParallelUTurnSlot_180Deg),
            ("T03_Refillet_ArcArcArc_CompoundFillet", T03_Refillet_ArcArcArc_CompoundFillet),
            ("T04_Refillet_NurbsArcNurbs_Coplanar", T04_Refillet_NurbsArcNurbs_Coplanar),

            // Group 2: Polymorphic CurveMatchMath Modes & DOFs
            ("T05_LockModes_Respected", T05_LockModes_Respected),
            ("T06_LineKeepAsLine_NurbsReachesG2", T06_LineKeepAsLine_NurbsReachesG2),
            ("T07_ArcConvertToNurbs_ReachesG2", T07_ArcConvertToNurbs_ReachesG2),
            ("T08_LowDegreeBezier_IncrAsNeededModes", T08_LowDegreeBezier_IncrAsNeededModes),
            ("T09_NurbsExtendTrim_ExactPolynomialTrim", T09_NurbsExtendTrim_ExactPolynomialTrim),

            // Group 3: Topological & Continuity Preservation Invariants
            ("T10_PreserveAdjacentG2_NoDegradation", T10_PreserveAdjacentG2_NoDegradation),
            ("T11_IntentionalSharpKink_Protected", T11_IntentionalSharpKink_Protected),
            ("T12_OpenEnds_PreserveTangency", T12_OpenEnds_PreserveTangency),
            ("T13_MultiSpanNurbs_InternalContAndInflections", T13_MultiSpanNurbs_InternalContAndInflections),

            // Group 4: Deviation Sandboxing & Zero Residual Mutation
            ("T14_DevSandbox_ZeroResidualMutationOnReject", T14_DevSandbox_ZeroResidualMutationOnReject),
            ("T15_DevSandbox_SelectiveJointAcceptance", T15_DevSandbox_SelectiveJointAcceptance),
            ("T16_DevSandbox_NoCumulative2xDrift", T16_DevSandbox_NoCumulative2xDrift),

            // Group 5: Closed PolyCurves, Single-Seg Guard & Polyline Provenance
            ("T17_SingleSegmentClosedPolyCurve_NoCrash", T17_SingleSegmentClosedPolyCurve_NoCrash),
            ("T18_ClosedStadium_WrapAroundAndSeam", T18_ClosedStadium_WrapAroundAndSeam),
            ("T19_ClosedBezierLoop_G2WrapAround", T19_ClosedBezierLoop_G2WrapAround),
            ("T20_ChildPolylineCurve_ProvenancePreserved", T20_ChildPolylineCurve_ProvenancePreserved),

            // Group 6: SimplifyCrvLogic Pipeline & Native Pointer Lifetime Safety
            ("T21_SimplifyPipeline_LinesArcsAndRefillet", T21_SimplifyPipeline_LinesArcsAndRefillet),
            ("T22_SimplifyPipeline_PolylineMergeToggle", T22_SimplifyPipeline_PolylineMergeToggle),
            ("T23_SimplifyPipeline_PerJointGlobalBudget", T23_SimplifyPipeline_PerJointGlobalBudget),
            ("T24_RepeatedPipeline_GC_NoObjectDisposed", T24_RepeatedPipeline_GC_NoObjectDisposed),

            // Group 7: Pass 1 Alignment, Conic/Arc Protection, & Unit-System Sync
            ("T25_SimplifyPipeline_DecoupledFromLineTolByRatio", T25_SimplifyPipeline_DecoupledFromLineTolByRatio),
            ("T26_SimplifyPipeline_NonRationalAndOtherConics", T26_SimplifyPipeline_NonRationalAndOtherConics),
            ("T27_SimplifyPipeline_PreserveArcShapedCurves", T27_SimplifyPipeline_PreserveArcShapedCurves),
            ("T28_Options_CrossDocumentUnitScalingAndReset", T28_Options_CrossDocumentUnitScalingAndReset),

            // Group 8: Pass 2 Viewport Diagnostic Overlays & Non-Rational Conic Guard
            ("T29_OverlayHelper_MaxDevLocationAndPinFiltering", T29_OverlayHelper_MaxDevLocationAndPinFiltering),

            // Group 9: Pass 3 G3 Continuity, Multi-Curve Chaining, Micro-Sliver Absorption & Planarity Lock
            ("T30_G3Continuity_LineBezierAnd3DRationalNurbs", T30_G3Continuity_LineBezierAnd3DRationalNurbs),
            ("T31_MultiCurveChaining_MicroGapsAndReversedOrder", T31_MultiCurveChaining_MicroGapsAndReversedOrder),
            ("T32_SimplifyPipeline_MicroSegmentAbsorption", T32_SimplifyPipeline_MicroSegmentAbsorption),
            ("T33_Strict3DPlanarityLock_TiltedPlaneZeroDrift", T33_Strict3DPlanarityLock_TiltedPlaneZeroDrift),
            ("T34_ConnectCrv_PickTrimSelfCloseAndJoinTol", T34_ConnectCrv_PickTrimSelfCloseAndJoinTol),
            ("T35_D1Obround_JointContinuityLinesAndUnitWeightRationalBeziers", T35_D1Obround_JointContinuityLinesAndUnitWeightRationalBeziers),
            ("T36_D1Obround_G2AndG3SingleSpanBeziers", T36_D1Obround_G2AndG3SingleSpanBeziers),
            ("T37_BudgetSharing_AndContinuityDotsSplit", T37_BudgetSharing_AndContinuityDotsSplit),
            ("T38_ConnectCrv_ClosestPointFallbackToggle", T38_ConnectCrv_ClosestPointFallbackToggle)
        };

        int passed = 0;
        int failed = 0;
        var failures = new List<string>();
        var totalSw = Stopwatch.StartNew();

        foreach (var t in tests)
        {
            var sw = Stopwatch.StartNew();
            try
            {
                t.Body(api);
                sw.Stop();
                passed++;
                RhinoApp.WriteLine($"[PASS] {t.Name,-48} ({sw.ElapsedMilliseconds,4} ms)");
            }
            catch (Exception ex)
            {
                sw.Stop();
                failed++;
                string msg = ex is TargetInvocationException tie && tie.InnerException != null
                    ? tie.InnerException.Message
                    : ex.Message;
                failures.Add($"{t.Name}: {msg}");
                RhinoApp.WriteLine($"[FAIL] {t.Name,-48} ({sw.ElapsedMilliseconds,4} ms) -> {msg}");
            }
        }

        totalSw.Stop();
        RhinoApp.WriteLine("--------------------------------------------------------------------------");
        RhinoApp.WriteLine($"SUMMARY: {passed}/{tests.Count} Passed | {failed} Failed | Total Time: {totalSw.ElapsedMilliseconds} ms");
        if (failures.Count > 0)
        {
            RhinoApp.WriteLine("--- Failure Details ---");
            foreach (string f in failures)
                RhinoApp.WriteLine(" * " + f);
        }
        RhinoApp.WriteLine("==========================================================================");
    }

    // ==========================================================================
    // DYNAMIC PLUGIN BINDING
    // ==========================================================================

    private static BoundApi BindCADacombsApi()
    {
        Assembly asm = FindLoadedCADacombs();
        if (asm == null)
        {
            var installed = PlugIn.GetInstalledPlugIns();
            foreach (var kvp in installed)
            {
                if (kvp.Value != null && kvp.Value.IndexOf("CADacombs", StringComparison.OrdinalIgnoreCase) >= 0)
                {
                    PlugIn.LoadPlugIn(kvp.Key);
                    break;
                }
            }
            asm = FindLoadedCADacombs();
        }

        if (asm == null)
            throw new InvalidOperationException("CADacombs plugin assembly is not loaded. Run any CADacombs command once or verify plugin installation.");

        Type tSolver = asm.GetType("CADacombs.Core.Curves.PolyCurveSmoothingSolver", true);
        Type tSimp = asm.GetType("CADacombs.Core.Curves.SimplifyCrvLogic", true);
        Type tMatch = asm.GetType("CADacombs.Core.Curves.CurveMatchMath", true);

        MethodInfo miSolve20 = tSolver.GetMethods(BindingFlags.Public | BindingFlags.Static)
            .FirstOrDefault(m => m.Name == "Solve" && m.GetParameters().Length == 20);
        MethodInfo miSolve9 = tSolver.GetMethods(BindingFlags.Public | BindingFlags.Static)
            .FirstOrDefault(m => m.Name == "Solve" && m.GetParameters().Length == 9);
        MethodInfo miPipe23 = tSimp.GetMethods(BindingFlags.Public | BindingFlags.Static)
            .FirstOrDefault(m => m.Name == "ExecutePipeline" && m.GetParameters().Length == 23);
        MethodInfo miPipe25 = tSimp.GetMethods(BindingFlags.Public | BindingFlags.Static)
            .FirstOrDefault(m => m.Name == "ExecutePipeline" && m.GetParameters().Length == 25);
        MethodInfo miSolveChain = tSolver.GetMethods(BindingFlags.Public | BindingFlags.Static)
            .FirstOrDefault(m => m.Name == "SolveSegmentChain");
        MethodInfo miPipe30 = tSimp.GetMethods(BindingFlags.Public | BindingFlags.Static)
            .FirstOrDefault(m => m.Name == "ExecutePipeline" && m.GetParameters().Length == 30);
        MethodInfo miPipe31 = tSimp.GetMethods(BindingFlags.Public | BindingFlags.Static)
            .FirstOrDefault(m => m.Name == "ExecutePipeline" && m.GetParameters().Length == 31);
        MethodInfo miMaxDev = tMatch.GetMethod("GetMaximumDeviation", BindingFlags.Public | BindingFlags.Static);
        MethodInfo miAtCont = tMatch.GetMethod("AreCurvesAtContinuity", BindingFlags.Public | BindingFlags.Static);
        Type tLineOpts = asm.GetType("CADacombs.Core.Curves.ConvertToLineOptions", false);
        Type tSimpOpts = asm.GetType("CADacombs.Core.Curves.SimplifyCrvOptions", false);
        Type tSmoothOpts = asm.GetType("CADacombs.Core.Curves.SmoothCrvJointsOptions", false);
        Type tOverlayHelper = asm.GetType("CADacombs.Commands.Modeling.Curves.CurvePreviewOverlayHelper", false);
        Type tPinModeEnum = asm.GetType("CADacombs.Commands.Modeling.Curves.ContinuityPinMode", false);
        Type tConnectLogic = asm.GetType("CADacombs.Core.Curves.CurveConnectLogic", false);

        if (miSolve20 == null) throw new MissingMethodException("PolyCurveSmoothingSolver.Solve (20-arg) not found — rebuild 0.2.12-alpha.");
        if (miSolve9 == null) throw new MissingMethodException("PolyCurveSmoothingSolver.Solve (9-arg) not found.");
        if (miPipe23 == null && miPipe25 == null) throw new MissingMethodException("SimplifyCrvLogic.ExecutePipeline (23-arg or 25-arg) not found — rebuild 0.2.12-alpha.");
        if (miMaxDev == null || miAtCont == null) throw new MissingMethodException("CurveMatchMath helper methods not found.");

        ExecutePipeline23Delegate pipeDelegate;
        if (miPipe23 != null)
        {
            pipeDelegate = (ExecutePipeline23Delegate)Delegate.CreateDelegate(typeof(ExecutePipeline23Delegate), miPipe23);
        }
        else
        {
            pipeDelegate = (
                inputCurve, distTol, minKinkAngleDeg, lineTol, arcBulgeTol, minSegLen,
                doSpansToLines, doSpansToArcs, doSmoothJoints, smoothJointsMode,
                doSpansToBeziers, targetDegrees, doMakeUniform, knotSplitMode, doPolylineOutput,
                smoothLineMode, smoothArcMode, smoothNurbsMode, smoothIncrAsNeeded,
                smoothPreventExtraInflections, smoothPreserveInternalContinuity,
                smoothMaxInternalContinuity, smoothPreserveOpenEnds) =>
            {
                object raw = miPipe25.Invoke(null, new object[]
                {
                    inputCurve, distTol, minKinkAngleDeg, lineTol, arcBulgeTol, minSegLen,
                    doSpansToLines, doSpansToArcs, doSmoothJoints, smoothJointsMode,
                    doSpansToBeziers, targetDegrees, doMakeUniform, knotSplitMode, doPolylineOutput,
                    smoothLineMode, smoothArcMode, smoothNurbsMode, smoothIncrAsNeeded,
                    smoothPreventExtraInflections, smoothPreserveInternalContinuity,
                    smoothMaxInternalContinuity, smoothPreserveOpenEnds, null, -1
                });
                if (raw is ValueTuple<Curve, int, int, double> vt) return vt;
                Type rt = raw.GetType();
                return (
                    (Curve)rt.GetField("Item1").GetValue(raw),
                    (int)rt.GetField("Item2").GetValue(raw),
                    (int)rt.GetField("Item3").GetValue(raw),
                    (double)rt.GetField("Item4").GetValue(raw));
            };
        }

        ExecutePipeline30Delegate pipe30Delegate = null;
        if (miPipe30 != null)
        {
            pipe30Delegate = (
                inputCurve, distTol, minKinkAngleDeg, lineTol, arcBulgeTol, minSegLen,
                doSpansToLines, doSpansToArcs, doSmoothJoints, smoothJointsMode,
                doSpansToBeziers, targetDegrees, doMakeUniform, knotSplitMode, doPolylineOutput,
                smoothLineMode, smoothArcMode, smoothNurbsMode, smoothIncrAsNeeded,
                smoothPreventExtraInflections, smoothPreserveInternalContinuity,
                smoothMaxInternalContinuity, smoothPreserveOpenEnds,
                uniformTargetDegrees, priorityMode, bezierMatchInputDegree,
                uniformIncreaseSpans, convertToNonrational, preserveArcShapedCurves, preserveOtherRationalConics) =>
            {
                object raw = miPipe30.Invoke(null, new object[]
                {
                    inputCurve, distTol, minKinkAngleDeg, lineTol, arcBulgeTol, minSegLen,
                    doSpansToLines, doSpansToArcs, doSmoothJoints, smoothJointsMode,
                    doSpansToBeziers, targetDegrees, doMakeUniform, knotSplitMode, doPolylineOutput,
                    smoothLineMode, smoothArcMode, smoothNurbsMode, smoothIncrAsNeeded,
                    smoothPreventExtraInflections, smoothPreserveInternalContinuity,
                    smoothMaxInternalContinuity, smoothPreserveOpenEnds,
                    uniformTargetDegrees, priorityMode, bezierMatchInputDegree,
                    uniformIncreaseSpans, convertToNonrational, preserveArcShapedCurves, preserveOtherRationalConics
                });
                if (raw is ValueTuple<Curve, int, int, double> vt) return vt;
                Type rt = raw.GetType();
                return (
                    (Curve)rt.GetField("Item1").GetValue(raw),
                    (int)rt.GetField("Item2").GetValue(raw),
                    (int)rt.GetField("Item3").GetValue(raw),
                    (double)rt.GetField("Item4").GetValue(raw));
            };
        }

        ExecutePipeline31Delegate pipe31Delegate = null;
        if (miPipe31 != null)
        {
            pipe31Delegate = (
                inputCurve, distTol, minKinkAngleDeg, lineTol, arcBulgeTol, minSegLen,
                doSpansToLines, doSpansToArcs, doSmoothJoints, smoothJointsMode,
                doSpansToBeziers, targetDegrees, doMakeUniform, knotSplitMode, doPolylineOutput,
                smoothLineMode, smoothArcMode, smoothNurbsMode, smoothIncrAsNeeded,
                smoothPreventExtraInflections, smoothPreserveInternalContinuity,
                smoothMaxInternalContinuity, smoothPreserveOpenEnds,
                uniformTargetDegrees, priorityMode, bezierMatchInputDegree,
                uniformIncreaseSpans, convertToNonrational, preserveArcShapedCurves,
                preserveOtherRationalConics, absorbMicroSegments) =>
            {
                object raw = miPipe31.Invoke(null, new object[]
                {
                    inputCurve, distTol, minKinkAngleDeg, lineTol, arcBulgeTol, minSegLen,
                    doSpansToLines, doSpansToArcs, doSmoothJoints, smoothJointsMode,
                    doSpansToBeziers, targetDegrees, doMakeUniform, knotSplitMode, doPolylineOutput,
                    smoothLineMode, smoothArcMode, smoothNurbsMode, smoothIncrAsNeeded,
                    smoothPreventExtraInflections, smoothPreserveInternalContinuity,
                    smoothMaxInternalContinuity, smoothPreserveOpenEnds,
                    uniformTargetDegrees, priorityMode, bezierMatchInputDegree,
                    uniformIncreaseSpans, convertToNonrational, preserveArcShapedCurves,
                    preserveOtherRationalConics, absorbMicroSegments
                });
                if (raw is ValueTuple<Curve, int, int, double> vt) return vt;
                Type rt = raw.GetType();
                return (
                    (Curve)rt.GetField("Item1").GetValue(raw),
                    (int)rt.GetField("Item2").GetValue(raw),
                    (int)rt.GetField("Item3").GetValue(raw),
                    (double)rt.GetField("Item4").GetValue(raw));
            };
        }

        return new BoundApi
        {
            Assembly = asm,
            Solve = (Solve20Delegate)Delegate.CreateDelegate(typeof(Solve20Delegate), miSolve20),
            SolveLegacy = (Solve9Delegate)Delegate.CreateDelegate(typeof(Solve9Delegate), miSolve9),
            SolveSegmentChainMethod = miSolveChain,
            ExecutePipeline = pipeDelegate,
            ExecutePipeline30 = pipe30Delegate,
            ExecutePipeline31 = pipe31Delegate,
            GetMaxDev = (Func<Curve, Curve, double>)Delegate.CreateDelegate(typeof(Func<Curve, Curve, double>), miMaxDev),
            AreAtContinuity = (AreCurvesAtContinuityDelegate)Delegate.CreateDelegate(typeof(AreCurvesAtContinuityDelegate), miAtCont),
            LineOptionsType = tLineOpts,
            SimplifyOptionsType = tSimpOpts,
            SmoothOptionsType = tSmoothOpts,
            OverlayHelperType = tOverlayHelper,
            PinModeEnumType = tPinModeEnum,
            ConnectLogicType = tConnectLogic
        };
    }

    private static Assembly FindLoadedCADacombs()
    {
        return AppDomain.CurrentDomain.GetAssemblies()
            .LastOrDefault(a => !a.IsDynamic &&
                                a.GetName().Name != null &&
                                string.Equals(a.GetName().Name, "CADacombs", StringComparison.OrdinalIgnoreCase));
    }

    // ==========================================================================
    // ASSERTION & GEOMETRY HELPERS
    // ==========================================================================

    private static void Require(bool cond, string message)
    {
        if (!cond) throw new AssertionFailedException(message);
    }

    private static PolyCurve MakePoly(params Curve[] segs)
    {
        var pc = new PolyCurve();
        foreach (var s in segs)
        {
            pc.AppendSegment(s);
            s.Dispose();
        }
        return pc;
    }

    private static List<Curve> ExtractStandaloneSegs(PolyCurve pc)
    {
        var list = new List<Curve>(pc.SegmentCount);
        for (int i = 0; i < pc.SegmentCount; i++)
        {
            list.Add(pc.SegmentCurve(i).DuplicateCurve());
        }
        return list;
    }

    private static void DisposeAll(IEnumerable<Curve> curves)
    {
        if (curves == null) return;
        foreach (var c in curves) c?.Dispose();
    }

    private static Curve RunDefaultSolve(
        BoundApi api,
        PolyCurve pc,
        int continuityMode = 0,
        double minKink = 5.0,
        bool limitDev = false,
        double devTol = 1.0,
        int lineMode = 1,
        int arcMode = 1,
        int nurbsMode = 2,
        int incr = 0,
        bool prevInf = true,
        bool presInt = true,
        int maxInt = 2,
        int presOpen = 2)
    {
        return api.Solve(
            pc, continuityMode, minKink,
            DefaultAngleTolDeg, DefaultCurvTolPct,
            devTol, true, limitDev,
            lineMode, arcMode, nurbsMode, incr,
            prevInf, presInt, maxInt, presOpen,
            RhinoMath.ZeroTolerance, null, double.MaxValue, false);
    }

    // ==========================================================================
    // GROUP 1: COUPLED 3-SEGMENT ANALYTICAL ARC REFILLETING
    // ==========================================================================

    private static void T01_Refillet_LineArcLine_90Deg(BoundApi api)
    {
        Point3d p0 = new Point3d(0, 0, 0);
        Point3d p1 = new Point3d(10.20, 0, 0);
        Point3d p2 = new Point3d(18.0, 7.78, 0);
        Point3d p3 = new Point3d(18.0, 20.0, 0);
        double ang = -0.25 * Math.PI;
        Point3d pm = new Point3d(10.0 + 8.0 * Math.Cos(ang) + 0.12, 8.0 + 8.0 * Math.Sin(ang) - 0.12, 0.0);

        using (PolyCurve orig = MakePoly(new LineCurve(p0, p1), new ArcCurve(new Arc(p1, pm, p2)), new LineCurve(p2, p3)))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 0, limitDev: true, devTol: 0.5, lineMode: 1, arcMode: 1))
        {
            Require(res is PolyCurve resPc && !ReferenceEquals(res, orig), "Expected modified PolyCurve.");
            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                Require(segs.Count == 3, $"Expected 3 segments, got {segs.Count}.");
                Require(segs[0] is LineCurve && segs[1] is ArcCurve && segs[2] is LineCurve,
                    $"Expected LineCurve-ArcCurve-LineCurve, got {segs[0].GetType().Name}-{segs[1].GetType().Name}-{segs[2].GetType().Name}.");
                Require(api.AreAtContinuity(segs[0], true, segs[1], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                    "Joint 1 did not achieve exact G1.");
                Require(api.AreAtContinuity(segs[1], true, segs[2], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                    "Joint 2 did not achieve exact G1.");
                Require(res.PointAtStart.DistanceTo(p0) <= 1e-9 && res.PointAtEnd.DistanceTo(p3) <= 1e-9,
                    "Outer endpoints drifted during refilleting.");
                Require(api.GetMaxDev(orig, res) <= 0.5, "Exceeded DevTol.");
            }
            finally { DisposeAll(segs); }
        }
    }

    private static void T02_Refillet_ParallelUTurnSlot_180Deg(BoundApi api)
    {
        Point3d p0 = new Point3d(0, 0, 0);
        Point3d p1 = new Point3d(12.22, 0, 0);
        Point3d p2 = new Point3d(11.82, 16.0, 0);
        Point3d p3 = new Point3d(0, 16.0, 0);
        Point3d pm = new Point3d(20.05, 8.0, 0);

        using (PolyCurve orig = MakePoly(new LineCurve(p0, p1), new ArcCurve(new Arc(p1, pm, p2)), new LineCurve(p2, p3)))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 1, limitDev: true, devTol: 0.5, lineMode: 1, arcMode: 1))
        {
            Require(res is PolyCurve && !ReferenceEquals(res, orig), "180-deg parallel slot failed to refillet.");
            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                Require(segs.Count == 3 && segs[0] is LineCurve && segs[1] is ArcCurve ac && segs[2] is LineCurve,
                    "Slot did not preserve Line-Arc-Line primitives.");
                double rad = ((ArcCurve)segs[1]).Radius;
                Require(Math.Abs(rad - 8.0) <= 1e-5, $"Expected slot semicircle radius 8.0, got {rad:G8}.");
                Require(api.AreAtContinuity(segs[0], true, segs[1], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct) &&
                        api.AreAtContinuity(segs[1], true, segs[2], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                    "Slot joints did not achieve G1.");
            }
            finally { DisposeAll(segs); }
        }
    }

    private static void T03_Refillet_ArcArcArc_CompoundFillet(BoundApi api)
    {
        Point3d c1 = new Point3d(6.0, 20.0, 0.0);
        double aS1 = RhinoMath.ToRadians(-132.0);
        double aJ1 = RhinoMath.ToRadians(-88.4);
        Point3d p0 = c1 + 20.0 * new Vector3d(Math.Cos(aS1), Math.Sin(aS1), 0.0);
        Point3d pm1 = c1 + 20.0 * new Vector3d(Math.Cos(0.5 * (aS1 + aJ1)), Math.Sin(0.5 * (aS1 + aJ1)), 0.0);
        Point3d p1 = c1 + 20.0 * new Vector3d(Math.Cos(aJ1), Math.Sin(aJ1), 0.0);

        double aNom2 = RhinoMath.ToRadians(-20.0);
        Point3d cMidNom = new Point3d(6.0, 8.0, 0.0);
        Point3d c3 = cMidNom - 10.0 * new Vector3d(Math.Cos(aNom2), Math.Sin(aNom2), 0.0);

        double aJ2 = RhinoMath.ToRadians(-21.6);
        double aE3 = RhinoMath.ToRadians(22.0);
        Point3d p2 = c3 + 18.0 * new Vector3d(Math.Cos(aJ2), Math.Sin(aJ2), 0.0);
        Point3d pm3 = c3 + 18.0 * new Vector3d(Math.Cos(0.5 * (aJ2 + aE3)), Math.Sin(0.5 * (aJ2 + aE3)), 0.0);
        Point3d p3 = c3 + 18.0 * new Vector3d(Math.Cos(aE3), Math.Sin(aE3), 0.0);

        double aM2 = RhinoMath.ToRadians(-55.0);
        Point3d pm2 = cMidNom + 8.06 * new Vector3d(Math.Cos(aM2), Math.Sin(aM2), 0.0);

        using (PolyCurve orig = MakePoly(new ArcCurve(new Arc(p0, pm1, p1)), new ArcCurve(new Arc(p1, pm2, p2)), new ArcCurve(new Arc(p2, pm3, p3))))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 0, limitDev: true, devTol: 0.5, arcMode: 1))
        {
            Require(res is PolyCurve && !ReferenceEquals(res, orig), "Arc-Arc-Arc failed to refillet.");
            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                Require(segs.Count == 3 && segs[0] is ArcCurve && segs[1] is ArcCurve && segs[2] is ArcCurve,
                    "Arc-Arc-Arc did not preserve all 3 ArcCurve primitives.");
                Require(api.AreAtContinuity(segs[0], true, segs[1], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct) &&
                        api.AreAtContinuity(segs[1], true, segs[2], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                    "Arc-Arc-Arc interior joints did not reach G1.");
                Require(RhinoMath.ToDegrees(Vector3d.VectorAngle(orig.TangentAtStart, res.TangentAtStart)) <= 1e-5 &&
                        RhinoMath.ToDegrees(Vector3d.VectorAngle(orig.TangentAtEnd, res.TangentAtEnd)) <= 1e-5,
                    "Outer arc tangents were disturbed.");
            }
            finally { DisposeAll(segs); }
        }
    }

    private static void T04_Refillet_NurbsArcNurbs_Coplanar(BoundApi api)
    {
        var nc1 = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(0.0, 2.5, 0.0), new Point3d(3.5, 0.4, 0.0),
            new Point3d(7.0, 0.0, 0.0), new Point3d(10.5, 0.0, 0.0)
        });
        var nc2 = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(17.5, 7.0, 0.0), new Point3d(17.5, 10.5, 0.0),
            new Point3d(18.2, 14.5, 0.0), new Point3d(20.5, 18.5, 0.0)
        });
        Point3d p1 = nc1.PointAtEnd;
        Point3d p2 = nc2.PointAtStart;
        double ang = -0.25 * Math.PI;
        Point3d pm = new Point3d(10.5 + 7.0 * Math.Cos(ang) + 0.09, 7.0 + 7.0 * Math.Sin(ang) - 0.09, 0.0);

        using (PolyCurve orig = MakePoly(nc1, new ArcCurve(new Arc(p1, pm, p2)), nc2))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 0, limitDev: true, devTol: 0.5, arcMode: 1, nurbsMode: 1))
        {
            Require(res is PolyCurve && !ReferenceEquals(res, orig), "NURBS-Arc-NURBS failed to refillet.");
            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                Require(segs.Count == 3 && segs[1] is ArcCurve, "Middle segment did not stay ArcCurve.");
                Require(api.AreAtContinuity(segs[0], true, segs[1], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct) &&
                        api.AreAtContinuity(segs[1], true, segs[2], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                    "NURBS-Arc-NURBS joints did not reach G1.");
            }
            finally { DisposeAll(segs); }
        }
    }

    // ==========================================================================
    // GROUP 2: POLYMORPHIC CURVEMATCHMATH MODES & DOFs
    // ==========================================================================

    private static void T05_LockModes_Respected(BoundApi api)
    {
        Point3d p0 = new Point3d(0, 0, 0);
        Point3d p1 = new Point3d(8, 0, 0);
        var lc = new LineCurve(p0, p1);
        var bez = NurbsCurve.Create(false, 5, new[]
        {
            p1, new Point3d(10, -0.05, 0), new Point3d(12, 1.5, 0),
            new Point3d(14, 4.0, 0), new Point3d(16, 6.0, 0), new Point3d(18, 7.0, 0)
        });

        using (PolyCurve orig = MakePoly(lc, bez))
        {
            // All locked -> must return identical reference
            Curve lockedAll = RunDefaultSolve(api, orig, continuityMode: 1, lineMode: 0, arcMode: 0, nurbsMode: 0);
            Require(ReferenceEquals(lockedAll, orig), "Expected unchanged reference when Line/Arc/NURBS are all Locked.");

            // Line locked (0), NURBS deform (2) -> Line must remain 100% untouched while NURBS matches Line at G2
            using (Curve res = RunDefaultSolve(api, orig, continuityMode: 1, lineMode: 0, arcMode: 0, nurbsMode: 2))
            {
                Require(res is PolyCurve && !ReferenceEquals(res, orig), "Expected NURBS side to deform to locked Line.");
                var segs = ExtractStandaloneSegs((PolyCurve)res);
                try
                {
                    Require(segs[0] is LineCurve outLine &&
                            outLine.PointAtStart.DistanceTo(p0) == 0.0 &&
                            outLine.PointAtEnd.DistanceTo(p1) == 0.0,
                        "Locked LineCurve was modified.");
                    Require(api.AreAtContinuity(segs[0], true, segs[1], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                        "NURBS did not reach G2 against locked LineCurve.");
                }
                finally { DisposeAll(segs); }
            }
        }
    }

    private static void T06_LineKeepAsLine_NurbsReachesG2(BoundApi api)
    {
        Point3d p0 = new Point3d(0, 0, 0);
        Point3d p1 = new Point3d(7, 0, 0);
        Point3d p2 = new Point3d(17, 10, 0);
        Point3d p3 = new Point3d(24, 10, 0);

        var bez = NurbsCurve.Create(false, 5, new[]
        {
            p1, new Point3d(9.0, -0.05, 0), new Point3d(11.0, 2.0, 0),
            new Point3d(13.0, 8.0, 0), new Point3d(15.0, 10.05, 0), p2
        });

        using (PolyCurve orig = MakePoly(new LineCurve(p0, p1), bez, new LineCurve(p2, p3)))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 1, lineMode: 1, nurbsMode: 2))
        {
            Require(res is PolyCurve && !ReferenceEquals(res, orig), "Expected Line-Bezier-Line to smooth.");
            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                Require(segs[0] is LineCurve && segs[2] is LineCurve, "Outer segments did not stay LineCurve.");
                Require(api.AreAtContinuity(segs[0], true, segs[1], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct) &&
                        api.AreAtContinuity(segs[1], true, segs[2], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                    "Line-Bezier-Line did not achieve true G2 at both joints.");
            }
            finally { DisposeAll(segs); }
        }
    }

    private static void T07_ArcConvertToNurbs_ReachesG2(BoundApi api)
    {
        Point3d p0 = new Point3d(0, 0, 0);
        Point3d p1 = new Point3d(10.1, 0, 0);
        Point3d p2 = new Point3d(18.0, 7.9, 0);
        Point3d p3 = new Point3d(18.0, 20.0, 0);
        double ang = -0.25 * Math.PI;
        Point3d pm = new Point3d(10.0 + 8.0 * Math.Cos(ang) + 0.05, 8.0 + 8.0 * Math.Sin(ang) - 0.05, 0.0);

        using (PolyCurve orig = MakePoly(new LineCurve(p0, p1), new ArcCurve(new Arc(p1, pm, p2)), new LineCurve(p2, p3)))
        {
            // With KeepAsLine (1) + KeepAsArc (1), G2Only (2) is geometrically impossible between a line and circular arc
            Curve resKeepPrim = RunDefaultSolve(api, orig, continuityMode: 2, lineMode: 1, arcMode: 1, nurbsMode: 2, incr: 0);
            Require(ReferenceEquals(resKeepPrim, orig), "Expected G2Only with KeepAsLine + KeepAsArc to skip cleanly.");

            // With ConvertToNURBS (2), the middle ArcCurve converts to a Degree-5+ NurbsCurve and hits G2 at both joints
            using (Curve res = RunDefaultSolve(api, orig, continuityMode: 2, lineMode: 2, arcMode: 2, nurbsMode: 2, incr: 0))
            {
                Require(res is PolyCurve && !ReferenceEquals(res, orig), "Expected G2Only with ConvertToNURBS to succeed.");
                var segs = ExtractStandaloneSegs((PolyCurve)res);
                try
                {
                    Require(segs.Count == 3 && segs[1] is NurbsCurve,
                        $"Expected middle ArcCurve to convert to NurbsCurve, got {segs[1].GetType().Name}.");
                    Require(api.AreAtContinuity(segs[0], true, segs[1], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct) &&
                            api.AreAtContinuity(segs[1], true, segs[2], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                        "Converted segments did not achieve G2 at both joints.");
                }
                finally { DisposeAll(segs); }
            }
        }
    }

    private static void T08_LowDegreeBezier_IncrAsNeededModes(BoundApi api)
    {
        PolyCurve BuildDeg2Pair()
        {
            // Same-concavity convex Degree-2 Beziers (~2.9° kink, 3 CVs each)
            var b1 = NurbsCurve.Create(false, 2, new[] { new Point3d(0, 0, 0), new Point3d(5, 0.2, 0), new Point3d(10, 2.2, 0) });
            var b2 = NurbsCurve.Create(false, 2, new[] { new Point3d(10, 2.2, 0), new Point3d(15, 4.5, 0), new Point3d(20, 9.0, 0) });
            return MakePoly(b1, b2);
        }

        PolyCurve BuildDeg3Pair()
        {
            // Same-concavity convex single-span Degree-3 Beziers (~2.3° kink, 4 CVs each < 5 CVs needed for G2 + Preserve G1)
            var b1 = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(0, 0, 0), new Point3d(3.5, 0.1, 0), new Point3d(7.0, 0.8, 0), new Point3d(10.0, 2.2, 0)
            });
            var b2 = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(10.0, 2.2, 0), new Point3d(13.0, 3.75, 0), new Point3d(16.5, 6.0, 0), new Point3d(20.0, 9.2, 0)
            });
            return MakePoly(b1, b2);
        }

        using (PolyCurve origDeg2 = BuildDeg2Pair())
        {
            // 8a. IncrAsNeeded = 2 (None): 3 CVs < 5 CVs needed -> skips cleanly
            Curve resNone = RunDefaultSolve(api, origDeg2, continuityMode: 2, incr: 2, presOpen: 2);
            Require(ReferenceEquals(resNone, origDeg2), "Expected Deg-2 G2Only with Incr=None to skip cleanly.");

            // 8b. IncrAsNeeded = 0 (Deg): elevates single-span Degree-2 -> Degree-4+ (SpanCount == 1, G-inf internally)
            using (Curve resDeg = RunDefaultSolve(api, origDeg2, continuityMode: 2, incr: 0, presInt: true, maxInt: 2, presOpen: 2))
            {
                Require(resDeg is PolyCurve && !ReferenceEquals(resDeg, origDeg2), "Incr=Deg failed to elevate Deg-2 Beziers.");
                var segs = ExtractStandaloneSegs((PolyCurve)resDeg);
                try
                {
                    Require(segs.Any(s => s is NurbsCurve nc && nc.SpanCount == 1 && nc.Degree >= 4),
                        "Expected single-span degree elevation to Degree >= 4.");
                    Require(api.AreAtContinuity(segs[0], true, segs[1], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                        "Incr=Deg did not achieve G2.");
                }
                finally { DisposeAll(segs); }
            }

            // 8c. IncrAsNeeded = 1 (SpanCt) on Degree-2:
            // Simple knots in Degree-2 only provide C^1 (G1) internal continuity, so PreserveInternalContinuity=true (G2)
            // must reject introducing an internal G1 curvature break, whereas PreserveInternalContinuity=false succeeds!
            Curve resSpanProtected = RunDefaultSolve(api, origDeg2, continuityMode: 2, incr: 1, presInt: true, maxInt: 2, presOpen: 2);
            Require(ReferenceEquals(resSpanProtected, origDeg2),
                "Expected Deg-2 SpanCt with PreserveInternalContinuity=true (G2) to reject internal G1 break.");

            using (Curve resSpanAllowDegrade = RunDefaultSolve(api, origDeg2, continuityMode: 2, incr: 1, presInt: false, maxInt: 2, presOpen: 2))
            {
                Require(resSpanAllowDegrade is PolyCurve && !ReferenceEquals(resSpanAllowDegrade, origDeg2),
                    "Incr=SpanCt with PreserveInternalContinuity=false failed on Deg-2 Beziers.");
                var segs = ExtractStandaloneSegs((PolyCurve)resSpanAllowDegrade);
                try
                {
                    Require(segs.Any(s => s is NurbsCurve nc && nc.Degree == 2 && nc.SpanCount > 1),
                        "Expected Degree-2 multi-span knot insertion.");
                    Require(api.AreAtContinuity(segs[0], true, segs[1], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                        "Deg-2 Incr=SpanCt (AllowDegrade) did not achieve G2.");
                }
                finally { DisposeAll(segs); }
            }
        }

        // 8d. IncrAsNeeded = 1 (SpanCt) on Degree-3 (4 CVs < 5 CVs) WITH PreserveInternalContinuity=true (G2):
        // Simple knots in Degree-3 provide C^2 (G2) continuity, so SpanCt preserves G2 internal continuity!
        using (PolyCurve origDeg3 = BuildDeg3Pair())
        {
            Curve resDeg3None = RunDefaultSolve(api, origDeg3, continuityMode: 2, incr: 2, presOpen: 2);
            Require(ReferenceEquals(resDeg3None, origDeg3), "Expected Deg-3 (4 CVs) G2Only with Incr=None to skip cleanly.");

            using (Curve resDeg3Span = RunDefaultSolve(api, origDeg3, continuityMode: 2, incr: 1, presInt: true, maxInt: 2, presOpen: 2))
            {
                Require(resDeg3Span is PolyCurve && !ReferenceEquals(resDeg3Span, origDeg3),
                    "Incr=SpanCt with PreserveInternalContinuity=true failed on Deg-3 Beziers.");
                var segs = ExtractStandaloneSegs((PolyCurve)resDeg3Span);
                try
                {
                    Require(segs.Any(s => s is NurbsCurve nc && nc.Degree == 3 && nc.SpanCount > 1),
                        "Expected Degree-3 multi-span knot insertion.");
                    Require(api.AreAtContinuity(segs[0], true, segs[1], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                        "Deg-3 Incr=SpanCt did not achieve G2.");
                }
                finally { DisposeAll(segs); }
            }
        }
    }

    private static void T09_NurbsExtendTrim_ExactPolynomialTrim(BoundApi api)
    {
        // Construct cubic Bezier whose tangent at t=0.82 points directly at pAnchor, then join full Bezier to Line(pEnd, pAnchor)
        var bez = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(0, 0, 0), new Point3d(4, 0, 0), new Point3d(8, 1.2, 0), new Point3d(12, 3.2, 0)
        });
        double tKiss = bez.Domain.ParameterAt(0.82);
        Point3d pKiss = bez.PointAt(tKiss);
        Vector3d tDir = bez.TangentAt(tKiss);
        tDir.Unitize();
        Point3d pAnchor = pKiss + 10.0 * tDir;
        Point3d pEndOrig = bez.PointAtEnd;

        using (PolyCurve orig = MakePoly(bez, new LineCurve(pEndOrig, pAnchor)))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 0, lineMode: 1, nurbsMode: 1, presOpen: 1))
        {
            Require(res is PolyCurve && !ReferenceEquals(res, orig), "NurbsMode=ExtendTrim + Line failed to solve.");
            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                Require(segs[0] is NurbsCurve ncOut && ncOut.Degree == 3 && ncOut.SpanCount == 1 && segs[1] is LineCurve,
                    "ExtendTrim altered NURBS degree/spans or lost LineCurve.");
                Require(api.AreAtContinuity(segs[0], true, segs[1], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                    "ExtendTrim + Line did not achieve G1.");
            }
            finally { DisposeAll(segs); }
        }
    }

    // ==========================================================================
    // GROUP 3: TOPOLOGICAL & CONTINUITY PRESERVATION INVARIANTS
    // ==========================================================================

    private static void T10_PreserveAdjacentG2_NoDegradation(BoundApi api)
    {
        var fullCubic = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(0, 0, 0), new Point3d(4, 7, 0), new Point3d(9, 7, 0), new Point3d(13, 3, 0)
        });
        double tMid = fullCubic.Domain.Mid;
        Curve s0 = fullCubic.Trim(fullCubic.Domain.T0, tMid);
        Curve s1 = fullCubic.Trim(tMid, fullCubic.Domain.T1);
        fullCubic.Dispose();

        Point3d pJ2 = s1.PointAtEnd;
        Vector3d t2 = s1.TangentAtEnd;
        t2.Unitize();
        t2.Rotate(RhinoMath.ToRadians(1.4), Vector3d.ZAxis);
        var s2 = NurbsCurve.Create(false, 4, new[]
        {
            pJ2, pJ2 + 2.5 * t2, pJ2 + 5.0 * t2 + new Vector3d(0, 1.2, 0),
            pJ2 + new Vector3d(7.5, 3.0, 0), pJ2 + new Vector3d(10.0, 4.0, 0)
        });

        using (PolyCurve orig = MakePoly(s0, s1, s2))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 0, incr: 0))
        {
            Require(res is PolyCurve && !ReferenceEquals(res, orig), "Expected Joint 2 to smooth.");
            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                Require(api.AreAtContinuity(segs[0], true, segs[1], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                    "Smoothing Joint 2 to G1 degraded already-G2 Joint 1!");
                Require(api.AreAtContinuity(segs[1], true, segs[2], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                    "Joint 2 did not achieve G1.");
            }
            finally { DisposeAll(segs); }
        }
    }

    private static void T11_IntentionalSharpKink_Protected(BoundApi api)
    {
        Point3d pSharp = new Point3d(8, 0, 0);
        var s0 = new LineCurve(new Point3d(0, 0, 0), pSharp);
        Vector3d dir35 = Vector3d.XAxis;
        dir35.Rotate(RhinoMath.ToRadians(35.0), Vector3d.ZAxis);
        Point3d pJ2 = pSharp + 8.0 * dir35;
        var s1 = new LineCurve(pSharp, pJ2);

        Vector3d dirNear = dir35;
        dirNear.Rotate(RhinoMath.ToRadians(1.3), Vector3d.ZAxis);
        var s2 = NurbsCurve.Create(false, 4, new[]
        {
            pJ2, pJ2 + 2.5 * dirNear, pJ2 + 5.0 * dirNear + new Vector3d(-0.5, 0.8, 0),
            pJ2 + 7.5 * dirNear + new Vector3d(-1.0, 1.5, 0), pJ2 + 10.0 * dirNear + new Vector3d(-1.5, 2.0, 0)
        });

        using (PolyCurve orig = MakePoly(s0, s1, s2))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 1, minKink: 5.0, lineMode: 1, nurbsMode: 2))
        {
            Require(res is PolyCurve && !ReferenceEquals(res, orig), "Expected near-tangent Joint 2 to heal.");
            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                Require(segs[0].PointAtEnd.DistanceTo(pSharp) <= 1e-8 && segs[1].PointAtStart.DistanceTo(pSharp) <= 1e-8,
                    "Intentional 35-deg sharp kink vertex moved.");
                double sharpAng = RhinoMath.ToDegrees(Vector3d.VectorAngle(segs[0].TangentAtEnd, segs[1].TangentAtStart));
                Require(sharpAng >= 30.0, $"Intentional sharp kink was smoothed ({sharpAng:F2} deg).");
                Require(api.AreAtContinuity(segs[1], true, segs[2], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                    "Smooth Joint 2 did not achieve G2.");
            }
            finally { DisposeAll(segs); }
        }
    }

    private static void T12_OpenEnds_PreserveTangency(BoundApi api)
    {
        var b1 = NurbsCurve.Create(false, 4, new[]
        {
            new Point3d(0, 0, 0), new Point3d(2.5, 2.0, 0), new Point3d(5.0, 3.5, 0),
            new Point3d(7.5, 4.0, 0), new Point3d(10.0, 4.1, 0)
        });
        var b2 = NurbsCurve.Create(false, 4, new[]
        {
            new Point3d(10.0, 4.1, 0), new Point3d(12.5, 4.05, 0), new Point3d(15.0, 5.0, 0),
            new Point3d(17.5, 7.0, 0), new Point3d(20.0, 10.0, 0)
        });

        using (PolyCurve orig = MakePoly(b1, b2))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 1, presOpen: 2))
        {
            Require(res != null && !ReferenceEquals(res, orig), "Expected open polycurve to smooth.");
            Require(orig.PointAtStart.DistanceTo(res.PointAtStart) <= 1e-8 &&
                    orig.PointAtEnd.DistanceTo(res.PointAtEnd) <= 1e-8,
                "Open endpoints moved under PreserveOpenEnds=2.");
            Require(RhinoMath.ToDegrees(Vector3d.VectorAngle(orig.TangentAtStart, res.TangentAtStart)) <= 1e-5 &&
                    RhinoMath.ToDegrees(Vector3d.VectorAngle(orig.TangentAtEnd, res.TangentAtEnd)) <= 1e-5,
                "Open end tangents rotated under PreserveOpenEnds=2.");
        }
    }

    private static void T13_MultiSpanNurbs_InternalContAndInflections(BoundApi api)
    {
        // Multi-span uniform cubic (C2 internal knots, convex = 0 inflections) + LineCurve at 1.1 deg kink
        var multi = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(0, 6, 0), new Point3d(2, 3, 0), new Point3d(5, 1, 0),
            new Point3d(8, 0.2, 0), new Point3d(11, 0.0, 0), new Point3d(14, 0.0, 0)
        });
        Vector3d lDir = new Vector3d(1.0, Math.Tan(RhinoMath.ToRadians(1.1)), 0.0);
        lDir.Unitize();
        var ln = new LineCurve(new Point3d(14, 0, 0), new Point3d(14, 0, 0) + 8.0 * lDir);

        using (PolyCurve orig = MakePoly(multi, ln))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 0, lineMode: 0, nurbsMode: 2, prevInf: true, presInt: true, maxInt: 2))
        {
            Require(res is PolyCurve && !ReferenceEquals(res, orig), "Multi-span NURBS failed to smooth against locked Line.");
            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                var nc = (NurbsCurve)segs[0];
                int infAfter = nc.InflectionPoints()?.Length ?? 0;
                Require(infAfter == 0, $"Expected 0 inflections with PreventExtraInflections=true, got {infAfter}.");
                double[] spans = nc.SpanVector();
                for (int k = 1; k < spans.Length - 1; k++)
                {
                    using (Curve left = nc.Trim(nc.Domain.T0, spans[k]))
                    using (Curve right = nc.Trim(spans[k], nc.Domain.T1))
                    {
                        Require(api.AreAtContinuity(left, true, right, false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                            $"Internal knot at t={spans[k]:F3} degraded below G2.");
                    }
                }
            }
            finally { DisposeAll(segs); }
        }
    }

    // ==========================================================================
    // GROUP 4: DEVIATION SANDBOXING & ZERO RESIDUAL MUTATION
    // ==========================================================================

    private static void T14_DevSandbox_ZeroResidualMutationOnReject(BoundApi api)
    {
        var b1 = NurbsCurve.Create(false, 2, new[] { new Point3d(0, 0, 0), new Point3d(5, 0, 0), new Point3d(10, 0, 0) });
        var b2 = NurbsCurve.Create(false, 2, new[] { new Point3d(10, 0, 0), new Point3d(15, 0.45, 0), new Point3d(20, 2.0, 0) });

        using (PolyCurve orig = MakePoly(b1, b2))
        {
            // Requires ~0.04 deviation; set tiny DevTol = 1e-4 with Incr=Deg so degree elevation is attempted internally
            Curve res = RunDefaultSolve(api, orig, continuityMode: 1, limitDev: true, devTol: 1e-4, incr: 0);
            Require(ReferenceEquals(res, orig), "Rejected solve did not return original unmodified PolyCurve reference.");

            var segs = ExtractStandaloneSegs(orig);
            try
            {
                Require(((NurbsCurve)segs[0]).Degree == 2 && ((NurbsCurve)segs[1]).Degree == 2,
                    "Residual degree elevation leaked onto input segments!");
            }
            finally { DisposeAll(segs); }
        }
    }

    private static void T15_DevSandbox_SelectiveJointAcceptance(BoundApi api)
    {
        var s0 = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(0, 0, 0), new Point3d(3, 0, 0), new Point3d(6, 0, 0), new Point3d(9, 0, 0)
        });
        Vector3d smallKink = Vector3d.XAxis;
        smallKink.Rotate(RhinoMath.ToRadians(0.25), Vector3d.ZAxis);
        var s1 = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(9, 0, 0), new Point3d(9, 0, 0) + 3.0 * smallKink,
            new Point3d(15, 1.0, 0), new Point3d(18, 2.0, 0)
        });
        var s2 = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(18, 2, 0), new Point3d(18, 5, 0), new Point3d(18, 8, 0), new Point3d(18, 11, 0)
        });
        Vector3d largeKink = Vector3d.YAxis;
        largeKink.Rotate(RhinoMath.ToRadians(3.8), Vector3d.ZAxis);
        var s3 = NurbsCurve.Create(false, 2, new[]
        {
            new Point3d(18, 11, 0), new Point3d(18, 11, 0) + 5.0 * largeKink, new Point3d(13, 20, 0)
        });

        using (PolyCurve orig = MakePoly(s0, s1, s2, s3))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 0, limitDev: true, devTol: 0.015, incr: 0))
        {
            Require(res is PolyCurve && !ReferenceEquals(res, orig), "Expected small kink Joint 1 to succeed selectively.");
            Require(api.GetMaxDev(orig, res) <= 0.0155, $"Selective sandbox exceeded DevTol: {api.GetMaxDev(orig, res):G}.");

            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                Require(api.AreAtContinuity(segs[0], true, segs[1], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                    "Small kink Joint 1 was not smoothed.");
                Require(segs[3] is NurbsCurve n3 && n3.Degree == 2,
                    "Rejected Joint 3 left residual degree elevation on Seg[3]!");
            }
            finally { DisposeAll(segs); }
        }
    }

    private static void T16_DevSandbox_NoCumulative2xDrift(BoundApi api)
    {
        // Middle segment Seg[1] is modified at Joint 1 AND Joint 2 under tight DevTol = 0.025
        var s0 = new LineCurve(new Point3d(0, 0, 0), new Point3d(6, 0, 0));
        var s1 = NurbsCurve.Create(false, 5, new[]
        {
            new Point3d(6, 0, 0),
            new Point3d(8, -0.04, 0),
            new Point3d(10, 0.5, 0),
            new Point3d(12, 1.5, 0),
            new Point3d(14, 2.04, 0),
            new Point3d(16, 2.0, 0)
        });
        var s2 = new LineCurve(new Point3d(16, 2, 0), new Point3d(22, 2, 0));

        const double tol = 0.025;
        using (PolyCurve orig = MakePoly(s0, s1, s2))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 0, limitDev: true, devTol: tol, lineMode: 0, nurbsMode: 2))
        {
            double dev = api.GetMaxDev(orig, res);
            Require(dev <= tol * 1.02, $"Middle segment drifted beyond 1x DevTol ({dev:G} > {tol:G}).");
        }
    }

    // ==========================================================================
    // GROUP 5: CLOSED POLYCURVES, SINGLE-SEG GUARD & POLYLINE PROVENANCE
    // ==========================================================================

    private static void T17_SingleSegmentClosedPolyCurve_NoCrash(BoundApi api)
    {
        var circleNurbs = new ArcCurve(new Circle(Point3d.Origin, 6.0)).ToNurbsCurve();
        var singleClosedPc = new PolyCurve();
        singleClosedPc.AppendSegment(circleNurbs);
        circleNurbs.Dispose();

        using (singleClosedPc)
        {
            Require(singleClosedPc.IsClosed && singleClosedPc.SegmentCount == 1, "Setup failed for 1-segment closed PolyCurve.");
            Curve res1 = RunDefaultSolve(api, singleClosedPc, continuityMode: 1);
            Curve res2 = api.SolveLegacy(singleClosedPc, 1, 5.0, DefaultAngleTolDeg, DefaultCurvTolPct, 0.01, true, true, false);
            Require(res1 != null && res1.IsValid && res1.IsClosed, "20-arg Solve failed on 1-segment closed PolyCurve.");
            Require(res2 != null && res2.IsValid && res2.IsClosed, "9-arg legacy Solve failed on 1-segment closed PolyCurve.");
        }
    }

    private static void T18_ClosedStadium_WrapAroundAndSeam(BoundApi api)
    {
        Point3d a0 = new Point3d(4.15, 0, 0);
        Point3d a1 = new Point3d(17.85, 0, 0);
        Point3d b0 = new Point3d(17.88, 12, 0);
        Point3d b1 = new Point3d(4.12, 12, 0);

        using (PolyCurve orig = MakePoly(
            new LineCurve(a0, a1),
            new ArcCurve(new Arc(a1, new Point3d(24.03, 6, 0), b0)),
            new LineCurve(b0, b1),
            new ArcCurve(new Arc(b1, new Point3d(-2.03, 6, 0), a0))))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 0, lineMode: 1, arcMode: 1))
        {
            Require(res is PolyCurve resPc && resPc.IsClosed && !ReferenceEquals(res, orig),
                "Closed stadium failed to smooth or lost closure.");
            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                Require(segs.Count == 4 &&
                        segs[0] is LineCurve && segs[1] is ArcCurve &&
                        segs[2] is LineCurve && segs[3] is ArcCurve,
                    "Closed stadium did not preserve alternating LineCurve/ArcCurve primitives.");

                for (int i = 0; i < 4; i++)
                {
                    int next = (i + 1) % 4;
                    Require(api.AreAtContinuity(segs[i], true, segs[next], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                        $"Closed stadium joint {i}->{next} failed G1 check.");
                }
            }
            finally { DisposeAll(segs); }
        }
    }

    private static void T19_ClosedBezierLoop_G2WrapAround(BoundApi api)
    {
        // Strictly convex 3-segment Degree-5 Bezier loop (~1.3° kinks at all 3 joints including seam 2->0)
        Point3d center = new Point3d(11.0, 9.0, 0.0);
        const double rad = 9.0;
        double[] angles = { RhinoMath.ToRadians(-90.0), RhinoMath.ToRadians(30.0), RhinoMath.ToRadians(150.0) };

        NurbsCurve ConvexSpan(int k)
        {
            double a0 = angles[k];
            double a1 = angles[(k + 1) % 3];
            if (a1 < a0) a1 += 2.0 * Math.PI;

            Point3d pS = center + rad * new Vector3d(Math.Cos(a0), Math.Sin(a0), 0.0);
            Point3d pE = center + rad * new Vector3d(Math.Cos(a1), Math.Sin(a1), 0.0);

            double angS = a0 + RhinoMath.ToRadians(0.65);
            double angE = a1 - RhinoMath.ToRadians(0.65);
            Vector3d tS = new Vector3d(-Math.Sin(angS), Math.Cos(angS), 0.0);
            Vector3d tE = new Vector3d(-Math.Sin(angE), Math.Cos(angE), 0.0);

            double handle = 0.22 * rad * (2.0 * Math.PI / 3.0);
            double aM1 = a0 + 0.36 * (a1 - a0);
            double aM2 = a0 + 0.64 * (a1 - a0);
            double rMid = (rad / Math.Cos(0.18 * (a1 - a0))) * 0.96;

            return NurbsCurve.Create(false, 5, new[]
            {
                pS,
                pS + handle * tS,
                center + rMid * new Vector3d(Math.Cos(aM1), Math.Sin(aM1), 0.0),
                center + rMid * new Vector3d(Math.Cos(aM2), Math.Sin(aM2), 0.0),
                pE - handle * tE,
                pE
            });
        }

        using (PolyCurve orig = MakePoly(ConvexSpan(0), ConvexSpan(1), ConvexSpan(2)))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 2, nurbsMode: 2, incr: 0))
        {
            Require(res is PolyCurve resPc && resPc.IsClosed && !ReferenceEquals(res, orig),
                "Closed Bezier loop failed G2 smoothing.");
            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                Require(segs.Count == 3, $"Expected 3 segments, got {segs.Count}.");
                for (int i = 0; i < 3; i++)
                {
                    int next = (i + 1) % 3;
                    Require(api.AreAtContinuity(segs[i], true, segs[next], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                        $"Closed Bezier loop joint {i}->{next} failed G2 check.");
                }
            }
            finally { DisposeAll(segs); }
        }
    }

    private static void T20_ChildPolylineCurve_ProvenancePreserved(BoundApi api)
    {
        var pl = new PolylineCurve(new[]
        {
            new Point3d(0, 8, 0), new Point3d(0, 0, 0),
            new Point3d(6, 0, 0), new Point3d(12, 2, 0)
        });
        Vector3d dir = new Point3d(12, 2, 0) - new Point3d(6, 0, 0);
        dir.Unitize();
        dir.Rotate(RhinoMath.ToRadians(1.3), Vector3d.ZAxis);
        var nc = NurbsCurve.Create(false, 4, new[]
        {
            new Point3d(12, 2, 0), new Point3d(12, 2, 0) + 2.5 * dir,
            new Point3d(17.0, 4.5, 0), new Point3d(19.5, 8.5, 0), new Point3d(21.0, 14.0, 0)
        });

        using (PolyCurve orig = MakePoly(pl, nc))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 1, lineMode: 1, nurbsMode: 2))
        {
            Require(res is PolyCurve resPc && !ReferenceEquals(res, orig), "Expected child Polyline + NURBS to smooth.");
            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                Require(segs.Count == 2 && segs[0] is PolylineCurve plc && plc.PointCount == 4,
                    $"Expected untouched child PolylineCurve to re-wrap into 1 PolylineCurve (total 2 segs), got {segs.Count} segs ({segs[0].GetType().Name}).");
                Require(api.AreAtContinuity(segs[0], true, segs[1], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                    "PolylineCurve -> NURBS joint did not reach G2.");
            }
            finally { DisposeAll(segs); }
        }
    }

    // ==========================================================================
    // GROUP 6: SIMPLIFYCRVLOGIC PIPELINE & MEMORY LIFETIME SAFETY
    // ==========================================================================

    private static void T21_SimplifyPipeline_LinesArcsAndRefillet(BoundApi api)
    {
        Point3d a0 = new Point3d(4.02, 0, 0);
        Point3d a1 = new Point3d(17.98, 0, 0);
        Point3d b0 = new Point3d(18.02, 12, 0);
        Point3d b1 = new Point3d(3.98, 12, 0);

        using (PolyCurve tempPc = MakePoly(
            new LineCurve(a0, a1).ToNurbsCurve(),
            new ArcCurve(new Arc(a1, new Point3d(24.02, 6, 0), b0)).ToNurbsCurve(),
            new LineCurve(b0, b1).ToNurbsCurve(),
            new ArcCurve(new Arc(b1, new Point3d(-2.02, 6, 0), a0)).ToNurbsCurve()))
        using (NurbsCurve inputNc = tempPc.ToNurbsCurve())
        {
            var res = api.ExecutePipeline(
                inputNc,
                distTol: 0.1,
                minKinkAngleDeg: 5.0,
                lineTol: 1e-4,
                arcBulgeTol: 0.05,
                minSegLen: 0.5,
                doSpansToLines: true,
                doSpansToArcs: true,
                doSmoothJoints: true,
                smoothJointsMode: 1,
                doSpansToBeziers: true,
                targetDegrees: new List<int> { 2, 3, 5 },
                doMakeUniform: true,
                knotSplitMode: 1,
                doPolylineOutput: true,
                smoothLineMode: 1,
                smoothArcMode: 1,
                smoothNurbsMode: 2,
                smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true,
                smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2,
                smoothPreserveOpenEnds: 2);

            using (Curve outCrv = res.ResultCurve)
            {
                Require(outCrv is PolyCurve outPc && outPc.IsClosed, "Expected closed PolyCurve from multi-span obround.");
                Require(res.MaxDev <= 0.1, $"Pipeline MaxDev {res.MaxDev:G} exceeded distTol 0.1.");

                var segs = ExtractStandaloneSegs((PolyCurve)outCrv);
                try
                {
                    Require(segs.Count == 4 &&
                            segs.Count(s => s is LineCurve) == 2 &&
                            segs.Count(s => s is ArcCurve) == 2,
                        "Pipeline did not produce 2 LineCurves + 2 ArcCurves.");

                    for (int i = 0; i < 4; i++)
                    {
                        int next = (i + 1) % 4;
                        Require(api.AreAtContinuity(segs[i], true, segs[next], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                            $"Simplified obround joint {i}->{next} not G1.");
                    }
                }
                finally { DisposeAll(segs); }
            }
        }
    }

    private static void T22_SimplifyPipeline_PolylineMergeToggle(BoundApi api)
    {
        Point3d p0 = new Point3d(0, 8, 0);
        Point3d p1 = new Point3d(0, 0, 0);
        Point3d p2 = new Point3d(8, 0, 0);
        Point3d p3 = new Point3d(14.08, 0, 0);
        Point3d p4 = new Point3d(20, 5.92, 0);
        double ang = -0.25 * Math.PI;
        Point3d pm = new Point3d(14 + 6 * Math.Cos(ang) + 0.04, 6 + 6 * Math.Sin(ang) - 0.04, 0);

        using (PolyCurve input = MakePoly(
            new LineCurve(p0, p1),
            new LineCurve(p1, p2),
            new LineCurve(p2, p3),
            new ArcCurve(new Arc(p3, pm, p4)),
            new LineCurve(p4, new Point3d(20, 14, 0))))
        {
            // Merge OFF -> 3 individual LineCurves + 1 ArcCurve + 1 LineCurve = 5 segments
            var rOff = api.ExecutePipeline(
                input, 0.2, 5.0, 1e-4, 0.05, 0.5,
                true, true, true, 0, false, new List<int> { 3 }, false, 0, false,
                1, 1, 2, 0, true, true, 2, 2);
            using (Curve cOff = rOff.ResultCurve)
            {
                Require(cOff is PolyCurve pcOff && pcOff.SegmentCount == 5,
                    $"Expected 5 segments with doPolylineOutput=false, got {(cOff as PolyCurve)?.SegmentCount ?? 1}.");
            }

            // Merge ON -> 1 PolylineCurve (3 linear spans) + 1 ArcCurve + 1 LineCurve = 3 segments
            var rOn = api.ExecutePipeline(
                input, 0.2, 5.0, 1e-4, 0.05, 0.5,
                true, true, true, 0, false, new List<int> { 3 }, false, 0, true,
                1, 1, 2, 0, true, true, 2, 2);
            using (Curve cOn = rOn.ResultCurve)
            {
                Require(cOn is PolyCurve pcOn && pcOn.SegmentCount == 3,
                    $"Expected 3 segments with doPolylineOutput=true, got {(cOn as PolyCurve)?.SegmentCount ?? 1}.");
                using (Curve first = ((PolyCurve)cOn).SegmentCurve(0).DuplicateCurve())
                {
                    Require(first is PolylineCurve, $"Expected first segment to be merged PolylineCurve, got {first.GetType().Name}.");
                }
            }
        }
    }

    private static void T23_SimplifyPipeline_PerJointGlobalBudget(BoundApi api)
    {
        var s0 = new LineCurve(new Point3d(0, 0, 0), new Point3d(9, 0, 0));
        Vector3d smallKink = Vector3d.XAxis;
        smallKink.Rotate(RhinoMath.ToRadians(0.25), Vector3d.ZAxis);
        var s1 = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(9, 0, 0), new Point3d(9, 0, 0) + 3.0 * smallKink,
            new Point3d(15, 1.0, 0), new Point3d(18, 2.0, 0)
        });
        var s2 = new LineCurve(new Point3d(18, 2, 0), new Point3d(18, 11, 0));
        Vector3d bigKink = Vector3d.YAxis;
        bigKink.Rotate(RhinoMath.ToRadians(3.9), Vector3d.ZAxis);
        var s3 = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(18, 11, 0), new Point3d(18, 11, 0) + 5.0 * bigKink,
            new Point3d(14, 18, 0), new Point3d(9, 21, 0)
        });

        const double budget = 0.02;
        using (PolyCurve input = MakePoly(s0, s1, s2, s3))
        {
            var res = api.ExecutePipeline(
                input, budget, 5.0, 1e-4, 0.05, 0.5,
                true, true, true, 0, false, new List<int> { 3 }, false, 0, false,
                1, 1, 2, 0, true, true, 2, 2);

            using (Curve outCrv = res.ResultCurve)
            {
                Require(outCrv is PolyCurve, "Expected PolyCurve result.");
                double actualDev = api.GetMaxDev(input, outCrv);
                Require(actualDev <= budget * 1.02, $"Global pipeline budget violated: {actualDev:G} > {budget:G}.");

                var segs = ExtractStandaloneSegs((PolyCurve)outCrv);
                try
                {
                    Require(api.AreAtContinuity(segs[0], true, segs[1], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                        "In-budget Joint 1 was discarded instead of smoothed selectively!");
                }
                finally { DisposeAll(segs); }
            }
        }
    }

    private static void T24_RepeatedPipeline_GC_NoObjectDisposed(BoundApi api)
    {
        // Regression test for parent-child SegmentCurve disposal / ObjectDisposedException
        Point3d p0 = new Point3d(0, 0, 0);
        Point3d p1 = new Point3d(10.05, 0, 0);
        Point3d p2 = new Point3d(18, 7.95, 0);
        Point3d p3 = new Point3d(18, 18, 0);
        double ang = -0.25 * Math.PI;
        Point3d pm = new Point3d(10 + 8 * Math.Cos(ang) + 0.03, 8 + 8 * Math.Sin(ang) - 0.03, 0);

        Curve[] testInputs =
        {
            MakePoly(new LineCurve(p0, p1), new ArcCurve(new Arc(p1, pm, p2)), new LineCurve(p2, p3)),
            new LineCurve(new Point3d(0, 0, 0), new Point3d(12, 0, 0)).ToNurbsCurve(),
            MakePoly(new LineCurve(new Point3d(0, 0, 0), new Point3d(5, 0, 0)), new LineCurve(new Point3d(5, 0, 0), new Point3d(5, 5, 0)))
        };

        try
        {
            foreach (Curve inp in testInputs)
            {
                for (int pass = 0; pass < 4; pass++)
                {
                    bool mergePl = (pass % 2) == 0;
                    int splitMode = pass % 3;
                    var res = api.ExecutePipeline(
                        inp, 0.25, 5.0, 1e-4, 0.05, 0.5,
                        true, true, true, 1, true, new List<int> { 2, 3, 5 }, true, splitMode, mergePl,
                        1, 1, 2, 0, true, true, 2, 2);

                    GC.Collect();
                    GC.WaitForPendingFinalizers();

                    using (Curve outCrv = res.ResultCurve)
                    using (Curve dup = outCrv.DuplicateCurve())
                    {
                        Require(dup != null && dup.IsValid && dup.GetLength() > 0.0,
                            "Returned ResultCurve became invalid or disposed after GC!");
                    }
                }
            }
        }
        finally
        {
            DisposeAll(testInputs);
        }
    }
    // ==========================================================================
    // GROUP 7: PASS 1 ALIGNMENT, CONIC/ARC PROTECTION, & UNIT-SYSTEM SYNC
    // ==========================================================================

    private static void T25_SimplifyPipeline_DecoupledFromLineTolByRatio(BoundApi api)
    {
        Require(api.LineOptionsType != null, "ConvertToLineOptions type not found.");
        PropertyInfo piByRatio = api.LineOptionsType.GetProperty("TolByRatio", BindingFlags.Public | BindingFlags.Static);
        PropertyInfo piRatio = api.LineOptionsType.GetProperty("TolRatio", BindingFlags.Public | BindingFlags.Static);
        Require(piByRatio != null && piRatio != null, "ConvertToLineOptions TolByRatio/TolRatio properties not found.");

        object origByRatio = piByRatio.GetValue(null);
        object origRatio = piRatio.GetValue(null);

        try
        {
            // Set an impossibly strict ratio (1e12) in ConvertToLineOptions to confirm SimplifyCrvLogic ignores it
            piByRatio.SetValue(null, true);
            piRatio.SetValue(null, 1e12);

            using (var nearLinear = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(0, 0, 0), new Point3d(4, 0.002, 0),
                new Point3d(8, -0.002, 0), new Point3d(12, 0, 0)
            }))
            {
                var res = api.ExecutePipeline(
                    nearLinear, 0.05, 5.0, lineTol: 0.01, arcBulgeTol: 0.05, minSegLen: 0.5,
                    doSpansToLines: true, doSpansToArcs: false, doSmoothJoints: false, smoothJointsMode: 1,
                    doSpansToBeziers: false, targetDegrees: new List<int> { 3 }, doMakeUniform: false,
                    knotSplitMode: 0, doPolylineOutput: false,
                    smoothLineMode: 1, smoothArcMode: 1, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                    smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                    smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2);

                using (Curve outCrv = res.ResultCurve)
                {
                    Require(outCrv is LineCurve,
                        $"Expected LineCurve using explicit lineTol=0.01 despite ConvertToLineOptions.TolByRatio=true, got {outCrv?.GetType().Name ?? "Null"}.");
                }
            }
        }
        finally
        {
            piByRatio.SetValue(null, origByRatio);
            piRatio.SetValue(null, origRatio);
        }
    }

    private static void T26_SimplifyPipeline_NonRationalAndOtherConics(BoundApi api)
    {
        Require(api.ExecutePipeline30 != null, "30-parameter ExecutePipeline overload not found — rebuild Pass 1.");

        var bezDegs = new List<int> { 2, 3, 5 };
        var uniDegs = new List<int> { 3, 5 };

        // 26a. Quarter elliptical rational NURBS span (semi-axes 12 x 6)
        using (NurbsCurve fullEll = new Ellipse(Plane.WorldXY, 12.0, 6.0).ToNurbsCurve())
        using (Curve ellArc = fullEll.Trim(fullEll.Domain.T0, fullEll.Domain.ParameterAt(0.25)))
        {
            Require(ellArc is NurbsCurve enc && enc.IsRational && ellArc.IsEllipse(RhinoMath.ZeroTolerance),
                "Setup failed for rational elliptical arc.");

            // With PreserveOtherRationalConics = true -> preserved untouched as rational ellipse
            var kept = api.ExecutePipeline30(
                ellArc, 0.25, 5.0, 1e-4, 0.05, 0.5,
                false, false, false, 1,
                true, bezDegs, true, 0, false,
                1, 1, 2, 0, true, true, 2, 2,
                uniDegs, 0,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: true);

            using (Curve cKept = kept.ResultCurve)
            {
                Require(cKept is NurbsCurve ncKept && ncKept.IsRational && cKept.IsEllipse(RhinoMath.ZeroTolerance),
                    "PreserveOtherRationalConics=true failed to protect rational elliptical arc.");
            }

            // With PreserveOtherRationalConics = false & ConvertToNonrational = true -> converts to polynomial Bezier
            var conv = api.ExecutePipeline30(
                ellArc, 0.25, 5.0, 1e-4, 0.05, 0.5,
                false, false, false, 1,
                true, bezDegs, true, 0, false,
                1, 1, 2, 0, true, true, 2, 2,
                uniDegs, 0,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: false);

            using (Curve cConv = conv.ResultCurve)
            {
                Require(cConv is NurbsCurve ncConv && !ncConv.IsRational && ncConv.SpanCount == 1,
                    $"Expected non-rational Bezier when PreserveOtherRationalConics=false, got IsRational={(cConv as NurbsCurve)?.IsRational}.");
            }
        }

        // 26b. Freeform non-conic rational cubic Bezier: ConvertToNonrational=false vs true
        using (var ratFree = new NurbsCurve(3, true, 4, 4))
        {
            ratFree.Knots.CreateUniformKnots(1.0);
            ratFree.Points.SetPoint(0, new Point3d(0, 0, 0), 1.0);
            ratFree.Points.SetPoint(1, new Point3d(3, 5, 0), 1.8);
            ratFree.Points.SetPoint(2, new Point3d(8, -2, 0), 0.75);
            ratFree.Points.SetPoint(3, new Point3d(12, 3, 0), 1.0);

            var keepRat = api.ExecutePipeline30(
                ratFree, 0.5, 5.0, 1e-4, 0.05, 0.5,
                false, false, false, 1,
                true, new List<int> { 3, 5 }, true, 0, false,
                1, 1, 2, 0, true, true, 2, 2,
                uniDegs, 0,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: false, preserveArcShapedCurves: true, preserveOtherRationalConics: true);

            using (Curve cRat = keepRat.ResultCurve)
            {
                Require(cRat is NurbsCurve ncRat && ncRat.IsRational,
                    "ConvertToNonrational=false unexpectedly stripped rational weights on single-span cubic.");
            }

            var makePoly = api.ExecutePipeline30(
                ratFree, 0.5, 5.0, 1e-4, 0.05, 0.5,
                false, false, false, 1,
                true, new List<int> { 3, 5 }, true, 0, false,
                1, 1, 2, 0, true, true, 2, 2,
                uniDegs, 0,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: true);

            using (Curve cPoly = makePoly.ResultCurve)
            {
                Require(cPoly is NurbsCurve ncPoly && !ncPoly.IsRational,
                    "ConvertToNonrational=true failed to convert freeform rational cubic to polynomial NURBS.");
            }
        }
    }

    private static void T27_SimplifyPipeline_PreserveArcShapedCurves(BoundApi api)
    {
        Require(api.ExecutePipeline30 != null, "30-parameter ExecutePipeline overload not found — rebuild Pass 1.");

        var bezDegs = new List<int> { 2, 3, 5 };
        var uniDegs = new List<int> { 3, 5 };

        // Exact 90-degree rational NURBS circular arc with Convert spans to arcs = OFF
        using (NurbsCurve arcNurbs = new Arc(Plane.WorldXY, 10.0, 0.5 * Math.PI).ToNurbsCurve())
        {
            var preserved = api.ExecutePipeline30(
                arcNurbs, 0.25, 5.0, 1e-4, 0.05, 0.5,
                doSpansToLines: false, doSpansToArcs: false, doSmoothJoints: false, smoothJointsMode: 1,
                doSpansToBeziers: true, targetDegrees: bezDegs, doMakeUniform: true,
                knotSplitMode: 0, doPolylineOutput: false,
                smoothLineMode: 1, smoothArcMode: 1, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 0,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: false);

            using (Curve cPres = preserved.ResultCurve)
            {
                Require(cPres is NurbsCurve ncPres && ncPres.IsRational && cPres.IsArc(RhinoMath.ZeroTolerance),
                    "PreserveArcShapedCurves=true failed to protect arc-shaped NurbsCurve when ConvertArcs=false.");
            }

            var converted = api.ExecutePipeline30(
                arcNurbs, 0.25, 5.0, 1e-4, 0.05, 0.5,
                doSpansToLines: false, doSpansToArcs: false, doSmoothJoints: false, smoothJointsMode: 1,
                doSpansToBeziers: true, targetDegrees: bezDegs, doMakeUniform: true,
                knotSplitMode: 0, doPolylineOutput: false,
                smoothLineMode: 1, smoothArcMode: 1, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 0,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: false, preserveOtherRationalConics: true);

            using (Curve cConv = converted.ResultCurve)
            {
                Require(cConv is NurbsCurve ncConv && !ncConv.IsRational && ncConv.SpanCount == 1,
                    "PreserveArcShapedCurves=false failed to allow Bezier conversion of arc-shaped NurbsCurve.");
            }

            // When convertToNonrational is false, arc-shaped curves must be automatically preserved even if preserveArcShapedCurves=false is passed
            var autoPresArc = api.ExecutePipeline30(
                arcNurbs, 0.25, 5.0, 1e-4, 0.05, 0.5,
                doSpansToLines: false, doSpansToArcs: false, doSmoothJoints: false, smoothJointsMode: 1,
                doSpansToBeziers: true, targetDegrees: bezDegs, doMakeUniform: true,
                knotSplitMode: 0, doPolylineOutput: false,
                smoothLineMode: 1, smoothArcMode: 1, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 0,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: false, preserveArcShapedCurves: false, preserveOtherRationalConics: false);

            using (Curve cAutoArc = autoPresArc.ResultCurve)
            {
                Require(cAutoArc is NurbsCurve ncAutoArc && ncAutoArc.IsRational && cAutoArc.IsArc(RhinoMath.ZeroTolerance),
                    "convertToNonrational=false did not automatically preserve arc-shaped NurbsCurve.");
            }
        }
    }

    private static void T28_Options_CrossDocumentUnitScalingAndReset(BoundApi api)
    {
        Require(api.SimplifyOptionsType != null && api.SmoothOptionsType != null,
            "SimplifyCrvOptions or SmoothCrvJointsOptions type not found.");

        Type tSimp = api.SimplifyOptionsType;
        object GetProp(Type t, string name) => t.GetProperty(name, BindingFlags.Public | BindingFlags.Static).GetValue(null);
        void SetProp(Type t, string name, object val) => t.GetProperty(name, BindingFlags.Public | BindingFlags.Static).SetValue(null, val);

        var propNames = new[]
        {
            "LastUnitSystem", "LastMetersPerUnit", "DistanceTolerance", "LineDistanceTolerance",
            "ArcBulgeTolerance", "MinSegmentLength", "ConvertToNonrational",
            "PreserveArcShapedCurves", "PreserveOtherRationalConics", "DuplicateAttributes"
        };
        var snapshot = new Dictionary<string, object>();
        foreach (string p in propNames)
            snapshot[p] = GetProp(tSimp, p);

        MethodInfo miSync = tSimp.GetMethod("EnsureDefaultsAndSyncUnits", BindingFlags.Public | BindingFlags.Static);
        MethodInfo miReset = tSimp.GetMethod("ResetToDefaults", BindingFlags.Public | BindingFlags.Static);
        Require(miSync != null && miReset != null, "EnsureDefaultsAndSyncUnits / ResetToDefaults not found on SimplifyCrvOptions.");

        try
        {
            // Simulate tolerances previously saved in Meters (1.0 m/unit) vs active document units
            RhinoDoc doc = RhinoDoc.ActiveDoc;
            UnitSystem curUnits = doc != null ? doc.ModelUnitSystem : UnitSystem.Millimeters;
            UnitSystem simulatedPrev = curUnits == UnitSystem.Meters ? UnitSystem.Millimeters : UnitSystem.Meters;
            double expectedScale = RhinoMath.UnitScale(simulatedPrev, curUnits);

            SetProp(tSimp, "LastUnitSystem", simulatedPrev);
            SetProp(tSimp, "LastMetersPerUnit", RhinoMath.UnitScale(simulatedPrev, UnitSystem.Meters));
            SetProp(tSimp, "DistanceTolerance", 0.5);

            bool rescaled = (bool)miSync.Invoke(null, new object[] { doc });
            double scaledDist = (double)GetProp(tSimp, "DistanceTolerance");

            if (curUnits != UnitSystem.None && curUnits != UnitSystem.Unset)
            {
                Require(rescaled && Math.Abs(scaledDist - 0.5 * expectedScale) <= 1e-9 * Math.Max(1.0, expectedScale),
                    $"Expected DistanceTolerance 0.5 to scale by {expectedScale:G} to {0.5 * expectedScale:G}, got {scaledDist:G}.");
            }

            SetProp(tSimp, "ConvertToNonrational", false);
            SetProp(tSimp, "PreserveArcShapedCurves", false);
            SetProp(tSimp, "PreserveOtherRationalConics", false);
            SetProp(tSimp, "DuplicateAttributes", false);

            miReset.Invoke(null, new object[] { doc });

            Require((bool)GetProp(tSimp, "ConvertToNonrational") &&
                    (bool)GetProp(tSimp, "PreserveArcShapedCurves") &&
                    (bool)GetProp(tSimp, "PreserveOtherRationalConics") &&
                    (bool)GetProp(tSimp, "DuplicateAttributes"),
                "ResetToDefaults did not restore new boolean option defaults.");
        }
        finally
        {
            foreach (var kvp in snapshot)
                SetProp(tSimp, kvp.Key, kvp.Value);
        }
    }
    // ==========================================================================
    // GROUP 8: PASS 2 VIEWPORT DIAGNOSTIC OVERLAYS
    // ==========================================================================

    private static void T29_OverlayHelper_MaxDevLocationAndPinFiltering(BoundApi api)
    {
        Require(api.OverlayHelperType != null && api.PinModeEnumType != null,
            "CurvePreviewOverlayHelper / ContinuityPinMode not found — rebuild Pass 2.");

        MethodInfo miFindDev = api.OverlayHelperType.GetMethod("TryFindPairMaxDeviation", BindingFlags.Public | BindingFlags.Static);
        MethodInfo miPins = api.OverlayHelperType.GetMethod("CollectContinuityPins", BindingFlags.Public | BindingFlags.Static);
        Require(miFindDev != null && miPins != null, "Overlay helper methods not found.");

        // 29a. Verify exact 3D MaxDev callout location on a refilleted Line-Arc-Line corner
        Point3d p0 = new Point3d(0, 0, 0);
        Point3d p1 = new Point3d(10.20, 0, 0);
        Point3d p2 = new Point3d(18.0, 7.78, 0);
        Point3d p3 = new Point3d(18.0, 20.0, 0);
        double ang = -0.25 * Math.PI;
        Point3d pm = new Point3d(10.0 + 8.0 * Math.Cos(ang) + 0.12, 8.0 + 8.0 * Math.Sin(ang) - 0.12, 0.0);

        using (PolyCurve orig = MakePoly(new LineCurve(p0, p1), new ArcCurve(new Arc(p1, pm, p2)), new LineCurve(p2, p3)))
        using (Curve solved = RunDefaultSolve(api, orig, continuityMode: 0, limitDev: true, devTol: 0.5, lineMode: 1, arcMode: 1))
        {
            object[] args = { orig, solved, 1e-4, 0.0, Point3d.Unset, Point3d.Unset };
            bool found = (bool)miFindDev.Invoke(null, args);
            double locDev = (double)args[3];
            Point3d ptOrig = (Point3d)args[4];
            Point3d ptPrev = (Point3d)args[5];

            Require(found && locDev > 1e-4 && ptOrig.IsValid && ptPrev.IsValid,
                "TryFindPairMaxDeviation failed to locate deviation vector on refilleted corner.");
            Require(Math.Abs(ptOrig.DistanceTo(ptPrev) - locDev) <= 1e-8,
                $"Callout vector length {ptOrig.DistanceTo(ptPrev):G} did not match reported deviation {locDev:G}.");

            orig.ClosestPoint(ptOrig, out double tO);
            solved.ClosestPoint(ptPrev, out double tP);
            Require(orig.PointAt(tO).DistanceTo(ptOrig) <= 1e-7 && solved.PointAt(tP).DistanceTo(ptPrev) <= 1e-7,
                "Callout endpoints do not lie on original and preview curves.");
        }

        // 29b. Verify ContinuityPinMode filtering (All vs UnmetOrFallback vs Off)
        // Build 5-segment PolyCurve with 4 joints:
        //   Joint 0->1: Intentional 90-deg corner (G0, >= 5 deg MinKink)
        //   Joint 1->2: Unsmoothed 0.35-deg micro-kink (G0, < 5 deg MinKink AND < 1 deg doc angle tol!)
        //   Joint 2->3: Exact Line->Arc tangent fillet (G1 fallback when target is G2)
        //   Joint 3->4: Exact Arc->Deg5 Bezier G2 match (G2)
        var s0 = new LineCurve(new Point3d(0, 8, 0), new Point3d(0, 0, 0));
        var s1 = new LineCurve(new Point3d(0, 0, 0), new Point3d(8, 0, 0));

        Vector3d microDir = Vector3d.XAxis;
        microDir.Rotate(RhinoMath.ToRadians(0.35), Vector3d.ZAxis);
        Point3d j2 = new Point3d(8, 0, 0) + 6.0 * microDir;
        var s2 = new LineCurve(new Point3d(8, 0, 0), j2);

        Vector3d perpLeft = new Vector3d(-microDir.Y, microDir.X, 0.0);
        Point3d arcCtr = j2 + 5.0 * perpLeft;
        Point3d j3 = arcCtr - 5.0 * microDir + 5.0 * perpLeft; // 90-deg CCW sweep from (j2 - arcCtr) = -5*perpLeft -> +5*microDir
        // Exact 90-deg arc tangent to s2 at j2:
        Arc exactArc = new Arc(j2, microDir, arcCtr + 5.0 * microDir);
        var s3 = new ArcCurve(exactArc);

        // Degree-5 Bezier starting at s3.PointAtEnd with exact G2 match to s3 (curvature = 1/5)
        Point3d pStart4 = s3.PointAtEnd;
        Vector3d tStart4 = s3.TangentAtEnd;
        tStart4.Unitize();
        Vector3d kStart4 = s3.CurvatureAt(s3.Domain.T1);
        double h = 1.5;
        Point3d c0 = pStart4;
        Point3d c1 = pStart4 + h * tStart4;
        Point3d c2 = pStart4 + (2.0 * h) * tStart4 + (1.25 * h * h) * kStart4;
        Point3d c3 = c2 + 1.5 * tStart4;
        Point3d c4 = c3 + 1.5 * tStart4;
        Point3d c5 = c4 + 1.5 * tStart4;
        var s4 = NurbsCurve.Create(false, 5, new[] { c0, c1, c2, c3, c4, c5 });

        using (PolyCurve mixedPc = MakePoly(s0, s1, s2, s3, s4))
        {
            var listArg = new List<Curve> { mixedPc };
            object modeAll = Enum.Parse(api.PinModeEnumType, "All");
            object modeUnmet = Enum.Parse(api.PinModeEnumType, "UnmetOrFallback");
            object modeOff = Enum.Parse(api.PinModeEnumType, "Off");

            int CountPins(object mode, int targetLvl)
            {
                var resList = (System.Collections.ICollection)miPins.Invoke(
                    null, new object[] { listArg, mode, targetLvl, 5.0, 1e-3, 1.0, 2.0, 5.0 });
                return resList.Count;
            }

            int cntAll = CountPins(modeAll, 2);
            int cntUnmetG2 = CountPins(modeUnmet, 2);
            int cntUnmetG1 = CountPins(modeUnmet, 1);
            int cntOff = CountPins(modeOff, 2);

            Require(cntAll == 4, $"Expected 4 pins in All mode, got {cntAll}.");
            Require(cntUnmetG2 == 2, $"Expected 2 pins (0.35-deg G0 + G1 fallback) in UnmetOrFallback(G2), got {cntUnmetG2}.");
            Require(cntUnmetG1 == 1, $"Expected 1 pin (0.35-deg G0) in UnmetOrFallback(G1), got {cntUnmetG1}.");
            Require(cntOff == 0, $"Expected 0 pins in Off mode, got {cntOff}.");
        }
    }
    // ==========================================================================
    // GROUP 9: PASS 3 G3 CONTINUITY, MULTI-CURVE CHAINING, SLIVER ABSORPTION & PLANARITY LOCK
    // ==========================================================================

    private static (Vector3d UnitTan, Vector3d CurvVec, Vector3d JerkPerp) EvalIntrinsicG3(Curve crv, bool atT1)
    {
        double t = atT1 ? crv.Domain.T1 : crv.Domain.T0;
        CurveEvaluationSide side = atT1 ? CurveEvaluationSide.Below : CurveEvaluationSide.Above;
        Vector3d[] d = crv.DerivativeAt(t, 3, side);
        Vector3d r1 = d[1];
        Vector3d r2 = d.Length > 2 ? d[2] : Vector3d.Zero;
        Vector3d r3 = d.Length > 3 ? d[3] : Vector3d.Zero;

        double v = r1.Length;
        Vector3d uT = r1 / v;
        double vp = r2 * uT;
        Vector3d k = (r2 - vp * uT) / (v * v);
        k -= (k * uT) * uT;

        Vector3d r3p = r3 - (r3 * uT) * uT;
        Vector3d jp = (r3p - (3.0 * v * vp) * k) / (v * v * v);
        jp -= (jp * uT) * uT;
        return (uT, k, jp);
    }

    private static void T30_G3Continuity_LineBezierAnd3DRationalNurbs(BoundApi api)
    {
        // 30a. Line - Degree-5 S-Bezier - Line smoothed at G3Only (continuityMode = 4, incr = Deg -> elevates to Deg 7)
        Point3d p0 = new Point3d(0, 0, 0);
        Point3d p1 = new Point3d(7, 0, 0);
        Point3d p2 = new Point3d(17, 10, 0);
        Point3d p3 = new Point3d(24, 10, 0);

        var bez = NurbsCurve.Create(false, 5, new[]
        {
            p1, new Point3d(9.0, -0.05, 0), new Point3d(11.0, 2.0, 0),
            new Point3d(13.0, 8.0, 0), new Point3d(15.0, 10.05, 0), p2
        });

        using (PolyCurve orig = MakePoly(new LineCurve(p0, p1), bez, new LineCurve(p2, p3)))
        using (Curve res = RunDefaultSolve(api, orig, continuityMode: 4, lineMode: 1, nurbsMode: 2, incr: 0))
        {
            Require(res is PolyCurve && !ReferenceEquals(res, orig), "Line-Bezier-Line failed to solve at G3Only.");
            var segs = ExtractStandaloneSegs((PolyCurve)res);
            try
            {
                Require(segs.Count == 3 && segs[0] is LineCurve && segs[1] is NurbsCurve midNc && midNc.Degree >= 7 && segs[2] is LineCurve,
                    "Expected LineCurve - Degree>=7 NurbsCurve - LineCurve for double-ended G3.");
                Require(api.AreAtContinuity(segs[0], true, segs[1], false, 3, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct) &&
                        api.AreAtContinuity(segs[1], true, segs[2], false, 3, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                    "Line-Bezier-Line did not reach G3 continuity at both joints.");

                var g3Start = EvalIntrinsicG3(segs[1], atT1: false);
                var g3End = EvalIntrinsicG3(segs[1], atT1: true);
                Require(g3Start.CurvVec.Length <= 1e-8 && g3Start.JerkPerp.Length <= 1e-8 &&
                        g3End.CurvVec.Length <= 1e-8 && g3End.JerkPerp.Length <= 1e-8,
                    "Bezier G3 boundary curvature or d(kappa)/ds against LineCurves was non-zero.");
            }
            finally { DisposeAll(segs); }
        }

        // 30b. Non-planar 3D Rational NURBS pair at G3Only (continuityMode = 4) + OpenEnds = G3 (preserveOpenEnds = 4)
        var ratA = new NurbsCurve(3, true, 6, 6);
        ratA.Knots.CreateUniformKnots(1.0);
        ratA.Points.SetPoint(0, new Point3d(0, 0, 0), 1.0);
        ratA.Points.SetPoint(1, new Point3d(2, 1.5, 0.4), 1.25);
        ratA.Points.SetPoint(2, new Point3d(4.5, 2.8, 1.1), 0.85);
        ratA.Points.SetPoint(3, new Point3d(7.0, 3.6, 1.8), 1.15);
        ratA.Points.SetPoint(4, new Point3d(9.5, 4.0, 2.2), 0.92);
        ratA.Points.SetPoint(5, new Point3d(12.0, 4.2, 2.5), 1.0);

        var ratB = new NurbsCurve(3, true, 6, 6);
        ratB.Knots.CreateUniformKnots(1.0);
        ratB.Points.SetPoint(0, new Point3d(12.0, 4.2, 2.5), 1.0);
        ratB.Points.SetPoint(1, new Point3d(14.5, 4.35, 2.85), 1.18);
        ratB.Points.SetPoint(2, new Point3d(17.0, 5.1, 3.5), 0.88);
        ratB.Points.SetPoint(3, new Point3d(19.5, 6.4, 4.0), 1.12);
        ratB.Points.SetPoint(4, new Point3d(22.0, 8.2, 4.3), 0.95);
        ratB.Points.SetPoint(5, new Point3d(24.5, 10.5, 4.5), 1.0);

        var origStartG3 = EvalIntrinsicG3(ratA, atT1: false);
        var origEndG3 = EvalIntrinsicG3(ratB, atT1: true);

        using (PolyCurve orig3d = MakePoly(ratA, ratB))
        using (Curve res3d = RunDefaultSolve(api, orig3d, continuityMode: 4, nurbsMode: 2, incr: 0, presOpen: 4))
        {
            Require(res3d is PolyCurve && !ReferenceEquals(res3d, orig3d), "3D rational NURBS pair failed G3Only solve.");
            var segs = ExtractStandaloneSegs((PolyCurve)res3d);
            try
            {
                var jA = EvalIntrinsicG3(segs[0], atT1: true);
                var jB = EvalIntrinsicG3(segs[1], atT1: false);
                Require((jA.UnitTan - jB.UnitTan).Length <= 1e-7 &&
                        (jA.CurvVec - jB.CurvVec).Length <= 1e-7 &&
                        (jA.JerkPerp - jB.JerkPerp).Length <= 1e-6,
                    $"3D rational G3 joint mismatch: dT={(jA.UnitTan - jB.UnitTan).Length:E2}, dK={(jA.CurvVec - jB.CurvVec).Length:E2}, dJ={(jA.JerkPerp - jB.JerkPerp).Length:E2}.");

                var newStartG3 = EvalIntrinsicG3(segs[0], atT1: false);
                var newEndG3 = EvalIntrinsicG3(segs[1], atT1: true);
                Require((origStartG3.UnitTan - newStartG3.UnitTan).Length <= 1e-8 &&
                        (origStartG3.CurvVec - newStartG3.CurvVec).Length <= 1e-8 &&
                        (origStartG3.JerkPerp - newStartG3.JerkPerp).Length <= 1e-7 &&
                        (origEndG3.UnitTan - newEndG3.UnitTan).Length <= 1e-8 &&
                        (origEndG3.CurvVec - newEndG3.CurvVec).Length <= 1e-8 &&
                        (origEndG3.JerkPerp - newEndG3.JerkPerp).Length <= 1e-7,
                    "OpenEnds=G3 (preserveOpenEnds=4) did not preserve exact G3 invariants at open ends.");
            }
            finally { DisposeAll(segs); }
        }
    }

    private static void T31_MultiCurveChaining_MicroGapsAndReversedOrder(BoundApi api)
    {
        Require(api.ConnectLogicType != null && api.SolveSegmentChainMethod != null,
            "CurveConnectLogic or SolveSegmentChain not found — rebuild Pass 3.");

        MethodInfo miBuildChains = api.ConnectLogicType.GetMethod("BuildChainedCurveGroups", BindingFlags.Public | BindingFlags.Static);
        Require(miBuildChains != null, "BuildChainedCurveGroups not found.");

        // 3 separate curves forming one chain (with reversed middle segment, 90-deg gapped corner, and 1.2-deg gapped smooth joint)
        // plus 1 distant independent PolyCurve far beyond maxJoinGap = 0.01
        Curve c0 = new LineCurve(new Point3d(0, 0, 0), new Point3d(10, 0, 0));
        Curve c1Reversed = new LineCurve(new Point3d(10.001, 8.0, 0), new Point3d(10.001, 0.0012, 0)); // backwards + corner micro-gap!
        Vector3d dir2 = Vector3d.YAxis;
        dir2.Rotate(RhinoMath.ToRadians(1.2), Vector3d.ZAxis);
        Curve c2 = NurbsCurve.Create(false, 4, new[]
        {
            new Point3d(10.0015, 8.0015, 0),
            new Point3d(10.0015, 8.0015, 0) + 2.5 * dir2,
            new Point3d(9.4, 13.5, 0),
            new Point3d(8.2, 16.5, 0),
            new Point3d(6.5, 19.0, 0)
        });
        Curve c3Distant = MakePoly(
            new LineCurve(new Point3d(80, 0, 0), new Point3d(88, 0, 0)),
            new LineCurve(new Point3d(88, 0, 0), new Point3d(88, 8, 0)));

        var inputs = new List<Curve> { c0, c1Reversed, c2, c3Distant };
        try
        {
            // Verify joinSeparateCurves = false keeps all 4 separate
            var unjoined = (System.Collections.IList)miBuildChains.Invoke(null, new object[] { inputs, false, 0.01, 5.0, 0.001 });
            try
            {
                Require(unjoined.Count == 4, $"Expected 4 separate groups when joinSeparateCurves=false, got {unjoined.Count}.");
            }
            finally
            {
                foreach (IDisposable d in unjoined) d?.Dispose();
            }

            // Verify joinSeparateCurves = true chains [0, 1, 2] and leaves [3] independent
            var joinedGroups = (System.Collections.IList)miBuildChains.Invoke(null, new object[] { inputs, true, 0.01, 5.0, 0.001 });
            try
            {
                Require(joinedGroups.Count == 2, $"Expected 2 chain groups when joinSeparateCurves=true, got {joinedGroups.Count}.");

                object grp0 = joinedGroups[0];
                Type grpType = grp0.GetType();
                var srcIdx0 = (List<int>)grpType.GetProperty("SourceIndices").GetValue(grp0);
                var segs0 = (List<Curve>)grpType.GetProperty("Segments").GetValue(grp0);
                bool isClosed0 = (bool)grpType.GetProperty("IsClosedLoop").GetValue(grp0);

                Require(srcIdx0.Count == 3 && srcIdx0[0] == 0 && srcIdx0[1] == 1 && srcIdx0[2] == 2,
                    "Expected curves 0, 1, 2 to chain in order.");

                object rawSolved = api.SolveSegmentChainMethod.Invoke(null, new object[]
                {
                    segs0, isClosed0, true,
                    1, 5.0, DefaultAngleTolDeg, DefaultCurvTolPct,
                    1.0, true, false,
                    1, 1, 2, 0,
                    true, true, 2, 2,
                    RhinoMath.ZeroTolerance, false
                });

                Curve chainCrv = (Curve)rawSolved.GetType().GetField("Item1").GetValue(rawSolved);
                bool chainMod = (bool)rawSolved.GetType().GetField("Item2").GetValue(rawSolved);

                using (chainCrv)
                {
                    Require(chainMod && chainCrv is PolyCurve outPc && outPc.SegmentCount == 3,
                        "Expected joined & smoothed 3-segment PolyCurve from chained curves.");
                    var outSegs = ExtractStandaloneSegs((PolyCurve)chainCrv);
                    try
                    {
                        Require(outSegs[0] is LineCurve && outSegs[1] is LineCurve,
                            "Intentional 90-deg gapped corner lost LineCurve primitives.");
                        Require(outSegs[0].PointAtEnd.DistanceTo(outSegs[1].PointAtStart) <= 1e-7,
                            "Intentional 90-deg corner micro-gap was not closed.");
                        double cornerAng = RhinoMath.ToDegrees(Vector3d.VectorAngle(outSegs[0].TangentAtEnd, outSegs[1].TangentAtStart));
                        Require(Math.Abs(cornerAng - 90.0) <= 0.05,
                            $"Intentional 90-deg corner angle drifted to {cornerAng:F3} deg.");
                        Require(api.AreAtContinuity(outSegs[1], true, outSegs[2], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                            "Near-tangent gapped joint between Curve 1 and Curve 2 did not heal to G2.");
                    }
                    finally { DisposeAll(outSegs); }
                }
            }
            finally
            {
                foreach (IDisposable d in joinedGroups) d?.Dispose();
            }
        }
        finally
        {
            DisposeAll(inputs);
        }
    }

    private static void T32_SimplifyPipeline_MicroSegmentAbsorption(BoundApi api)
    {
        Require(api.ExecutePipeline31 != null, "31-parameter ExecutePipeline overload not found — rebuild Pass 3.");

        var bezDegs = new List<int> { 2, 3, 5 };
        var uniDegs = new List<int> { 3, 5 };

        // 32a. Tiny 45-deg corner micro-chamfer sliver (length ~0.113 < minSegLen = 0.5, dev ~0.056 <= distTol = 0.15)
        using (PolyCurve chamferedCorner = MakePoly(
            new LineCurve(new Point3d(0, 0, 0), new Point3d(9.92, 0, 0)),
            new LineCurve(new Point3d(9.92, 0, 0), new Point3d(10.0, 0.08, 0)),
            new LineCurve(new Point3d(10.0, 0.08, 0), new Point3d(10.0, 10.0, 0))))
        {
            var keptSliver = api.ExecutePipeline31(
                chamferedCorner, distTol: 0.15, minKinkAngleDeg: 5.0, lineTol: 1e-4, arcBulgeTol: 0.05, minSegLen: 0.5,
                doSpansToLines: true, doSpansToArcs: true, doSmoothJoints: true, smoothJointsMode: 1,
                doSpansToBeziers: true, targetDegrees: bezDegs, doMakeUniform: true,
                knotSplitMode: 0, doPolylineOutput: false,
                smoothLineMode: 1, smoothArcMode: 1, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 0,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: true,
                absorbMicroSegments: false);

            using (Curve cKept = keptSliver.ResultCurve)
            {
                Require(cKept is PolyCurve pcKept && pcKept.SegmentCount == 3,
                    "Expected micro-chamfer sliver to remain when absorbMicroSegments=false.");
            }

            var absorbedSliver = api.ExecutePipeline31(
                chamferedCorner, distTol: 0.15, minKinkAngleDeg: 5.0, lineTol: 1e-4, arcBulgeTol: 0.05, minSegLen: 0.5,
                doSpansToLines: true, doSpansToArcs: true, doSmoothJoints: true, smoothJointsMode: 1,
                doSpansToBeziers: true, targetDegrees: bezDegs, doMakeUniform: true,
                knotSplitMode: 0, doPolylineOutput: false,
                smoothLineMode: 1, smoothArcMode: 1, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 0,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: true,
                absorbMicroSegments: true);

            using (Curve cAbs = absorbedSliver.ResultCurve)
            {
                var pcAbs = cAbs as PolyCurve;
                Require(pcAbs != null && pcAbs.SegmentCount == 2 &&
                        pcAbs.SegmentCurve(0) is LineCurve && pcAbs.SegmentCurve(1) is LineCurve,
                    $"Expected 2 clean LineCurves meeting at sharp corner when absorbMicroSegments=true, got {cAbs?.GetType().Name} ({pcAbs?.SegmentCount ?? 1} segs).");
                Require(pcAbs.SegmentCurve(0).PointAtEnd.DistanceTo(new Point3d(10, 0, 0)) <= 1e-6,
                    "Absorbed corner vertex did not land at exact (10, 0, 0) intersection.");
            }
        }

        // 32b. Contiguous run of 8 short chord micro-facets (each ~0.49 < minSegLen = 1.0) along R=5 quarter-circle between two tangent lines
        var facetSegs = new List<Curve>
        {
            new LineCurve(new Point3d(0, 0, 0), new Point3d(10, 0, 0))
        };
        const int nFacets = 8;
        Point3d prevPt = new Point3d(10, 0, 0);
        for (int k = 1; k <= nFacets; k++)
        {
            double theta = -0.5 * Math.PI + (0.5 * Math.PI * k / nFacets);
            Point3d nextPt = new Point3d(10.0 + 5.0 * Math.Cos(theta), 5.0 + 5.0 * Math.Sin(theta), 0.0);
            facetSegs.Add(new LineCurve(prevPt, nextPt));
            prevPt = nextPt;
        }
        facetSegs.Add(new LineCurve(new Point3d(15, 5, 0), new Point3d(15, 15, 0)));

        using (PolyCurve facetedFillet = MakePoly(facetSegs.ToArray()))
        {
            var consolidated = api.ExecutePipeline31(
                facetedFillet, distTol: 0.1, minKinkAngleDeg: 15.0, lineTol: 1e-4, arcBulgeTol: 0.02, minSegLen: 1.0,
                doSpansToLines: true, doSpansToArcs: true, doSmoothJoints: true, smoothJointsMode: 1,
                doSpansToBeziers: true, targetDegrees: bezDegs, doMakeUniform: true,
                knotSplitMode: 0, doPolylineOutput: false,
                smoothLineMode: 1, smoothArcMode: 1, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 0,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: true,
                absorbMicroSegments: true);

            using (Curve cOut = consolidated.ResultCurve)
            {
                Require(cOut is PolyCurve pcOut && pcOut.SegmentCount == 3 &&
                        pcOut.SegmentCurve(0) is LineCurve &&
                        pcOut.SegmentCurve(1) is ArcCurve &&
                        pcOut.SegmentCurve(2) is LineCurve,
                    $"Expected 8 micro-facets to consolidate into Line-Arc-Line (3 segs), got {(cOut as PolyCurve)?.SegmentCount ?? 1} segs.");
            }
        }
    }

    private static void T33_Strict3DPlanarityLock_TiltedPlaneZeroDrift(BoundApi api)
    {
        Require(api.ExecutePipeline31 != null, "31-parameter ExecutePipeline overload not found — rebuild Pass 3.");

        Vector3d normal = new Vector3d(0.37, -0.51, 0.776);
        normal.Unitize();
        Plane tilted = new Plane(new Point3d(3.1, -2.4, 5.7), normal);

        Point3d OnPlane(double u, double v) => tilted.ClosestPoint(tilted.PointAt(u, v));

        var s0 = new LineCurve(OnPlane(0, 0), OnPlane(7, 0));
        var s1 = NurbsCurve.Create(false, 5, new[]
        {
            OnPlane(7, 0),
            OnPlane(9.0, -0.06),
            OnPlane(11.0, 2.2),
            OnPlane(13.0, 7.8),
            OnPlane(15.0, 10.06),
            OnPlane(17, 10)
        });
        var s2 = new LineCurve(OnPlane(17, 10), OnPlane(24, 10));

        void AssertStrictlyOnPlane(Curve crv, string label)
        {
            Require(crv.IsPlanar(RhinoMath.ZeroTolerance), $"{label} failed Curve.IsPlanar(ZeroTolerance).");
            using (NurbsCurve nc = crv.ToNurbsCurve())
            {
                double worstDist = 0.0;
                for (int i = 0; i < nc.Points.Count; i++)
                    worstDist = Math.Max(worstDist, Math.Abs(tilted.DistanceTo(nc.Points[i].Location)));
                Require(worstDist <= RhinoMath.ZeroTolerance,
                    $"{label} drifted out of tilted 3D plane by {worstDist:E3} (> ZeroTolerance).");
            }
        }

        using (PolyCurve tiltedInput = MakePoly(s0, s1, s2))
        {
            AssertStrictlyOnPlane(tiltedInput, "Setup tiltedInput");

            using (Curve smoothedG3 = RunDefaultSolve(api, tiltedInput, continuityMode: 4, lineMode: 1, nurbsMode: 2, incr: 0))
            {
                Require(!ReferenceEquals(smoothedG3, tiltedInput), "Expected tilted PolyCurve to smooth at G3.");
                AssertStrictlyOnPlane(smoothedG3, "PolyCurveSmoothingSolver G3 output");
            }

            var simpRes = api.ExecutePipeline31(
                tiltedInput, distTol: 0.25, minKinkAngleDeg: 5.0, lineTol: 1e-4, arcBulgeTol: 0.05, minSegLen: 0.5,
                doSpansToLines: true, doSpansToArcs: true, doSmoothJoints: true, smoothJointsMode: 3,
                doSpansToBeziers: true, targetDegrees: new List<int> { 2, 3, 5, 7 }, doMakeUniform: true,
                knotSplitMode: 1, doPolylineOutput: false,
                smoothLineMode: 1, smoothArcMode: 1, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 3, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: new List<int> { 3, 5 }, priorityMode: 0,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: true,
                absorbMicroSegments: true);

            using (Curve simpCrv = simpRes.ResultCurve)
            {
                AssertStrictlyOnPlane(simpCrv, "SimplifyCrvLogic pipeline output");
            }
        }
    }
    private static void T34_ConnectCrv_PickTrimSelfCloseAndJoinTol(BoundApi api)
    {
        Require(api.ConnectLogicType != null, "CurveConnectLogic not found.");

        MethodInfo miTryOwn = api.ConnectLogicType.GetMethod("TryConnectOwnEnds", BindingFlags.Public | BindingFlags.Static);
        MethodInfo miTryEnds13 = api.ConnectLogicType.GetMethods(BindingFlags.Public | BindingFlags.Static)
            .FirstOrDefault(m => m.Name == "TryConnectCurveEnds" && m.GetParameters().Length == 13);
        MethodInfo miCanOwn = api.ConnectLogicType.GetMethod("CanConnectOwnEnds", BindingFlags.Public | BindingFlags.Static);

        Require(miTryOwn != null && miTryEnds13 != null && miCanOwn != null,
            "CurveConnectLogic v4 methods (TryConnectOwnEnds / 13-arg TryConnectCurveEnds / CanConnectOwnEnds) not found.");

        // 34a. Two separate intersecting lines (X-crossing) trimmed by user pick points
        using (var lineA = new LineCurve(new Point3d(0, 0, 0), new Point3d(10, 0, 0)))
        using (var lineB = new LineCurve(new Point3d(6, -4, 0), new Point3d(6, 8, 0)))
        {
            object[] args =
            {
                lineA, true, lineB, false,
                1e-4, double.MaxValue,
                (Point3d?)new Point3d(2, 0, 0), (Point3d?)new Point3d(6, 5, 0),
                null, null, 0.0, string.Empty, false
            };
            bool ok = (bool)miTryEnds13.Invoke(null, args);
            using (Curve outA = (Curve)args[8])
            using (Curve outB = (Curve)args[9])
            {
                double gap = (double)args[10];
                Require(ok && outA is LineCurve && outB is LineCurve, "X-crossing connect failed or lost LineCurve type.");
                Require(gap <= 1e-9, $"Expected exact 0 gap at X-crossing, got {gap:E3}.");
                Require(outA.PointAtStart.DistanceTo(new Point3d(0, 0, 0)) <= 1e-8 &&
                        outA.PointAtEnd.DistanceTo(new Point3d(6, 0, 0)) <= 1e-8,
                    "Line A did not keep the clicked left segment [0..6].");
                Require(outB.PointAtStart.DistanceTo(new Point3d(6, 0, 0)) <= 1e-8 &&
                        outB.PointAtEnd.DistanceTo(new Point3d(6, 8, 0)) <= 1e-8,
                    "Line B did not keep the clicked upper segment [0..8].");
            }
        }

        // 34b. 3-segment open PolyCurve self-connect -> closes when Join=Yes (within JoinTol)
        using (PolyCurve openTri = MakePoly(
            new LineCurve(new Point3d(2, 0, 0), new Point3d(10, 0, 0)),
            new LineCurve(new Point3d(10, 0, 0), new Point3d(10, 8, 0)),
            new LineCurve(new Point3d(10, 8, 0), new Point3d(2, 2, 0))))
        {
            Require((bool)miCanOwn.Invoke(null, new object[] { openTri }), "Expected 3-segment open PolyCurve to allow self-connect.");
            object[] args =
            {
                openTri, 1e-4, double.MaxValue,
                (Point3d?)new Point3d(3, 0, 0), (Point3d?)new Point3d(3, 2.75, 0),
                true, 0.002,
                null, 0.0, 0.0, false, string.Empty, false
            };
            bool ok = (bool)miTryOwn.Invoke(null, args);
            using (Curve res = (Curve)args[7])
            {
                double resGap = (double)args[9];
                bool closed = (bool)args[10];
                var outPc = res as PolyCurve;
                Require(ok && outPc != null && closed && outPc.IsClosed && resGap <= 1e-9,
                    $"3-segment open PolyCurve failed to self-connect and close (ok={ok}, closed={closed}, gap={resGap:E3}).");
                Require(outPc.SegmentCount == 3 &&
                        outPc.SegmentCurve(0) is LineCurve &&
                        outPc.SegmentCurve(1) is LineCurve &&
                        outPc.SegmentCurve(2) is LineCurve,
                    "Self-connected PolyCurve did not preserve 3 LineCurve segments.");
            }
        }

        // 34c. 2-segment open PolyCurve (Arc + short Line sharing joint J) -> excludes J and closes into D-shape
        Arc semiArc = new Arc(new Point3d(0, 0, 0), new Point3d(5, 5, 0), new Point3d(10, 0, 0));
        using (PolyCurve openD = MakePoly(
            new ArcCurve(semiArc),
            new LineCurve(new Point3d(10, 0, 0), new Point3d(3, 0, 0))))
        {
            object[] args =
            {
                openD, 1e-4, double.MaxValue,
                (Point3d?)new Point3d(0.5, 2.0, 0), (Point3d?)new Point3d(4, 0, 0),
                true, 0.002,
                null, 0.0, 0.0, false, string.Empty, false
            };
            bool ok = (bool)miTryOwn.Invoke(null, args);
            using (Curve res = (Curve)args[7])
            {
                bool closed = (bool)args[10];
                var outPc = res as PolyCurve;
                Require(ok && outPc != null && closed && outPc.IsClosed && outPc.SegmentCount == 2,
                    "2-segment open PolyCurve (Arc + Line) failed to close into a D-shape.");
                Require(outPc.SegmentCurve(0) is ArcCurve && outPc.SegmentCurve(1) is LineCurve,
                    "2-segment closed D-shape did not preserve ArcCurve + LineCurve primitives.");
                Require(outPc.PointAtStart.DistanceTo(new Point3d(0, 0, 0)) <= 1e-6,
                    "2-segment D-shape did not close at (0,0,0).");
            }
        }

        // 34d. 3D skew open PolyCurve -> extends to closest points, does NOT force-close when residualGap > JoinTol
        using (PolyCurve skewU = MakePoly(
            new LineCurve(new Point3d(2, 0, 0), new Point3d(10, 0, 0)),
            new LineCurve(new Point3d(10, 0, 0), new Point3d(10, 8, 0.5)),
            new LineCurve(new Point3d(10, 8, 0.5), new Point3d(2, 2, 0.5))))
        {
            object[] args =
            {
                skewU, 1e-4, double.MaxValue,
                (Point3d?)new Point3d(3, 0, 0), (Point3d?)new Point3d(3, 2.75, 0.5),
                true, 0.002,
                null, 0.0, 0.0, false, string.Empty, false
            };
            bool ok = (bool)miTryOwn.Invoke(null, args);
            using (Curve res = (Curve)args[7])
            {
                double resGap = (double)args[9];
                bool closed = (bool)args[10];
                Require(ok && res != null && !closed && !res.IsClosed,
                    "3D skew PolyCurve should remain open when residual gap exceeds JoinTol.");
                Require(Math.Abs(resGap - 0.5) <= 1e-5,
                    $"Expected 3D skew closest-point gap ~0.5, got {resGap:G6}.");
            }
        }
    }

    private static void T35_D1Obround_JointContinuityLinesAndUnitWeightRationalBeziers(BoundApi api)
    {
        Require(api.ExecutePipeline31 != null, "31-parameter ExecutePipeline overload not found.");

        // Exact D1 multi-span rational Degree-2 obround from Generate_PolycrvAndSimplify_TestGeometry.cs (at docTol = 0.01)
        const double simDocTol = 0.01;
        double eps = Math.Min(0.025 * simDocTol, 0.02);
        Point3d a0 = new Point3d(4.0 + eps, 0.0, 0.0);
        Point3d a1 = new Point3d(18.0 - eps, 0.0, 0.0);
        Point3d b0 = new Point3d(18.0 + eps, 12.0, 0.0);
        Point3d b1 = new Point3d(4.0 - eps, 12.0, 0.0);

        var bezDegs = new List<int> { 2, 3, 5 };
        var uniDegs = new List<int> { 3, 5 };

        using (PolyCurve tempPc = MakePoly(
            new LineCurve(a0, a1).ToNurbsCurve(),
            new ArcCurve(new Arc(a1, new Point3d(24.0 + eps, 6.0, 0.0), b0)).ToNurbsCurve(),
            new LineCurve(b0, b1).ToNurbsCurve(),
            new ArcCurve(new Arc(b1, new Point3d(-2.0 - eps, 6.0, 0.0), a0)).ToNurbsCurve()))
        using (NurbsCurve d1Input = tempPc.ToNurbsCurve())
        {
            Require(d1Input != null && d1Input.IsRational && d1Input.Degree == 2, "Setup failed for rational Degree-2 D1 obround.");

            // 35a. Priority = JointContinuity (1), Lines = On, Smooth = G1Only (0), Arcs = ConvertToNURBS (2), KnotSplit = KinksAndCurvBreaks (2):
            // Both straight spans must become LineCurves and both deformed semicircles must become non-rational Degree-3 Beziers.
            var resLinesOn = api.ExecutePipeline31(
                d1Input, distTol: 1.0, minKinkAngleDeg: 5.0, lineTol: 1e-5, arcBulgeTol: 0.1, minSegLen: 1.0,
                doSpansToLines: true, doSpansToArcs: true, doSmoothJoints: true, smoothJointsMode: 0,
                doSpansToBeziers: true, targetDegrees: bezDegs, doMakeUniform: true,
                knotSplitMode: 2, doPolylineOutput: true,
                smoothLineMode: 1, smoothArcMode: 2, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 1,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: true,
                absorbMicroSegments: true);

            using (Curve c35a = resLinesOn.ResultCurve)
            {
                var pc35a = c35a as PolyCurve;
                Require(pc35a != null && pc35a.IsClosed && pc35a.SegmentCount == 4,
                    $"35a: Expected closed 4-segment PolyCurve, got {c35a?.GetType().Name} ({pc35a?.SegmentCount ?? 1} segs).");

                var segs = ExtractStandaloneSegs(pc35a);
                try
                {
                    int lineCount = segs.Count(s => s is LineCurve);
                    int nonRatBezCount = segs.Count(s => s is NurbsCurve nc && !nc.IsRational && nc.SpanCount == 1 && nc.Degree == 3);
                    Require(lineCount == 2 && nonRatBezCount == 2,
                        $"35a: Expected 2 LineCurves + 2 non-rational Deg-3 Beziers, got Lines={lineCount}, NonRatDeg3Beziers={nonRatBezCount}.");

                    for (int i = 0; i < 4; i++)
                    {
                        int next = (i + 1) % 4;
                        Require(api.AreAtContinuity(segs[i], true, segs[next], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                            $"35a: Joint {i}->{next} did not maintain G1 continuity.");
                    }
                }
                finally { DisposeAll(segs); }
            }

            // 35b. Lines = Off, Smooth = Off, Arcs = Off, KnotSplit = KinksAndCurvBreaks (2), Beziers = On [2,3,5],
            // ConvertToNonrational = On, PreserveArcShaped = On, PreserveOtherConics = On:
            // Both straight rational-flagged (1,1,1)-weight Degree-2 spans must NOT be misclassified as parabolas
            // and must de-rationalize directly at Degree 2 (while the two rational semicircles stay protected).
            var resBezOnly = api.ExecutePipeline31(
                d1Input, distTol: 1.0, minKinkAngleDeg: 5.0, lineTol: 1e-5, arcBulgeTol: 0.1, minSegLen: 1.0,
                doSpansToLines: false, doSpansToArcs: false, doSmoothJoints: false, smoothJointsMode: 0,
                doSpansToBeziers: true, targetDegrees: bezDegs, doMakeUniform: true,
                knotSplitMode: 2, doPolylineOutput: true,
                smoothLineMode: 1, smoothArcMode: 2, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 1,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: true,
                absorbMicroSegments: true);

            using (Curve c35b = resBezOnly.ResultCurve)
            {
                var pc35b = c35b as PolyCurve;
                Require(pc35b != null && pc35b.IsClosed && pc35b.SegmentCount == 4,
                    $"35b: Expected closed 4-segment PolyCurve, got {c35b?.GetType().Name} ({pc35b?.SegmentCount ?? 1} segs).");

                var segs = ExtractStandaloneSegs(pc35b);
                try
                {
                    int nonRatDeg2Lines = segs.Count(s => s is NurbsCurve nc && !nc.IsRational && nc.SpanCount == 1 && nc.Degree == 2 && s.IsLinear(1e-6));
                    int protectedRatArcs = segs.Count(s => s is NurbsCurve nc && nc.IsRational && s.IsArc(RhinoMath.ZeroTolerance));
                    Require(nonRatDeg2Lines == 2 && protectedRatArcs == 2,
                        $"35b: Expected 2 non-rational Deg-2 Beziers + 2 protected rational arcs, got NonRatDeg2={nonRatDeg2Lines}, ProtectedArcs={protectedRatArcs}.");
                }
                finally { DisposeAll(segs); }
            }
        }

        // 35c. Guard check: genuinely curved rational hyperbola (w1 = 1.6 > 1; arc dev ~0.486 > 0.1, cubic Bezier dev ~0.018 <= 0.1)
        // must still be protected from Bezier/Uniform de-rationalization when PreserveOtherRationalConics = true,
        // and convert to a non-rational Bezier when PreserveOtherRationalConics = false.
        using (var ratHyperbola = new NurbsCurve(3, true, 3, 3))
        {
            ratHyperbola.Knots.CreateUniformKnots(1.0);
            ratHyperbola.Points.SetPoint(0, new Point3d(0.0, 0.0, 0.0), 1.0);
            ratHyperbola.Points.SetPoint(1, new Point3d(5.0, 6.0, 0.0), 1.6);
            ratHyperbola.Points.SetPoint(2, new Point3d(10.0, 0.0, 0.0), 1.0);

            var presHyp = api.ExecutePipeline31(
                ratHyperbola, distTol: 0.1, minKinkAngleDeg: 5.0, lineTol: 1e-5, arcBulgeTol: 0.1, minSegLen: 1.0,
                doSpansToLines: true, doSpansToArcs: true, doSmoothJoints: false, smoothJointsMode: 1,
                doSpansToBeziers: true, targetDegrees: bezDegs, doMakeUniform: true,
                knotSplitMode: 0, doPolylineOutput: false,
                smoothLineMode: 1, smoothArcMode: 1, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 1,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: true,
                absorbMicroSegments: false);

            using (Curve cHyp = presHyp.ResultCurve)
            {
                var ncHyp = cHyp as NurbsCurve;
                Require(ncHyp != null && ncHyp.IsRational && Math.Abs(ncHyp.Points[1].Weight - 1.6) <= 1e-12,
                    $"35c: Non-collinear rational hyperbola was not protected by PreserveOtherRationalConics=true (got {cHyp?.GetType().Name}).");
            }

            var convHyp = api.ExecutePipeline31(
                ratHyperbola, distTol: 0.1, minKinkAngleDeg: 5.0, lineTol: 1e-5, arcBulgeTol: 0.1, minSegLen: 1.0,
                doSpansToLines: true, doSpansToArcs: true, doSmoothJoints: false, smoothJointsMode: 1,
                doSpansToBeziers: true, targetDegrees: bezDegs, doMakeUniform: true,
                knotSplitMode: 0, doPolylineOutput: false,
                smoothLineMode: 1, smoothArcMode: 1, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 1,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: false,
                absorbMicroSegments: false);

            using (Curve cHypConv = convHyp.ResultCurve)
            {
                var ncHypConv = cHypConv as NurbsCurve;
                Require(ncHypConv != null && !ncHypConv.IsRational && ncHypConv.SpanCount == 1,
                    "35c: Expected non-rational Bezier when PreserveOtherRationalConics=false.");
            }
        }
    }

    private static void T36_D1Obround_G2AndG3SingleSpanBeziers(BoundApi api)
    {
        Require(api.ExecutePipeline31 != null, "31-parameter ExecutePipeline overload not found.");

        const double simDocTol = 0.01;
        double eps = Math.Min(0.025 * simDocTol, 0.02);
        Point3d a0 = new Point3d(4.0 + eps, 0.0, 0.0);
        Point3d a1 = new Point3d(18.0 - eps, 0.0, 0.0);
        Point3d b0 = new Point3d(18.0 + eps, 12.0, 0.0);
        Point3d b1 = new Point3d(4.0 - eps, 12.0, 0.0);

        var uniDegs = new List<int> { 3, 5 };

        using (PolyCurve tempPc = MakePoly(
            new LineCurve(a0, a1).ToNurbsCurve(),
            new ArcCurve(new Arc(a1, new Point3d(24.0 + eps, 6.0, 0.0), b0)).ToNurbsCurve(),
            new LineCurve(b0, b1).ToNurbsCurve(),
            new ArcCurve(new Arc(b1, new Point3d(-2.0 - eps, 6.0, 0.0), a0)).ToNurbsCurve()))
        using (NurbsCurve d1Input = tempPc.ToNurbsCurve())
        {
            // Translate to exact document location (0, -102, 0) where IEEE-754 ULP noise at y=-102/-90 is active
            d1Input.Transform(Transform.Translation(0.0, -102.0, 0.0));

            // 36a0. Priority = SimplerCurveTypes (0), Smooth = G2wG1Fallback (1), Arcs = ConvertToNURBS (2), distTol = 10:
            // Must produce 4 G2 joints and collapse both converted arcs to single-span Deg-5 Beziers.
            var resSimplerG2 = api.ExecutePipeline31(
                d1Input, distTol: 10.0, minKinkAngleDeg: 5.0, lineTol: 1e-5, arcBulgeTol: 0.1, minSegLen: 1.0,
                doSpansToLines: true, doSpansToArcs: true, doSmoothJoints: true, smoothJointsMode: 1,
                doSpansToBeziers: true, targetDegrees: new List<int> { 2, 3, 5 }, doMakeUniform: true,
                knotSplitMode: 2, doPolylineOutput: true,
                smoothLineMode: 1, smoothArcMode: 2, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 0,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: true,
                absorbMicroSegments: true);

            using (Curve c36a0 = resSimplerG2.ResultCurve)
            {
                var pc0 = c36a0 as PolyCurve;
                Require(pc0 != null && pc0.IsClosed && pc0.SegmentCount == 4, "36a0: Expected closed 4-segment PolyCurve.");
                var segs = ExtractStandaloneSegs(pc0);
                try
                {
                    Require(segs.Count(s => s is LineCurve) == 2 &&
                            segs.Count(s => s is NurbsCurve nc && !nc.IsRational && nc.SpanCount == 1 && nc.Degree == 5) == 2,
                        "36a0: Expected 2 LineCurves + 2 single-span Deg-5 Beziers in SimplerCurveTypes.");
                    for (int i = 0; i < 4; i++)
                        Require(api.AreAtContinuity(segs[i], true, segs[(i + 1) % 4], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                            $"36a0: Joint {i}->{(i + 1) % 4} did not reach G2.");
                }
                finally { DisposeAll(segs); }
            }
            double MaxBoundaryLegRatio(NurbsCurve nc)
            {
                int n = nc.Points.Count;
                double l01 = nc.Points[0].Location.DistanceTo(nc.Points[1].Location);
                double l12 = nc.Points[1].Location.DistanceTo(nc.Points[2].Location);
                double lm2 = nc.Points[n - 3].Location.DistanceTo(nc.Points[n - 2].Location);
                double lm1 = nc.Points[n - 2].Location.DistanceTo(nc.Points[n - 1].Location);
                double r0 = Math.Max(l01, l12) / Math.Max(1e-12, Math.Min(l01, l12));
                double r1 = Math.Max(lm2, lm1) / Math.Max(1e-12, Math.Min(lm2, lm1));
                double rMax = Math.Max(r0, r1);
                if (n >= 8)
                {
                    double l23 = nc.Points[2].Location.DistanceTo(nc.Points[3].Location);
                    double lm3 = nc.Points[n - 4].Location.DistanceTo(nc.Points[n - 3].Location);
                    rMax = Math.Max(rMax, Math.Max(l12, l23) / Math.Max(1e-12, Math.Min(l12, l23)));
                    rMax = Math.Max(rMax, Math.Max(lm3, lm2) / Math.Max(1e-12, Math.Min(lm3, lm2)));
                }
                return rMax;
            }

            // 36a. D1 at Smooth = G2Only (2), generous distTol = 1.0 (>= 5% of arcLen):
            // Must produce 2 LineCurves + 2 fair single-span Deg-5 G2 Beziers with even boundary CV legs (ratio <= 1.35).
            var resG2 = api.ExecutePipeline31(
                d1Input, distTol: 1.0, minKinkAngleDeg: 5.0, lineTol: 1e-5, arcBulgeTol: 0.1, minSegLen: 1.0,
                doSpansToLines: true, doSpansToArcs: true, doSmoothJoints: true, smoothJointsMode: 2,
                doSpansToBeziers: true, targetDegrees: new List<int> { 2, 3, 5 }, doMakeUniform: true,
                knotSplitMode: 2, doPolylineOutput: true,
                smoothLineMode: 1, smoothArcMode: 2, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 1,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: true,
                absorbMicroSegments: true);

            using (Curve c36a = resG2.ResultCurve)
            {
                var pc36a = c36a as PolyCurve;
                Require(pc36a != null && pc36a.IsClosed && pc36a.SegmentCount == 4,
                    $"36a: Expected closed 4-segment PolyCurve, got {c36a?.GetType().Name} ({pc36a?.SegmentCount ?? 1} segs).");
                Require(resG2.MaxDev <= 1.0,
                    $"36a: Expected single-span Deg-5 G2 Bezier fit MaxDev <= 1.0, got {resG2.MaxDev:F5}.");

                var segs = ExtractStandaloneSegs(pc36a);
                try
                {
                    int lines = segs.Count(s => s is LineCurve);
                    int deg5Bez = segs.Count(s => s is NurbsCurve nc && !nc.IsRational && nc.SpanCount == 1 && nc.Degree == 5);
                    Require(lines == 2 && deg5Bez == 2,
                        $"36a: Expected 2 LineCurves + 2 single-span Deg-5 Beziers, got Lines={lines}, Deg5Beziers={deg5Bez}.");

                    for (int i = 0; i < 4; i++)
                    {
                        int next = (i + 1) % 4;
                        Require(api.AreAtContinuity(segs[i], true, segs[next], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                            $"36a: Joint {i}->{next} did not reach G2 continuity.");

                        if (segs[i] is NurbsCurve ncBez)
                        {
                            double ratio = MaxBoundaryLegRatio(ncBez);
                            Require(ratio <= 1.35,
                                $"36a: Expected fair boundary CV leg ratio <= 1.35 at generous distTol=1.0, got {ratio:F2}.");
                        }
                    }
                }
                finally { DisposeAll(segs); }
            }

            // 36a_tight. D1 at Smooth = G2wG1Fallback (1), tight distTol = 0.2:
            // Adaptive Arc->NURBS span escalation must hit 4/4 G2 (no G1 fallback) and <=50% fairness cap must keep MaxDev <= 0.12.
            var resG2Tight = api.ExecutePipeline31(
                d1Input, distTol: 0.2, minKinkAngleDeg: 5.0, lineTol: 1e-5, arcBulgeTol: 0.1, minSegLen: 1.0,
                doSpansToLines: true, doSpansToArcs: true, doSmoothJoints: true, smoothJointsMode: 1,
                doSpansToBeziers: true, targetDegrees: new List<int> { 2, 3, 5 }, doMakeUniform: true,
                knotSplitMode: 2, doPolylineOutput: true,
                smoothLineMode: 1, smoothArcMode: 2, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 1,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: true,
                absorbMicroSegments: true);

            using (Curve c36aTight = resG2Tight.ResultCurve)
            {
                var pcTight = c36aTight as PolyCurve;
                Require(pcTight != null && pcTight.IsClosed && pcTight.SegmentCount == 4,
                    $"36a_tight: Expected closed 4-segment PolyCurve, got {c36aTight?.GetType().Name} ({pcTight?.SegmentCount ?? 1} segs).");
                Require(resG2Tight.MaxDev <= 0.12,
                    $"36a_tight: Expected <=50% fairness cap MaxDev <= 0.12 at distTol=0.2, got {resG2Tight.MaxDev:F5}.");

                var segs = ExtractStandaloneSegs(pcTight);
                try
                {
                    int lines = segs.Count(s => s is LineCurve);
                    int deg5Bez = segs.Count(s => s is NurbsCurve nc && !nc.IsRational && nc.SpanCount == 1 && nc.Degree == 5);
                    Require(lines == 2 && deg5Bez == 2,
                        $"36a_tight: Expected 2 LineCurves + 2 single-span Deg-5 Beziers, got Lines={lines}, Deg5Beziers={deg5Bez}.");

                    for (int i = 0; i < 4; i++)
                    {
                        int next = (i + 1) % 4;
                        Require(api.AreAtContinuity(segs[i], true, segs[next], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                            $"36a_tight: Joint {i}->{next} fell back below G2 at distTol=0.2.");
                    }
                }
                finally { DisposeAll(segs); }
            }

            // 36b. D1 at Smooth = G3Only (4), generous distTol = 1.0, Beziers [2,3,5,7]:
            // Must produce 2 LineCurves + 2 fair single-span Deg-7 G3 Beziers with even boundary CV legs (ratio <= 1.35)
            // and exact G3 continuity (zero boundary curvature and d(kappa)/ds).
            var resG3 = api.ExecutePipeline31(
                d1Input, distTol: 1.0, minKinkAngleDeg: 5.0, lineTol: 1e-5, arcBulgeTol: 0.1, minSegLen: 1.0,
                doSpansToLines: true, doSpansToArcs: true, doSmoothJoints: true, smoothJointsMode: 4,
                doSpansToBeziers: true, targetDegrees: new List<int> { 2, 3, 5, 7 }, doMakeUniform: true,
                knotSplitMode: 2, doPolylineOutput: true,
                smoothLineMode: 1, smoothArcMode: 2, smoothNurbsMode: 2, smoothIncrAsNeeded: 0,
                smoothPreventExtraInflections: true, smoothPreserveInternalContinuity: true,
                smoothMaxInternalContinuity: 2, smoothPreserveOpenEnds: 2,
                uniformTargetDegrees: uniDegs, priorityMode: 1,
                bezierMatchInputDegree: false, uniformIncreaseSpans: true,
                convertToNonrational: true, preserveArcShapedCurves: true, preserveOtherRationalConics: true,
                absorbMicroSegments: true);

            using (Curve c36b = resG3.ResultCurve)
            {
                var pc36b = c36b as PolyCurve;
                Require(pc36b != null && pc36b.IsClosed && pc36b.SegmentCount == 4,
                    $"36b: Expected closed 4-segment PolyCurve, got {c36b?.GetType().Name} ({pc36b?.SegmentCount ?? 1} segs).");
                Require(resG3.MaxDev <= 1.0,
                    $"36b: Expected single-span Deg-7 G3 Bezier fit MaxDev <= 1.0, got {resG3.MaxDev:F5}.");

                var segs = ExtractStandaloneSegs(pc36b);
                try
                {
                    int lines = segs.Count(s => s is LineCurve);
                    int deg7Bez = segs.Count(s => s is NurbsCurve nc && !nc.IsRational && nc.SpanCount == 1 && nc.Degree == 7);
                    Require(lines == 2 && deg7Bez == 2,
                        $"36b: Expected 2 LineCurves + 2 single-span Deg-7 Beziers, got Lines={lines}, Deg7Beziers={deg7Bez}.");

                    for (int i = 0; i < 4; i++)
                    {
                        int next = (i + 1) % 4;
                        Require(api.AreAtContinuity(segs[i], true, segs[next], false, 3, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                            $"36b: Joint {i}->{next} did not reach G3 continuity.");

                        if (segs[i] is NurbsCurve ncG3)
                        {
                            double ratio = MaxBoundaryLegRatio(ncG3);
                            Require(ratio <= 1.35,
                                $"36b: Expected fair Deg-7 boundary CV leg ratio <= 1.35 at generous distTol=1.0, got {ratio:F2}.");

                            var g3S = EvalIntrinsicG3(ncG3, atT1: false);
                            var g3E = EvalIntrinsicG3(ncG3, atT1: true);
                            Require(g3S.CurvVec.Length <= 1e-7 && g3S.JerkPerp.Length <= 1e-6 &&
                                    g3E.CurvVec.Length <= 1e-7 && g3E.JerkPerp.Length <= 1e-6,
                                $"36b: Degree-7 Bezier seg[{i}] did not maintain zero curvature and zero d(kappa)/ds at line boundaries.");
                        }
                    }
                }
                finally { DisposeAll(segs); }
            }
        }
    }

    private static void T37_BudgetSharing_AndContinuityDotsSplit(BoundApi api)
    {
        Type simpLogicType = api.Assembly.GetType("CADacombs.Core.Curves.SimplifyCrvLogic", true);
        MethodInfo mi32 = simpLogicType.GetMethods(BindingFlags.Public | BindingFlags.Static)
            .FirstOrDefault(m => m.Name == "ExecutePipeline" && m.GetParameters().Length == 32);
        Require(mi32 != null, "37: 32-parameter SimplifyCrvLogic.ExecutePipeline overload not found.");

        (Curve ResultCurve, int OriginalSegments, int NewSegments, double MaxDev) Run32(
            Curve input, double distTol, int priorityMode, int smoothMode,
            int smoothArcMode, int budgetPct, bool doArcs = true, bool doBeziers = true, bool doUniform = true)
        {
            object raw = mi32.Invoke(null, new object[]
            {
                input, distTol, 5.0, 1e-5, 0.1, 1.0,
                true, doArcs, true, smoothMode,
                doBeziers, new List<int> { 2, 3, 5 }, doUniform, 2, true,
                1, smoothArcMode, 2, 0,
                true, true, 2, 2,
                new List<int> { 3, 5 }, priorityMode,
                false, true, true, true, true, true,
                budgetPct
            });
            Type rt = raw.GetType();
            return (
                (Curve)rt.GetField("Item1").GetValue(raw),
                (int)rt.GetField("Item2").GetValue(raw),
                (int)rt.GetField("Item3").GetValue(raw),
                (double)rt.GetField("Item4").GetValue(raw)
            );
        }

        // 37a. Mode 1 (JointContinuity) soft-reserve budget sharing at 50% and 75% on translated D1 (distTol = 0.25):
        // Both splits must reach 4/4 G2 with 2 LineCurves + 2 Deg-5 Beziers while honoring MaxDev <= 0.25.
        double eps = Math.Min(0.025 * 0.01, 0.02);
        Point3d a0 = new Point3d(4.0 + eps, 0.0, 0.0);
        Point3d a1 = new Point3d(18.0 - eps, 0.0, 0.0);
        Point3d b0 = new Point3d(18.0 + eps, 12.0, 0.0);
        Point3d b1 = new Point3d(4.0 - eps, 12.0, 0.0);

        using (PolyCurve tempPc = MakePoly(
            new LineCurve(a0, a1).ToNurbsCurve(),
            new ArcCurve(new Arc(a1, new Point3d(24.0 + eps, 6.0, 0.0), b0)).ToNurbsCurve(),
            new LineCurve(b0, b1).ToNurbsCurve(),
            new ArcCurve(new Arc(b1, new Point3d(-2.0 - eps, 6.0, 0.0), a0)).ToNurbsCurve()))
        using (NurbsCurve d1Input = tempPc.ToNurbsCurve())
        {
            d1Input.Transform(Transform.Translation(0.0, -102.0, 0.0));

            foreach (int pct in new[] { 50, 75 })
            {
                var res = Run32(d1Input, distTol: 0.25, priorityMode: 1, smoothMode: 1, smoothArcMode: 2, budgetPct: pct);
                using (Curve outCrv = res.ResultCurve)
                {
                    var pc = outCrv as PolyCurve;
                    Require(pc != null && pc.IsClosed && pc.SegmentCount == 4,
                        $"37a ({pct}%): Expected closed 4-segment PolyCurve, got {outCrv?.GetType().Name}.");
                    Require(res.MaxDev <= 0.25 + 1e-6,
                        $"37a ({pct}%): MaxDev {res.MaxDev:F5} exceeded distTol 0.25.");

                    var segs = ExtractStandaloneSegs(pc);
                    try
                    {
                        Require(segs.Count(s => s is LineCurve) == 2 &&
                                segs.Count(s => s is NurbsCurve nc && !nc.IsRational && nc.SpanCount == 1 && nc.Degree == 5) == 2,
                            $"37a ({pct}%): Expected 2 LineCurves + 2 single-span Deg-5 Beziers.");
                        for (int i = 0; i < 4; i++)
                        {
                            Require(api.AreAtContinuity(segs[i], true, segs[(i + 1) % 4], false, 2, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                                $"37a ({pct}%): Joint {i}->{(i + 1) % 4} did not reach G2.");
                        }
                    }
                    finally { DisposeAll(segs); }
                }
            }
        }

        // 37b. Mode 0 (SimplerCurveTypes) 100% fallback when primary soft reserve is too tight for an arc span:
        // Strictly convex perturbed quarter-arc (radial wave +/-0.08 on R=10) cannot fit within softTol=0.06 (50% of 0.12),
        // so the 100% fallback must still convert it to an ArcCurve within distTol=0.12 and smooth the Line-Arc joint to G1.
        var wavePts = new List<Point3d>();
        const int nWave = 17;
        for (int i = 0; i < nWave; i++)
        {
            double th = (0.5 * Math.PI) * (i / (double)(nWave - 1));
            double r = 10.0 + 0.08 * Math.Sin(4.0 * th);
            wavePts.Add(new Point3d(r * Math.Cos(th), r * Math.Sin(th), 0.0));
        }

        using (Curve waveCrv = Curve.CreateInterpolatedCurve(wavePts, 3))
        using (PolyCurve lineWavePc = MakePoly(new LineCurve(new Point3d(10.0, -10.0, 0.0), new Point3d(10.0, 0.0, 0.0)), waveCrv))
        {
            var resFallback = Run32(lineWavePc, distTol: 0.12, priorityMode: 0, smoothMode: 0, smoothArcMode: 1, budgetPct: 50,
                doArcs: true, doBeziers: false, doUniform: false);
            using (Curve outCrv = resFallback.ResultCurve)
            {
                var pc = outCrv as PolyCurve;
                Require(pc != null && pc.SegmentCount == 2,
                    $"37b: Expected 2-segment PolyCurve after 100% fallback, got {outCrv?.GetType().Name} ({pc?.SegmentCount ?? 1} segs).");
                Require(resFallback.MaxDev <= 0.12 + 1e-6,
                    $"37b: MaxDev {resFallback.MaxDev:F5} exceeded distTol 0.12.");

                var segs = ExtractStandaloneSegs(pc);
                try
                {
                    Require(segs[0] is LineCurve && segs[1] is ArcCurve,
                        $"37b: Expected LineCurve + ArcCurve via 100% fallback, got {segs[0].GetType().Name} + {segs[1].GetType().Name}.");
                    Require(api.AreAtContinuity(segs[0], true, segs[1], false, 1, VerifyPosTol, VerifyG1AngleDeg, VerifyG2CurvPct),
                        "37b: Line-Arc joint did not reach G1 continuity.");
                }
                finally { DisposeAll(segs); }
            }
        }

        // 37c. Continuity dots split: independent true-joint dropdown mode vs. NURBS internal-knot checkbox.
        MethodInfo miDots10 = api.OverlayHelperType.GetMethod("CollectContinuityDots", BindingFlags.Public | BindingFlags.Static);
        Require(miDots10 != null, "37c: CurvePreviewOverlayHelper.CollectContinuityDots method not found.");

        var ctrlPts = new List<Point3d>
        {
            new Point3d(0, 0, 0), new Point3d(4, 0, 0), new Point3d(8, 2, 0),
            new Point3d(12, 5, 0), new Point3d(16, 4, 0), new Point3d(20, 0, 0)
        };
        NurbsCurve multiSpan = NurbsCurve.Create(false, 3, ctrlPts); // 3 spans => 2 internal knots
        Require(multiSpan != null && multiSpan.SpanCount == 3, $"37c: Setup expected 3 spans, got {multiSpan?.SpanCount ?? -1}.");
        using (PolyCurve pcDots = MakePoly(new LineCurve(new Point3d(-8, 0, 0), new Point3d(0, 0, 0)), multiSpan))
        {

            object modeAll = Enum.ToObject(api.PinModeEnumType, 0);
            object modeOff = Enum.ToObject(api.PinModeEnumType, 2);
            var listArg = new List<Curve> { pcDots };

            int CountDots(object jMode, bool showInternal)
            {
                var res = miDots10.Invoke(null, new object[]
                {
                    listArg, jMode, 2, 5.0, 0.01, 1.0, 2.0, 5.0, showInternal, false
                }) as System.Collections.ICollection;
                return res != null ? res.Count : -1;
            }

            int jointsOnly = CountDots(modeAll, false);
            int knotsOnly = CountDots(modeOff, true);
            int bothOn = CountDots(modeAll, true);
            int bothOff = CountDots(modeOff, false);

            Require(jointsOnly == 1, $"37c: Expected 1 true-joint dot (internal knots off), got {jointsOnly}.");
            Require(knotsOnly == 2, $"37c: Expected 2 internal-knot dots (joints off), got {knotsOnly}.");
            Require(bothOn == 3, $"37c: Expected 3 total dots (both on), got {bothOn}.");
            Require(bothOff == 0, $"37c: Expected 0 dots (both off), got {bothOff}.");
        }
    }

    private static void T38_ConnectCrv_ClosestPointFallbackToggle(BoundApi api)
    {
        Require(api.ConnectLogicType != null, "38: CurveConnectLogic not found.");

        MethodInfo miTryEndsFb = api.ConnectLogicType.GetMethod("TryConnectCurveEndsWithFallback", BindingFlags.Public | BindingFlags.Static);
        MethodInfo miTryOwnFb = api.ConnectLogicType.GetMethod("TryConnectOwnEndsWithFallback", BindingFlags.Public | BindingFlags.Static);
        Require(miTryEndsFb != null && miTryOwnFb != null,
            "38: TryConnectCurveEndsWithFallback / TryConnectOwnEndsWithFallback not found on CurveConnectLogic.");

        // 38a. 3D skew non-intersecting lines (Z=0 vs Z=0.5):
        //      ClosestPointFallback=false -> fails without modifying either curve
        //      ClosestPointFallback=true  -> extends to 3D closest approach (gap ~ 0.5)
        using (var skewA = new LineCurve(new Point3d(0, 0, 0), new Point3d(8, 0, 0)))
        using (var skewB = new LineCurve(new Point3d(10, -6, 0.5), new Point3d(10, -2, 0.5)))
        {
            object[] argsNoFb =
            {
                skewA, true, skewB, true,
                1e-4, double.MaxValue,
                (Point3d?)new Point3d(6, 0, 0), (Point3d?)new Point3d(10, -3, 0.5),
                false,
                null, null, 0.0, string.Empty, false
            };
            bool okNoFb = (bool)miTryEndsFb.Invoke(null, argsNoFb);
            using (Curve outANoFb = (Curve)argsNoFb[9])
            using (Curve outBNoFb = (Curve)argsNoFb[10])
            {
                string logNoFb = (string)argsNoFb[12];
                Require(!okNoFb && outANoFb == null && outBNoFb == null,
                    "38a: Expected 3D skew lines to fail cleanly when ClosestPointFallback=false.");
                Require(string.Equals(logNoFb, "Curves do not intersect.", StringComparison.Ordinal),
                    $"38a: Unexpected failure message '{logNoFb}'.");
            }

            object[] argsWithFb =
            {
                skewA, true, skewB, true,
                1e-4, double.MaxValue,
                (Point3d?)new Point3d(6, 0, 0), (Point3d?)new Point3d(10, -3, 0.5),
                true,
                null, null, 0.0, string.Empty, false
            };
            bool okWithFb = (bool)miTryEndsFb.Invoke(null, argsWithFb);
            using (Curve outAFb = (Curve)argsWithFb[9])
            using (Curve outBFb = (Curve)argsWithFb[10])
            {
                double gapFb = (double)argsWithFb[11];
                Require(okWithFb && outAFb is LineCurve && outBFb is LineCurve,
                    "38a: Expected 3D skew lines to connect to closest approach when ClosestPointFallback=true.");
                Require(Math.Abs(gapFb - 0.5) <= 1e-5,
                    $"38a: Expected closest-approach gap ~0.5, got {gapFb:G6}.");
                Require(outAFb.PointAtEnd.DistanceTo(new Point3d(10, 0, 0)) <= 1e-6 &&
                        outBFb.PointAtEnd.DistanceTo(new Point3d(10, 0, 0.5)) <= 1e-6,
                    "38a: Skew endpoints did not land at expected closest-approach points (10,0,0) and (10,0,0.5).");
            }
        }

        // 38b. Coplanar converging lines whose intersection at (20, 0, 0) requires iterative extension
        //      beyond baseExt: ClosestPointFallback=false must still extend iteratively and connect cleanly.
        using (var convA = new LineCurve(new Point3d(0, 0, 0), new Point3d(4, 0, 0)))
        using (var convB = new LineCurve(new Point3d(0, 2, 0), new Point3d(4, 1.6, 0)))
        {
            object[] argsConv =
            {
                convA, true, convB, true,
                1e-4, double.MaxValue,
                (Point3d?)new Point3d(3, 0, 0), (Point3d?)new Point3d(3, 1.7, 0),
                false,
                null, null, 0.0, string.Empty, false
            };
            bool okConv = (bool)miTryEndsFb.Invoke(null, argsConv);
            using (Curve outA = (Curve)argsConv[9])
            using (Curve outB = (Curve)argsConv[10])
            {
                double gap = (double)argsConv[11];
                Require(okConv && outA is LineCurve && outB is LineCurve && gap <= 1e-8,
                    $"38b: Expected long-range coplanar lines to intersect with ClosestPointFallback=false (ok={okConv}, gap={gap:E3}).");
                Require(outA.PointAtEnd.DistanceTo(new Point3d(20, 0, 0)) <= 1e-5 &&
                        outB.PointAtEnd.DistanceTo(new Point3d(20, 0, 0)) <= 1e-5,
                    "38b: Coplanar converging lines did not meet at (20,0,0).");
            }
        }

        // 38c. 3D skew open 3-segment PolyCurve self-connect:
        //      ClosestPointFallback=false -> fails cleanly without modifying the curve
        //      ClosestPointFallback=true  -> extends to closest approach (gap ~ 0.5, remains open)
        using (PolyCurve skewU = MakePoly(
            new LineCurve(new Point3d(2, 0, 0), new Point3d(10, 0, 0)),
            new LineCurve(new Point3d(10, 0, 0), new Point3d(10, 8, 0.5)),
            new LineCurve(new Point3d(10, 8, 0.5), new Point3d(2, 2, 0.5))))
        {
            object[] argsNoFb =
            {
                skewU, 1e-4, double.MaxValue,
                (Point3d?)new Point3d(3, 0, 0), (Point3d?)new Point3d(3, 2.75, 0.5),
                true, 0.002,
                false,
                null, 0.0, 0.0, false, string.Empty, false
            };
            bool okNoFb = (bool)miTryOwnFb.Invoke(null, argsNoFb);
            using (Curve outNoFb = (Curve)argsNoFb[8])
            {
                bool closedNoFb = (bool)argsNoFb[11];
                string logNoFb = (string)argsNoFb[12];
                Require(!okNoFb && outNoFb == null && !closedNoFb,
                    "38c: Expected 3D skew PolyCurve self-connect to fail cleanly when ClosestPointFallback=false.");
                Require(string.Equals(logNoFb, "Polycurve ends do not intersect.", StringComparison.Ordinal),
                    $"38c: Unexpected failure message '{logNoFb}'.");
            }

            object[] argsWithFb =
            {
                skewU, 1e-4, double.MaxValue,
                (Point3d?)new Point3d(3, 0, 0), (Point3d?)new Point3d(3, 2.75, 0.5),
                true, 0.002,
                true,
                null, 0.0, 0.0, false, string.Empty, false
            };
            bool okWithFb = (bool)miTryOwnFb.Invoke(null, argsWithFb);
            using (Curve outFb = (Curve)argsWithFb[8])
            {
                double gapFb = (double)argsWithFb[10];
                bool closedFb = (bool)argsWithFb[11];
                Require(okWithFb && outFb != null && !closedFb && !outFb.IsClosed && Math.Abs(gapFb - 0.5) <= 1e-5,
                    $"38c: Expected 3D skew PolyCurve self-connect to reach closest approach (~0.5) when ClosestPointFallback=true (ok={okWithFb}, gap={gapFb:G6}).");
            }
        }

        // 38d. Coplanar intersecting open 3-segment PolyCurve self-connect with ClosestPointFallback=false:
        //      Must still connect and close cleanly while preserving all 3 LineCurve segments.
        using (PolyCurve openTri = MakePoly(
            new LineCurve(new Point3d(2, 0, 0), new Point3d(10, 0, 0)),
            new LineCurve(new Point3d(10, 0, 0), new Point3d(10, 8, 0)),
            new LineCurve(new Point3d(10, 8, 0), new Point3d(2, 2, 0))))
        {
            object[] args =
            {
                openTri, 1e-4, double.MaxValue,
                (Point3d?)new Point3d(3, 0, 0), (Point3d?)new Point3d(3, 2.75, 0),
                true, 0.002,
                false,
                null, 0.0, 0.0, false, string.Empty, false
            };
            bool ok = (bool)miTryOwnFb.Invoke(null, args);
            using (Curve res = (Curve)args[8])
            {
                double resGap = (double)args[10];
                bool closed = (bool)args[11];
                var outPc = res as PolyCurve;
                Require(ok && outPc != null && closed && outPc.IsClosed && resGap <= 1e-9,
                    $"38d: Expected coplanar PolyCurve to self-connect and close with ClosestPointFallback=false (ok={ok}, closed={closed}, gap={resGap:E3}).");
                Require(outPc.SegmentCount == 3 &&
                        outPc.SegmentCurve(0) is LineCurve &&
                        outPc.SegmentCurve(1) is LineCurve &&
                        outPc.SegmentCurve(2) is LineCurve,
                    "38d: Self-connected PolyCurve did not preserve 3 LineCurve segments.");
            }
        }
    }
}




