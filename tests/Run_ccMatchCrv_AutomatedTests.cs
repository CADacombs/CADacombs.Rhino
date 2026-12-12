// #! csharp
#pragma warning disable CS1701, CS1702

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.PlugIns;

MatchCrvInvariantRunner.Run(RhinoDoc.ActiveDoc);

public static class MatchCrvInvariantRunner
{
    // Primary 18-parameter delegates (with nurbsMode)
    private delegate (Curve Result, string ErrorMsg) MatchOneDelegate(
        Curve crvToMod, Curve crvRef, bool modT1, bool refT1,
        int continuity, int preserveOtherEnd, int lineMode, int arcMode, int nurbsMode, int incrAsNeeded,
        double devTol, bool preventExtraInflections, bool preserveInternalContinuity, int maxInternalContinuity,
        double posTol, double angleTolDeg, double curvTolPct, bool debug);

    private delegate (Curve ResultA, Curve ResultB, string ErrorMsg) MatchBothDelegate(
        Curve crvA, Curve crvB, bool modT1_A, bool modT1_B,
        int continuity, int preserveOtherEnd, int lineMode, int arcMode, int nurbsMode, int incrAsNeeded,
        double devTol, bool preventExtraInflections, bool preserveInternalContinuity, int maxInternalContinuity,
        double posTol, double angleTolDeg, double curvTolPct, bool debug);

    // Legacy 17-parameter delegates (backward-compatibility check)
    private delegate (Curve Result, string ErrorMsg) MatchOneLegacy17Delegate(
        Curve crvToMod, Curve crvRef, bool modT1, bool refT1,
        int continuity, int preserveOtherEnd, int lineMode, int arcMode, int incrAsNeeded,
        double devTol, bool preventExtraInflections, bool preserveInternalContinuity, int maxInternalContinuity,
        double posTol, double angleTolDeg, double curvTolPct, bool debug);

    private delegate (Curve ResultA, Curve ResultB, string ErrorMsg) MatchBothLegacy17Delegate(
        Curve crvA, Curve crvB, bool modT1_A, bool modT1_B,
        int continuity, int preserveOtherEnd, int lineMode, int arcMode, int incrAsNeeded,
        double devTol, bool preventExtraInflections, bool preserveInternalContinuity, int maxInternalContinuity,
        double posTol, double angleTolDeg, double curvTolPct, bool debug);

    private delegate bool AreAtContDelegate(
        Curve cA, bool bT1WorkEndA, Curve cB, bool bT1WorkEndB,
        int targetContinuity, double posTol, double angleTolDeg, double curvatureMagTolPct);

    private delegate double MaxDevDelegate(Curve a, Curve b);
    private delegate double EndSegAvgDevDelegate(Curve original, Curve modified, bool workIsT1, int sampleCount);
    private delegate string PickErrDelegate(string errFirst, string errSecond, string errBoth);

    private sealed class BoundApi
    {
        public MatchOneDelegate MatchOne;
        public MatchBothDelegate MatchBoth;
        public MatchOneLegacy17Delegate MatchOneLegacy17;
        public MatchBothLegacy17Delegate MatchBothLegacy17;
        public AreAtContDelegate AreAtContinuity;
        public MaxDevDelegate GetMaxDev;
        public EndSegAvgDevDelegate GetEndSegAvgDev;
        public PickErrDelegate PickBestError;
        public MethodInfo GetContVectorsAt;
        public MethodInfo GetContLevel;
        public double DefaultPosTol;
        public double DefaultAngleTolDeg;
        public double DefaultCurvTolPct;

        public int MeasureKnotContinuity(NurbsCurve nc, double t, double posTol, double angDeg, double curvPct)
        {
            if (GetContVectorsAt != null && GetContLevel != null)
            {
                object vBelow = GetContVectorsAt.Invoke(null, new object[] { nc, t, CurveEvaluationSide.Below });
                object vAbove = GetContVectorsAt.Invoke(null, new object[] { nc, t, CurveEvaluationSide.Above });
                object boxedLevel = GetContLevel.Invoke(null, new object[] { vBelow, vAbove, posTol, angDeg, angDeg, curvPct });
                return boxedLevel is int lvl ? lvl : 0;
            }
            return MeasureInternalKnotContinuityFallback(nc, t, posTol, angDeg, curvPct);
        }
    }

    private sealed class TestCaseDef : IDisposable
    {
        public string Id;
        public string Title;
        public Curve CrvA;
        public bool PickT1_A;
        public Curve CrvB;
        public bool PickT1_B;
        public bool ExpectClosedRejection;

        public void Dispose()
        {
            CrvA?.Dispose();
            CrvB?.Dispose();
        }
    }

    private sealed class FailureRecord : IDisposable
    {
        public string CaseId;
        public string Category;
        public string ConfigSummary;
        public string Message;
        public Curve OrigA;
        public Curve OrigB;
        public Curve ResA;
        public Curve ResB;

        public void Dispose()
        {
            OrigA?.Dispose();
            OrigB?.Dispose();
            ResA?.Dispose();
            ResB?.Dispose();
        }
    }

    private const double VerifyPosTol = 1e-5;
    private const double VerifyAngleDeg = 1e-2;
    private const double VerifyAngleRad = VerifyAngleDeg * Math.PI / 180.0;
    private const double VerifyCurvRel = 0.005; // 0.5% relative curvature tolerance
    // Set QuickMode = true for fast (~15-25s Debug) day-to-day regression runs across all 54 cases;
    // set QuickMode = false for the full deduplicated pre-release sweep.
    private const bool QuickMode = false;

    private const double VerifyCurvAbsFloor = 1e-5;
    private const int MaxVisualFailures = 48;

    private static readonly HashSet<string> QuickOrientCaseIds = new HashSet<string>
    {
        "L01", "L04",
        "AL01", "AL02",
        "AA01", "AA06",
        "LN01", "AN01",
        "NN01", "NN03", "NN06",
        "DP01", "DP02",
        "3D02", "3D04", "3D05",
        "PC01", "PC05",
        "EC01", "EC02", "EC05", "EC06"
    };

    private static readonly HashSet<string> QuickExtraModeCaseIds = new HashSet<string>
    {
        "L01", "AL01", "AA01", "LN01", "AN01", "NN01", "NN03", "PC05", "EC06"
    };

    private static readonly HashSet<string> QuickG3KnotCaseIds = new HashSet<string>
    {
        "NN03", "LN03", "3D05", "PC05", "EC06"
    };

    private static readonly string[] ContNames = { "G0", "G1", "G2" };
    private static readonly string[] PresNames = { "None", "Pos", "Tan", "Curv" };
    private static readonly string[] LineNames = { "Lock", "KeepLine", "ToNURBS" };
    private static readonly string[] ArcNames = { "Lock", "KeepArc", "ToNURBS" };
    private static readonly string[] NurbsNames = { "Lock", "ExtTrim", "Deform" };

    public static void Run(RhinoDoc doc)
    {
        if (doc == null)
        {
            RhinoApp.WriteLine("[ccMatchCrv Tests] No active Rhino document.");
            return;
        }

        BoundApi api = BindCadacombsApi();
        if (api == null)
            return;

        var sw = Stopwatch.StartNew();
        var cases = BuildAllTestCases();
        var failures = new List<FailureRecord>();
        var warnings = new List<string>();
        var csvRows = new List<string>
        {
            "Status,CaseId,Category,Config,Detail"
        };

        int totalExecutions = 0;
        int totalAssertions = 0;

        void RecordFailure(string caseId, string category, string config, string msg, Curve oA = null, Curve oB = null, Curve rA = null, Curve rB = null)
        {
            failures.Add(new FailureRecord
            {
                CaseId = caseId,
                Category = category,
                ConfigSummary = config,
                Message = msg,
                OrigA = oA?.DuplicateCurve(),
                OrigB = oB?.DuplicateCurve(),
                ResA = rA?.DuplicateCurve(),
                ResB = rB?.DuplicateCurve()
            });
            csvRows.Add($"FAIL,{EscapeCsv(caseId)},{EscapeCsv(category)},{EscapeCsv(config)},{EscapeCsv(msg)}");
        }

        void RecordWarning(string caseId, string config, string msg)
        {
            warnings.Add($"{caseId} [{config}]: {msg}");
            csvRows.Add($"WARN,{EscapeCsv(caseId)},Advisory,{EscapeCsv(config)},{EscapeCsv(msg)}");
        }

        string modeTag = QuickMode ? "QUICK" : "FULL";
        RhinoApp.WriteLine("======================================================================");
        RhinoApp.WriteLine($"[ccMatchCrv Automated Runner v2 | Mode: {modeTag}] Starting invariant sweep across {cases.Count} cases...");

        try
        {
            // ----------------------------------------------------------------------
            // 0. LEGACY 17-PARAMETER BACKWARD-COMPATIBILITY OVERLOAD CHECK
            // ----------------------------------------------------------------------
            if (api.MatchOneLegacy17 != null && api.MatchBothLegacy17 != null)
            {
                TestCaseDef nnCase = cases.FirstOrDefault(c => c.Id == "NN01");
                if (nnCase != null)
                {
                    totalExecutions += 4;
                    totalAssertions += 2;

                    var legOne = api.MatchOneLegacy17(
                        nnCase.CrvA, nnCase.CrvB, nnCase.PickT1_A, nnCase.PickT1_B,
                        1, 2, 1, 1, 0, double.MaxValue, true, true, 2,
                        api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct, false);
                    var curOne = api.MatchOne(
                        nnCase.CrvA, nnCase.CrvB, nnCase.PickT1_A, nnCase.PickT1_B,
                        1, 2, 1, 1, 2, 0, double.MaxValue, true, true, 2,
                        api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct, false);

                    var legBoth = api.MatchBothLegacy17(
                        nnCase.CrvA, nnCase.CrvB, nnCase.PickT1_A, nnCase.PickT1_B,
                        1, 2, 1, 1, 0, double.MaxValue, true, true, 2,
                        api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct, false);
                    var curBoth = api.MatchBoth(
                        nnCase.CrvA, nnCase.CrvB, nnCase.PickT1_A, nnCase.PickT1_B,
                        1, 2, 1, 1, 2, 0, double.MaxValue, true, true, 2,
                        api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct, false);

                    try
                    {
                        if (legOne.Result == null || curOne.Result == null || api.GetMaxDev(legOne.Result, curOne.Result) > 1e-9)
                            RecordFailure("NN01", "Legacy17Overload", "MatchOneCurve", "17-param overload diverged from 18-param nurbsMode=Deform.", nnCase.CrvA, nnCase.CrvB, legOne.Result, curOne.Result);
                        if (legBoth.ResultA == null || curBoth.ResultA == null || api.GetMaxDev(legBoth.ResultA, curBoth.ResultA) > 1e-9)
                            RecordFailure("NN01", "Legacy17Overload", "MatchBothCurves", "17-param overload diverged from 18-param nurbsMode=Deform.", nnCase.CrvA, nnCase.CrvB, legBoth.ResultA, curBoth.ResultA);
                        if (curOne.Result != null)
                        {
                            totalAssertions++;
                            double endDevSanity = api.GetEndSegAvgDev(nnCase.CrvA, curOne.Result, nnCase.PickT1_A, 50);
                            if (double.IsNaN(endDevSanity) || double.IsInfinity(endDevSanity) || endDevSanity < 0.0)
                                RecordFailure("NN01", "EndSegAvgDev", "Sanity", $"Invalid GetEndSegAvgDev value: {endDevSanity:G}.", nnCase.CrvA, nnCase.CrvB, curOne.Result, null);
                        }
                    }
                    finally
                    {
                        legOne.Result?.Dispose();
                        curOne.Result?.Dispose();
                        legBoth.ResultA?.Dispose(); legBoth.ResultB?.Dispose();
                        curBoth.ResultA?.Dispose(); curBoth.ResultB?.Dispose();
                    }
                }
            }

            // 9 core (LineMode, ArcMode, NurbsMode, Incr) combinations covering Lock, Extend/Trim, Deform & input-type scoping
            var modeConfigs = new (int LineMode, int ArcMode, int NurbsMode, int Incr)[]
            {
                (0, 0, 0, 0), // Lock all three curve types
                (1, 1, 0, 0), // KeepLine + KeepArc + NURBS=Lock
                (2, 2, 0, 0), // Line/Arc=ToNURBS + NURBS=Lock (verifies converted primitives still deform!)
                (1, 1, 1, 0), // KeepLine + KeepArc + NURBS=Extend/Trim
                (2, 2, 1, 0), // Line/Arc=ToNURBS + NURBS=Extend/Trim
                (1, 1, 2, 0), // Default: KeepLine + KeepArc + NURBS=Deform (Incr = Deg)
                (2, 2, 2, 0), // ConvertToNURBS + NURBS=Deform (Incr = Deg)
                (2, 2, 2, 1), // ConvertToNURBS + NURBS=Deform (Incr = SpanCt)
                (2, 2, 2, 2)  // ConvertToNURBS + NURBS=Deform (Incr = None)
            };

            for (int cIdx = 0; cIdx < cases.Count; cIdx++)
            {
                TestCaseDef tc = cases[cIdx];
                if (cIdx % 6 == 0) RhinoApp.Wait();

                // ------------------------------------------------------------------
                // 1. CLOSED CURVE GUARD VERIFICATION
                // ------------------------------------------------------------------
                if (tc.ExpectClosedRejection)
                {
                    totalExecutions += 2;
                    totalAssertions += 2;
                    var closedOne = api.MatchOne(
                        tc.CrvA, tc.CrvB, tc.PickT1_A, tc.PickT1_B,
                        1, 2, 1, 1, 2, 0, double.MaxValue, true, true, 2,
                        api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct, false);

                    var closedBoth = api.MatchBoth(
                        tc.CrvA, tc.CrvB, tc.PickT1_A, tc.PickT1_B,
                        1, 2, 1, 1, 2, 0, double.MaxValue, true, true, 2,
                        api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct, false);

                    if (closedOne.Result != null || string.IsNullOrEmpty(closedOne.ErrorMsg) ||
                        closedOne.ErrorMsg.IndexOf("closed", StringComparison.OrdinalIgnoreCase) < 0)
                    {
                        RecordFailure(tc.Id, "ClosedGuard", "MatchOneCurve",
                            $"Expected closed-curve rejection, got Result={(closedOne.Result != null)} Err='{closedOne.ErrorMsg}'",
                            tc.CrvA, tc.CrvB, closedOne.Result, null);
                    }
                    if (closedBoth.ResultA != null || closedBoth.ResultB != null || string.IsNullOrEmpty(closedBoth.ErrorMsg) ||
                        closedBoth.ErrorMsg.IndexOf("closed", StringComparison.OrdinalIgnoreCase) < 0)
                    {
                        RecordFailure(tc.Id, "ClosedGuard", "MatchBothCurves",
                            $"Expected closed-curve rejection, got ResultA={(closedBoth.ResultA != null)} ResultB={(closedBoth.ResultB != null)} Err='{closedBoth.ErrorMsg}'",
                            tc.CrvA, tc.CrvB, closedBoth.ResultA, closedBoth.ResultB);
                    }

                    closedOne.Result?.Dispose();
                    closedBoth.ResultA?.Dispose();
                    closedBoth.ResultB?.Dispose();
                    continue;
                }

                // Precompute whether the pair already satisfies G0 / G1 / G2 at machine defaults
                bool[] alreadyAtG = new bool[3];
                for (int g = 0; g <= 2; g++)
                {
                    alreadyAtG[g] = api.AreAtContinuity(
                        tc.CrvA, tc.PickT1_A, tc.CrvB, tc.PickT1_B,
                        g, api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct);
                }

                bool hasLineOrArc, hasGeneralNurbs;
                InspectWorkingLeafKinds(tc, out hasLineOrArc, out hasGeneralNurbs);
                bool isScopingSanity = (tc.Id == "AL01" || tc.Id == "NN01");
                bool isQuickExtra = QuickExtraModeCaseIds.Contains(tc.Id);
                bool isQuickOrient = QuickOrientCaseIds.Contains(tc.Id);

                // ------------------------------------------------------------------
                // 2. CORE COMBINATORIAL MATRIX + MONOTONICITY + INLINE ORIENTATION
                // ------------------------------------------------------------------
                using (Curve revA = tc.CrvA.DuplicateCurve())
                using (Curve revB = tc.CrvB.DuplicateCurve())
                {
                    revA.Reverse();
                    revB.Reverse();

                    foreach (var mc in modeConfigs)
                    {
                        // Zero-coverage-loss deduplication: skip mode variations that execute identical paths
                        if (!hasGeneralNurbs && !isScopingSanity)
                        {
                            if ((mc.LineMode == 1 && mc.ArcMode == 1 && mc.NurbsMode != 2) ||
                                (mc.LineMode == 2 && mc.ArcMode == 2 && mc.NurbsMode != 2))
                                continue;
                        }
                        if (!hasLineOrArc && !isScopingSanity)
                        {
                            if (mc.LineMode == 2 && mc.ArcMode == 2 && mc.Incr == 0)
                                continue;
                        }

                        // QuickMode trimming: keep all 54 cases & core modes, run extra modes on representative cases
                        if (QuickMode && !isQuickExtra)
                        {
                            if ((mc.LineMode == 2 && mc.ArcMode == 2 && mc.NurbsMode != 2) ||
                                (mc.LineMode == 2 && mc.ArcMode == 2 && mc.NurbsMode == 2 && mc.Incr != 0))
                                continue;
                        }

                        bool isTruncatedLock = QuickMode && !isQuickExtra &&
                                               mc.LineMode == 0 && mc.ArcMode == 0 && mc.NurbsMode == 0;

                        bool isOrientConfig = mc.Incr == 0 &&
                            ((mc.LineMode == 1 && mc.ArcMode == 1 && mc.NurbsMode == 2) ||
                             (mc.LineMode == 2 && mc.ArcMode == 2 && mc.NurbsMode == 2) ||
                             (mc.LineMode == 1 && mc.ArcMode == 1 && mc.NurbsMode == 1));
                        bool runOrientForConfig = isOrientConfig && (!QuickMode || isQuickOrient);

                        bool[,,] successGrid = new bool[4, 3, 4];

                        for (int cont = 0; cont <= 2; cont++)
                        {
                            for (int pres = 0; pres <= 3; pres++)
                            {
                                if (isTruncatedLock && (cont != 1 || pres != 2))
                                    continue;

                                string baseCfg = $"{ContNames[cont]}|Pres={PresNames[pres]}|L={LineNames[mc.LineMode]}|A={ArcNames[mc.ArcMode]}|N={NurbsNames[mc.NurbsMode]}|Incr={mc.Incr}";

                                (Curve Result, string ErrorMsg) rFirst = default;
                                (Curve Result, string ErrorMsg) rSecond = default;
                                (Curve ResultA, Curve ResultB, string ErrorMsg) rBoth = default;

                                try
                                {
                                    totalExecutions += 3;
                                    rFirst = api.MatchOne(
                                        tc.CrvA, tc.CrvB, tc.PickT1_A, tc.PickT1_B,
                                        cont, pres, mc.LineMode, mc.ArcMode, mc.NurbsMode, mc.Incr,
                                        double.MaxValue, false, false, 2,
                                        api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct, false);

                                    rSecond = api.MatchOne(
                                        tc.CrvB, tc.CrvA, tc.PickT1_B, tc.PickT1_A,
                                        cont, pres, mc.LineMode, mc.ArcMode, mc.NurbsMode, mc.Incr,
                                        double.MaxValue, false, false, 2,
                                        api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct, false);

                                    rBoth = api.MatchBoth(
                                        tc.CrvA, tc.CrvB, tc.PickT1_A, tc.PickT1_B,
                                        cont, pres, mc.LineMode, mc.ArcMode, mc.NurbsMode, mc.Incr,
                                        double.MaxValue, false, false, 2,
                                        api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct, false);
                                }
                                catch (Exception ex)
                                {
                                    RecordFailure(tc.Id, "Exception", baseCfg, ex.Message, tc.CrvA, tc.CrvB);
                                    rFirst.Result?.Dispose();
                                    rSecond.Result?.Dispose();
                                    rBoth.ResultA?.Dispose();
                                    rBoth.ResultB?.Dispose();
                                    continue;
                                }

                                try
                                {
                                    totalAssertions++;
                                    VerifyExecutionInvariants(
                                        api, tc.Id, $"First|{baseCfg}",
                                        tc.CrvA, tc.PickT1_A, tc.CrvB, tc.PickT1_B,
                                        rFirst.Result, null, rFirst.ErrorMsg,
                                        cont, pres, mc.LineMode, mc.ArcMode, mc.NurbsMode, mc.Incr,
                                        double.MaxValue, false, false, 2, true, false,
                                        RecordFailure, RecordWarning);

                                    totalAssertions++;
                                    VerifyExecutionInvariants(
                                        api, tc.Id, $"Second|{baseCfg}",
                                        tc.CrvA, tc.PickT1_A, tc.CrvB, tc.PickT1_B,
                                        null, rSecond.Result, rSecond.ErrorMsg,
                                        cont, pres, mc.LineMode, mc.ArcMode, mc.NurbsMode, mc.Incr,
                                        double.MaxValue, false, false, 2, false, true,
                                        RecordFailure, RecordWarning);

                                    totalAssertions++;
                                    VerifyExecutionInvariants(
                                        api, tc.Id, $"Avg|{baseCfg}",
                                        tc.CrvA, tc.PickT1_A, tc.CrvB, tc.PickT1_B,
                                        rBoth.ResultA, rBoth.ResultB, rBoth.ErrorMsg,
                                        cont, pres, mc.LineMode, mc.ArcMode, mc.NurbsMode, mc.Incr,
                                        double.MaxValue, false, false, 2, true, true,
                                        RecordFailure, RecordWarning);

                                    bool anyProduced = (rFirst.Result != null) || (rSecond.Result != null) ||
                                                       (rBoth.ResultA != null) || (rBoth.ResultB != null);

                                    if (!anyProduced)
                                    {
                                        string pickedErr = api.PickBestError(rFirst.ErrorMsg, rSecond.ErrorMsg, rBoth.ErrorMsg);
                                        if (string.IsNullOrWhiteSpace(pickedErr))
                                            RecordFailure(tc.Id, "EmptyError", $"MinDev|{baseCfg}", "All solvers returned null without an error message.", tc.CrvA, tc.CrvB);
                                    }

                                    successGrid[0, cont, pres] = alreadyAtG[cont] || rFirst.Result != null;
                                    successGrid[1, cont, pres] = alreadyAtG[cont] || rSecond.Result != null;
                                    successGrid[2, cont, pres] = alreadyAtG[cont] || (rBoth.ResultA != null || rBoth.ResultB != null);
                                    successGrid[3, cont, pres] = alreadyAtG[cont] || anyProduced;

                                    // Inline orientation invariance: reuse rFirst & rBoth so forward calls are never duplicated
                                    if (runOrientForConfig && !alreadyAtG[cont] && (!QuickMode || pres == 1 || pres == 2))
                                    {
                                        (Curve Result, string ErrorMsg) revOne = default;
                                        (Curve ResultA, Curve ResultB, string ErrorMsg) revBoth = default;
                                        string oCfg = $"Orient|{ContNames[cont]}|Pres={PresNames[pres]}|L={LineNames[mc.LineMode]}|A={ArcNames[mc.ArcMode]}|N={NurbsNames[mc.NurbsMode]}";

                                        try
                                        {
                                            totalExecutions += 2;
                                            totalAssertions += 2;

                                            revOne = api.MatchOne(
                                                revA, revB, !tc.PickT1_A, !tc.PickT1_B,
                                                cont, pres, mc.LineMode, mc.ArcMode, mc.NurbsMode, 0,
                                                double.MaxValue, false, false, 2,
                                                api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct, false);

                                            revBoth = api.MatchBoth(
                                                revA, revB, !tc.PickT1_A, !tc.PickT1_B,
                                                cont, pres, mc.LineMode, mc.ArcMode, mc.NurbsMode, 0,
                                                double.MaxValue, false, false, 2,
                                                api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct, false);

                                            if ((rFirst.Result != null) != (revOne.Result != null))
                                            {
                                                RecordFailure(tc.Id, "OrientationInvariance", $"First|{oCfg}",
                                                    $"Forward returned {(rFirst.Result != null)}, but Reversed returned {(revOne.Result != null)}.",
                                                    tc.CrvA, tc.CrvB, rFirst.Result, revOne.Result);
                                            }
                                            else if (rFirst.Result != null && pres >= 2)
                                            {
                                                using (Curve revReoriented = revOne.Result.DuplicateCurve())
                                                {
                                                    revReoriented.Reverse();
                                                    double diff = api.GetMaxDev(rFirst.Result, revReoriented);
                                                    if (diff > 1e-3)
                                                    {
                                                        RecordFailure(tc.Id, "OrientationGeometryMismatch", $"First|{oCfg}",
                                                            $"Reversed curve geometry differed by MaxDev={diff:G4}.",
                                                            tc.CrvA, tc.CrvB, rFirst.Result, revReoriented);
                                                    }
                                                }
                                            }

                                            bool okFwdB = rBoth.ResultA != null || rBoth.ResultB != null;
                                            bool okRevB = revBoth.ResultA != null || revBoth.ResultB != null;
                                            if (okFwdB != okRevB)
                                            {
                                                RecordFailure(tc.Id, "OrientationInvariance", $"Avg|{oCfg}",
                                                    $"Forward Both returned {okFwdB}, but Reversed Both returned {okRevB}.",
                                                    tc.CrvA, tc.CrvB, rBoth.ResultA ?? revBoth.ResultA, rBoth.ResultB ?? revBoth.ResultB);
                                            }
                                        }
                                        catch (Exception ex)
                                        {
                                            RecordFailure(tc.Id, "Exception", oCfg, ex.Message, tc.CrvA, tc.CrvB);
                                        }
                                        finally
                                        {
                                            revOne.Result?.Dispose();
                                            revBoth.ResultA?.Dispose();
                                            revBoth.ResultB?.Dispose();
                                        }
                                    }
                                }
                                finally
                                {
                                    rFirst.Result?.Dispose();
                                    rSecond.Result?.Dispose();
                                    rBoth.ResultA?.Dispose();
                                    rBoth.ResultB?.Dispose();
                                }
                            }
                        }

                        // Continuity & Preserve Monotonicity across the grid (when full grid ran and Incr != None)
                        if (mc.Incr != 2 && !isTruncatedLock)
                        {
                            string[] slotNames = { "First", "Second", "Avg", "MinDev" };
                            for (int s = 0; s < 4; s++)
                            {
                                // Continuity monotonicity: G2 => G1 => G0
                                for (int pres = 0; pres <= 3; pres++)
                                {
                                    for (int hiC = 2; hiC >= 1; hiC--)
                                    {
                                        if (!successGrid[s, hiC, pres]) continue;
                                        for (int loC = hiC - 1; loC >= 0; loC--)
                                        {
                                            totalAssertions++;
                                            if (!successGrid[s, loC, pres])
                                            {
                                                RecordFailure(tc.Id, "ContinuityMonotonicity",
                                                    $"{slotNames[s]}|Pres={PresNames[pres]}|L={LineNames[mc.LineMode]}|A={ArcNames[mc.ArcMode]}|N={NurbsNames[mc.NurbsMode]}|Incr={mc.Incr}",
                                                    $"{ContNames[hiC]} succeeded, but lower continuity {ContNames[loC]} failed.",
                                                    tc.CrvA, tc.CrvB);
                                            }
                                        }
                                    }
                                }

                                // Preserve monotonicity: Curv(3) => Tan(2) => Pos(1) => None(0)
                                for (int cont = 0; cont <= 2; cont++)
                                {
                                    for (int hiP = 3; hiP >= 1; hiP--)
                                    {
                                        if (!successGrid[s, cont, hiP]) continue;
                                        for (int loP = hiP - 1; loP >= 0; loP--)
                                        {
                                            totalAssertions++;
                                            if (!successGrid[s, cont, loP])
                                            {
                                                RecordFailure(tc.Id, "PreserveMonotonicity",
                                                    $"{slotNames[s]}|{ContNames[cont]}|L={LineNames[mc.LineMode]}|A={ArcNames[mc.ArcMode]}|N={NurbsNames[mc.NurbsMode]}|Incr={mc.Incr}",
                                                    $"Preserve={PresNames[hiP]} succeeded, but looser Preserve={PresNames[loP]} failed.",
                                                    tc.CrvA, tc.CrvB);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }

                // ------------------------------------------------------------------
                // 3. CONSTRAINT ENFORCEMENT SWEEP (Inflections, Internal Cont G2/G3, DevTol)
                // ------------------------------------------------------------------
                var constraintConfigs = new (int LineMode, int ArcMode, int NurbsMode, double DevTol, bool RejectInf, bool PresInt, int MaxInt)[]
                {
                    (1, 1, 2, 0.35, true, true, 2),
                    (1, 1, 1, 0.35, true, true, 2),
                    (2, 2, 2, double.MaxValue, true, true, 2),
                    (2, 2, 2, double.MaxValue, true, true, 3),
                    (2, 2, 2, 0.35, true, true, 2)
                };

                foreach (var cc in constraintConfigs)
                {
                    if (!hasGeneralNurbs && !isScopingSanity && cc.NurbsMode == 1)
                        continue;
                    if (!hasLineOrArc && !isScopingSanity && cc.LineMode == 2 && cc.ArcMode == 2 && cc.DevTol < 1e9)
                        continue;

                    if (QuickMode)
                    {
                        if (cc.MaxInt == 3 && !QuickG3KnotCaseIds.Contains(tc.Id))
                            continue;
                        if (cc.LineMode == 2 && cc.ArcMode == 2 && cc.DevTol < 1e9 && !isQuickExtra)
                            continue;
                    }

                    int presStart = QuickMode ? 2 : 1;
                    for (int cont = 1; cont <= 2; cont++)
                    {
                        for (int pres = presStart; pres <= 2; pres++)
                        {
                            string cfg = $"Constr|{ContNames[cont]}|Pres={PresNames[pres]}|L={LineNames[cc.LineMode]}|A={ArcNames[cc.ArcMode]}|N={NurbsNames[cc.NurbsMode]}|Dev={(cc.DevTol < 1e9 ? cc.DevTol.ToString("G", CultureInfo.InvariantCulture) : "Inf")}|RejInf={cc.RejectInf}|IntG{cc.MaxInt}";
                            totalExecutions += 2;
                            totalAssertions += 2;

                            var r1 = api.MatchOne(
                                tc.CrvA, tc.CrvB, tc.PickT1_A, tc.PickT1_B,
                                cont, pres, cc.LineMode, cc.ArcMode, cc.NurbsMode, 0,
                                cc.DevTol, cc.RejectInf, cc.PresInt, cc.MaxInt,
                                api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct, false);

                            var r2 = api.MatchBoth(
                                tc.CrvA, tc.CrvB, tc.PickT1_A, tc.PickT1_B,
                                cont, pres, cc.LineMode, cc.ArcMode, cc.NurbsMode, 0,
                                cc.DevTol, cc.RejectInf, cc.PresInt, cc.MaxInt,
                                api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct, false);

                            try
                            {
                                VerifyExecutionInvariants(
                                    api, tc.Id, $"First|{cfg}",
                                    tc.CrvA, tc.PickT1_A, tc.CrvB, tc.PickT1_B,
                                    r1.Result, null, r1.ErrorMsg,
                                    cont, pres, cc.LineMode, cc.ArcMode, cc.NurbsMode, 0,
                                    cc.DevTol, cc.RejectInf, cc.PresInt, cc.MaxInt, true, false,
                                    RecordFailure, RecordWarning);

                                VerifyExecutionInvariants(
                                    api, tc.Id, $"Avg|{cfg}",
                                    tc.CrvA, tc.PickT1_A, tc.CrvB, tc.PickT1_B,
                                    r2.ResultA, r2.ResultB, r2.ErrorMsg,
                                    cont, pres, cc.LineMode, cc.ArcMode, cc.NurbsMode, 0,
                                    cc.DevTol, cc.RejectInf, cc.PresInt, cc.MaxInt, true, true,
                                    RecordFailure, RecordWarning);
                            }
                            finally
                            {
                                r1.Result?.Dispose();
                                r2.ResultA?.Dispose();
                                r2.ResultB?.Dispose();
                            }
                        }
                    }
                }
            }

            sw.Stop();

            BakeVisualFailures(doc, failures);
            string csvPath = WriteCsvReport(doc, csvRows);

            RhinoApp.WriteLine("----------------------------------------------------------------------");
            RhinoApp.WriteLine($"[ccMatchCrv Automated Runner v2 | Mode: {modeTag}] Completed in {sw.Elapsed.TotalSeconds:F2}s");
            RhinoApp.WriteLine($"  Cases: {cases.Count}  |  Solver Calls: {totalExecutions:N0}  |  Invariant Checks: {totalAssertions:N0}");
            RhinoApp.WriteLine($"  FAILURES: {failures.Count}  |  ADVISORY WARNINGS: {warnings.Count}");
            RhinoApp.WriteLine($"  CSV Report: {csvPath}");

            if (failures.Count > 0)
            {
                RhinoApp.WriteLine("----------------------------------------------------------------------");
                RhinoApp.WriteLine($"Top {Math.Min(15, failures.Count)} Failure(s) (baked onto ccMatchCrv_TestSuite::06_Automated_Failures):");
                for (int i = 0; i < Math.Min(15, failures.Count); i++)
                {
                    var f = failures[i];
                    RhinoApp.WriteLine($"  [F{i + 1}] {f.CaseId} ({f.Category}) [{f.ConfigSummary}] -> {f.Message}");
                }
            }
            else
            {
                RhinoApp.WriteLine("  ALL INVARIANTS PASSED!");
            }
            RhinoApp.WriteLine("======================================================================");
        }
        finally
        {
            foreach (var tc in cases) tc.Dispose();
            foreach (var f in failures) f.Dispose();
        }
    }

    // ==========================================================================
    // CORE INVARIANT VERIFICATION PER EXECUTION
    // ==========================================================================

    private static void VerifyExecutionInvariants(
        BoundApi api,
        string caseId,
        string configLabel,
        Curve origA, bool workT1_A,
        Curve origB, bool workT1_B,
        Curve resA, Curve resB, string errorMsg,
        int continuity, int preserve,
        int lineMode, int arcMode, int nurbsMode, int incrMode,
        double devTol, bool rejectInflections, bool preserveIntCont, int maxIntCont,
        bool allowModA, bool allowModB,
        Action<string, string, string, string, Curve, Curve, Curve, Curve> onFail,
        Action<string, string, string> onWarn)
    {
        if (resA == null && resB == null)
            return;

        if (!allowModA && resA != null)
        {
            onFail(caseId, "UnexpectedModA", configLabel, "Curve A was modified when only Curve B was allowed.", origA, origB, resA, resB);
            return;
        }
        if (!allowModB && resB != null)
        {
            onFail(caseId, "UnexpectedModB", configLabel, "Curve B was modified when only Curve A was allowed.", origA, origB, resA, resB);
            return;
        }

        BoundingBox refBounds = origA.GetBoundingBox(false);
        refBounds.Union(origB.GetBoundingBox(false));
        double refDiag = Math.Max(refBounds.Diagonal.Length, 1.0);

        if (resA != null)
        {
            string healthErrA;
            if (!CheckBasicHealth(resA, refBounds, refDiag, out healthErrA))
            {
                onFail(caseId, "InvalidGeometryA", configLabel, healthErrA, origA, origB, resA, resB);
                return;
            }
        }
        if (resB != null)
        {
            string healthErrB;
            if (!CheckBasicHealth(resB, refBounds, refDiag, out healthErrB))
            {
                onFail(caseId, "InvalidGeometryB", configLabel, healthErrB, origA, origB, resA, resB);
                return;
            }
        }

        Curve finalA = resA ?? origA;
        Curve finalB = resB ?? origB;

        string joinErr;
        if (!VerifyJoinContinuity(finalA, workT1_A, finalB, workT1_B, continuity, out joinErr))
        {
            onFail(caseId, "JoinContinuity", configLabel, joinErr, origA, origB, resA, resB);
            return;
        }

        if (resA != null)
        {
            VerifyModifiedCurveInvariants(
                api, caseId, configLabel + "|CrvA", origA, resA, workT1_A,
                continuity, preserve, lineMode, arcMode, nurbsMode, incrMode,
                devTol, rejectInflections, preserveIntCont, maxIntCont,
                origA, origB, resA, resB, onFail, onWarn);
        }

        if (resB != null)
        {
            VerifyModifiedCurveInvariants(
                api, caseId, configLabel + "|CrvB", origB, resB, workT1_B,
                continuity, preserve, lineMode, arcMode, nurbsMode, incrMode,
                devTol, rejectInflections, preserveIntCont, maxIntCont,
                origA, origB, resA, resB, onFail, onWarn);
        }
    }

    private static bool CheckBasicHealth(Curve c, BoundingBox refBounds, double refDiag, out string err)
    {
        err = null;
        if (!c.IsValid) { err = "Output curve IsValid == false."; return false; }
        if (c.IsClosed) { err = "Output curve unexpectedly became closed."; return false; }
        double len = c.GetLength();
        if (double.IsNaN(len) || double.IsInfinity(len) || len <= RhinoMath.ZeroTolerance)
        {
            err = $"Output curve has invalid or zero length ({len:G}).";
            return false;
        }

        BoundingBox cb = c.GetBoundingBox(false);
        double maxExcursion = 50.5 * refDiag;
        if (refBounds.ClosestPoint(cb.Min).DistanceTo(cb.Min) > maxExcursion ||
            refBounds.ClosestPoint(cb.Max).DistanceTo(cb.Max) > maxExcursion)
        {
            err = "Output curve exceeded the 50x working-scale bounding guard.";
            return false;
        }
        return true;
    }

    private static bool VerifyJoinContinuity(Curve cA, bool t1A, Curve cB, bool t1B, int continuity, out string err)
    {
        err = null;
        Point3d pA = t1A ? cA.PointAtEnd : cA.PointAtStart;
        Point3d pB = t1B ? cB.PointAtEnd : cB.PointAtStart;
        double dist = pA.DistanceTo(pB);

        if (dist > VerifyPosTol)
        {
            err = $"G0 gap at join: distance {dist:G4} > {VerifyPosTol:G}.";
            return false;
        }

        if (continuity >= 1)
        {
            Vector3d flowA = t1A ? cA.TangentAtEnd : -cA.TangentAtStart;
            Vector3d flowB = t1B ? -cB.TangentAtEnd : cB.TangentAtStart;
            flowA.Unitize();
            flowB.Unitize();

            double angRad = Vector3d.VectorAngle(flowA, flowB);
            if (angRad > VerifyAngleRad)
            {
                err = $"G1 tangent mismatch at join: {RhinoMath.ToDegrees(angRad):G4}° > {VerifyAngleDeg}°.";
                return false;
            }
        }

        if (continuity >= 2)
        {
            double paramA = t1A ? cA.Domain.T1 : cA.Domain.T0;
            double paramB = t1B ? cB.Domain.T1 : cB.Domain.T0;
            Vector3d kA = cA.CurvatureAt(paramA);
            Vector3d kB = cB.CurvatureAt(paramB);

            double maxMag = Math.Max(kA.Length, kB.Length);
            double allowedDiff = Math.Max(VerifyCurvAbsFloor, VerifyCurvRel * maxMag);
            double diff = (kA - kB).Length;

            if (diff > allowedDiff)
            {
                err = $"G2 curvature vector mismatch at join: |kA - kB|={diff:G4} (|kA|={kA.Length:G4}, |kB|={kB.Length:G4}).";
                return false;
            }
        }

        return true;
    }

    private static void VerifyModifiedCurveInvariants(
        BoundApi api,
        string caseId, string configLabel,
        Curve orig, Curve mod, bool workIsT1,
        int continuity, int preserve,
        int lineMode, int arcMode, int nurbsMode, int incrMode,
        double devTol, bool rejectInflections, bool preserveIntCont, int maxIntCont,
        Curve ctxOrigA, Curve ctxOrigB, Curve ctxResA, Curve ctxResB,
        Action<string, string, string, string, Curve, Curve, Curve, Curve> onFail,
        Action<string, string, string> onWarn)
    {
        if (devTol < 1e100)
        {
            double maxDev = api.GetMaxDev(orig, mod);
            if (maxDev > devTol + VerifyPosTol)
            {
                onFail(caseId, "CrvDevLimit", configLabel,
                    $"MaxDev {maxDev:G4} exceeded devTol {devTol:G4}.",
                    ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                return;
            }
        }

        List<Curve> origLeaves = ExtractLeafSegments(orig);
        List<Curve> modLeaves = ExtractLeafSegments(mod);

        try
        {
            bool isCompound = origLeaves.Count > 1;

            if (isCompound)
            {
                if (modLeaves.Count != origLeaves.Count)
                {
                    onFail(caseId, "CompoundSegmentCount", configLabel,
                        $"Compound leaf count changed from {origLeaves.Count} to {modLeaves.Count}.",
                        ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                    return;
                }

                for (int i = 0; i < modLeaves.Count - 1; i++)
                {
                    double jGap = modLeaves[i].PointAtEnd.DistanceTo(modLeaves[i + 1].PointAtStart);
                    if (jGap > VerifyPosTol)
                    {
                        onFail(caseId, "BrokenInternalJoint", configLabel,
                            $"Compound internal joint {i}->{i + 1} opened by {jGap:G4}.",
                            ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                        return;
                    }
                }

                int modIdx = workIsT1 ? origLeaves.Count - 1 : 0;
                for (int i = 0; i < origLeaves.Count; i++)
                {
                    if (i == modIdx) continue;
                    double segDev = api.GetMaxDev(origLeaves[i], modLeaves[i]);
                    if (segDev > 1e-6)
                    {
                        onFail(caseId, "MutatedUntouchedSegment", configLabel,
                            $"Untouched compound segment [{i}] mutated by MaxDev={segDev:G4}.",
                            ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                        return;
                    }
                }

                if (orig is PolylineCurve)
                {
                    Curve modEnd = modLeaves[modIdx];
                    if (lineMode == 1 && !(mod is PolylineCurve))
                    {
                        onFail(caseId, "PolylineContainerType", configLabel,
                            $"PolylineCurve with KeepAsLine changed type to {mod.GetType().Name}.",
                            ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                        return;
                    }
                    if (!modEnd.IsLinear(1e-5) && !(mod is PolyCurve))
                    {
                        onFail(caseId, "PolylineUpgradeType", configLabel,
                            $"Curved PolylineCurve end segment expected PolyCurve container, got {mod.GetType().Name}.",
                            ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                        return;
                    }
                }
            }

            int leafIdx = workIsT1 ? origLeaves.Count - 1 : 0;
            Curve origLeaf = origLeaves[leafIdx];
            Curve modLeaf = modLeaves[leafIdx];

            // Classify the input leaf strictly by input curve type (matching ClassifyInputSegment)
            Arc origArc = Arc.Unset;
            Line origLine = Line.Unset;
            bool origLeafIsInputArc = TryGetInputArc(origLeaf, out origArc);
            bool origLeafIsInputLine = false;
            if (!origLeafIsInputArc)
                origLeafIsInputLine = TryGetInputLine(origLeaf, out origLine);
            bool origLeafIsGeneralNurbs = !origLeafIsInputArc && !origLeafIsInputLine;

            // Effective preserve on the leaf segment (clamped to >= 1 when compound, or 3 when NURBS Extend/Trim)
            int effPreserve = isCompound ? Math.Max(preserve, 1) : preserve;
            if (origLeafIsGeneralNurbs && nurbsMode == 1)
                effPreserve = 3;

            if (effPreserve >= 1)
            {
                string presErr;
                if (!VerifySameEndState(origLeaf, modLeaf, !workIsT1, effPreserve, out presErr))
                {
                    onFail(caseId, "PreserveOtherEnd", configLabel, presErr, ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                    return;
                }
            }

            // 1. Input Arc rules
            if (origLeafIsInputArc)
            {
                if (arcMode == 0)
                {
                    onFail(caseId, "ArcLockViolated", configLabel, "Arc was modified while Arcs = Lock.", ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                    return;
                }
                if (arcMode == 1)
                {
                    if (!(modLeaf is ArcCurve modAc))
                    {
                        onFail(caseId, "KeepAsArcViolated", configLabel,
                            $"Expected ArcCurve with KeepAsArc, got {modLeaf.GetType().Name}.",
                            ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                        return;
                    }

                    if (!isCompound && preserve == 0)
                    {
                        if (continuity <= 1)
                        {
                            if (Math.Abs(modAc.Arc.Radius - origArc.Radius) > 1e-4 ||
                                Math.Abs(modAc.GetLength() - origLeaf.GetLength()) > 1e-4)
                            {
                                onFail(caseId, "NonRigidArc", configLabel,
                                    $"Preserve=None G{continuity} scaled/extended arc (R: {origArc.Radius:F4}->{modAc.Arc.Radius:F4}, Len: {origLeaf.GetLength():F4}->{modAc.GetLength():F4}).",
                                    ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                                return;
                            }
                        }
                        else if (continuity == 2 && origLeaf.GetLength() / modAc.Arc.Radius <= 1.95 * Math.PI - 1e-3)
                        {
                            if (Math.Abs(modAc.GetLength() - origLeaf.GetLength()) > 1e-3)
                            {
                                onFail(caseId, "ArcG2LengthChanged", configLabel,
                                    $"Preserve=None G2 changed un-clamped arc length ({origLeaf.GetLength():F4}->{modAc.GetLength():F4}).",
                                    ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                                return;
                            }
                        }
                    }

                    if (modAc.Arc.Radius > 12.0 * origArc.Radius)
                        onWarn(caseId, configLabel, $"Arc radius grew >12x ({origArc.Radius:F2} -> {modAc.Arc.Radius:F2}).");
                }
            }
            // 2. Input Line rules
            else if (origLeafIsInputLine)
            {
                if (lineMode == 0)
                {
                    onFail(caseId, "LineLockViolated", configLabel, "Line was modified while Lines = Lock.", ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                    return;
                }
                if (lineMode == 1)
                {
                    if (!(modLeaf is LineCurve))
                    {
                        onFail(caseId, "KeepAsLineViolated", configLabel,
                            $"Expected LineCurve with KeepAsLine, got {modLeaf.GetType().Name}.",
                            ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                        return;
                    }

                    if (!isCompound && preserve == 0 && Math.Abs(modLeaf.GetLength() - origLine.Length) > 1e-4)
                    {
                        onFail(caseId, "NonRigidLine", configLabel,
                            $"Preserve=None changed line length ({origLine.Length:F4} -> {modLeaf.GetLength():F4}).",
                            ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                        return;
                    }
                }
            }
            // 3. Input General NURBS rules (Lock / Extend-Trim / Deform)
            else if (origLeafIsGeneralNurbs)
            {
                if (nurbsMode == 0)
                {
                    onFail(caseId, "NurbsLockViolated", configLabel,
                        "General NURBS curve was modified while NURBS = Lock.",
                        ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                    return;
                }

                if (nurbsMode == 1)
                {
                    NurbsCurve origNc = origLeaf as NurbsCurve ?? origLeaf.ToNurbsCurve();
                    bool ownsOrigNc = !ReferenceEquals(origNc, origLeaf);
                    try
                    {
                        if (!(modLeaf is NurbsCurve extModNc))
                        {
                            onFail(caseId, "ExtendTrimTypeViolated", configLabel,
                                $"Expected NurbsCurve with NURBS=Extend/Trim, got {modLeaf.GetType().Name}.",
                                ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                            return;
                        }

                        if (extModNc.Degree != origNc.Degree ||
                            extModNc.SpanCount > origNc.SpanCount ||
                            extModNc.Points.Count > origNc.Points.Count)
                        {
                            onFail(caseId, "ExtendTrimStructureViolated", configLabel,
                                $"NURBS=Extend/Trim altered degree or increased spans/CPs (Orig: Deg{origNc.Degree} Spans={origNc.SpanCount} CPs={origNc.Points.Count} -> New: Deg{extModNc.Degree} Spans={extModNc.SpanCount} CPs={extModNc.Points.Count}).",
                                ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                            return;
                        }

                        double origL = origLeaf.GetLength();
                        double modL = extModNc.GetLength();

                        if (modL > origL + VerifyPosTol)
                        {
                            // Extended: knot multiplicities MUST match identically (zero knot additions)
                            if (!HasIdenticalKnotMultiplicities(origNc, extModNc))
                            {
                                onFail(caseId, "ExtendTrimKnotMultsChanged", configLabel,
                                    $"Extended NURBS changed knot multiplicities ({FormatKnotMults(origNc)} -> {FormatKnotMults(extModNc)}).",
                                    ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                                return;
                            }

                            // Every point of origLeaf must lie on the extended curve
                            double overlapErr = SampleOneWayMaxDist(origLeaf, extModNc, 64);
                            if (overlapErr > VerifyPosTol)
                            {
                                onFail(caseId, "ExtendTrimPathDeviation", configLabel,
                                    $"Extended NURBS deviated from original curve body by {overlapErr:G4}.",
                                    ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                                return;
                            }
                        }
                        else
                        {
                            // Trimmed: every point of the trimmed curve must lie on origLeaf
                            double trimErr = SampleOneWayMaxDist(extModNc, origLeaf, 64);
                            if (trimErr > VerifyPosTol)
                            {
                                onFail(caseId, "ExtendTrimPathDeviation", configLabel,
                                    $"Trimmed NURBS deviated from original curve body by {trimErr:G4}.",
                                    ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                                return;
                            }
                        }
                    }
                    finally
                    {
                        if (ownsOrigNc) origNc?.Dispose();
                    }
                }
            }

            // 4. NURBS Deform constraint checks (apply only when deformed as NURBS, NOT when Extend/Trim only)
            bool wasDeformedAsNurbs = modLeaf is NurbsCurve && !(origLeafIsGeneralNurbs && nurbsMode == 1);
            if (wasDeformedAsNurbs && modLeaf is NurbsCurve modNc)
            {
                if (rejectInflections)
                {
                    int origInf = origLeaf.InflectionPoints()?.Length ?? 0;
                    int modInf = modNc.InflectionPoints()?.Length ?? 0;
                    if (modInf > origInf)
                    {
                        onFail(caseId, "ExtraInflections", configLabel,
                            $"Reject added inflections ON, but inflections increased ({origInf} -> {modInf}).",
                            ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                        return;
                    }
                }

                if (preserveIntCont && origLeaf is NurbsCurve origNcForKnots && origNcForKnots.SpanCount > 1 && !origLeafIsInputArc)
                {
                    var origKnots = new HashSet<double>();
                    for (int i = origNcForKnots.Degree; i < origNcForKnots.Knots.Count - origNcForKnots.Degree; i++)
                        origKnots.Add(origNcForKnots.Knots[i]);

                    foreach (double tKnot in origKnots)
                    {
                        int origCont = api.MeasureKnotContinuity(origNcForKnots, tKnot, api.DefaultPosTol, api.DefaultAngleTolDeg, api.DefaultCurvTolPct);
                        int reqCont = Math.Min(origCont, maxIntCont);
                        int newCont = api.MeasureKnotContinuity(modNc, tKnot, VerifyPosTol, VerifyAngleDeg, 0.5);

                        if (newCont < reqCont)
                        {
                            onFail(caseId, "InternalContinuityDegraded", configLabel,
                                $"Internal knot at t={tKnot:F3} degraded from G{origCont} to G{newCont} (target >= G{reqCont}).",
                                ctxOrigA, ctxOrigB, ctxResA, ctxResB);
                            return;
                        }
                    }
                }
            }
        }
        finally
        {
            foreach (var c in origLeaves) c.Dispose();
            foreach (var c in modLeaves) c.Dispose();
        }
    }

    private static bool HasIdenticalKnotMultiplicities(NurbsCurve a, NurbsCurve b)
    {
        if (a == null || b == null) return false;
        if (a.Degree != b.Degree || a.Points.Count != b.Points.Count ||
            a.SpanCount != b.SpanCount || a.Knots.Count != b.Knots.Count)
        {
            return false;
        }

        int i = 0;
        while (i < a.Knots.Count)
        {
            int ma = a.Knots.KnotMultiplicity(i);
            int mb = b.Knots.KnotMultiplicity(i);
            if (ma != mb) return false;
            i += Math.Max(1, ma);
        }
        return true;
    }

    private static string FormatKnotMults(NurbsCurve nc)
    {
        var list = new List<int>();
        int i = 0;
        while (i < nc.Knots.Count)
        {
            int m = Math.Max(1, nc.Knots.KnotMultiplicity(i));
            list.Add(m);
            i += m;
        }
        return "[" + string.Join("-", list) + "]";
    }

    private static double SampleOneWayMaxDist(Curve from, Curve to, int samples)
    {
        double maxD = 0.0;
        Interval dom = from.Domain;
        for (int i = 0; i <= samples; i++)
        {
            Point3d pt = from.PointAt(dom.ParameterAt((double)i / samples));
            double tTo;
            if (to.ClosestPoint(pt, out tTo))
            {
                double d = pt.DistanceTo(to.PointAt(tTo));
                if (d > maxD) maxD = d;
            }
        }
        return maxD;
    }

    private static bool VerifySameEndState(Curve orig, Curve mod, bool endIsT1, int preserveLevel, out string err)
    {
        err = null;
        Point3d pO = endIsT1 ? orig.PointAtEnd : orig.PointAtStart;
        Point3d pM = endIsT1 ? mod.PointAtEnd : mod.PointAtStart;

        double dist = pO.DistanceTo(pM);
        if (dist > VerifyPosTol)
        {
            err = $"Opposite end Position shifted by {dist:G4} (Preserve={PresNames[preserveLevel]}).";
            return false;
        }

        if (preserveLevel >= 2)
        {
            Vector3d tO = endIsT1 ? orig.TangentAtEnd : orig.TangentAtStart;
            Vector3d tM = endIsT1 ? mod.TangentAtEnd : mod.TangentAtStart;
            tO.Unitize();
            tM.Unitize();
            double ang = Vector3d.VectorAngle(tO, tM);
            if (ang > VerifyAngleRad)
            {
                err = $"Opposite end Tangent rotated by {RhinoMath.ToDegrees(ang):G4}° (Preserve={PresNames[preserveLevel]}).";
                return false;
            }
        }

        if (preserveLevel >= 3)
        {
            Vector3d kO = orig.CurvatureAt(endIsT1 ? orig.Domain.T1 : orig.Domain.T0);
            Vector3d kM = mod.CurvatureAt(endIsT1 ? mod.Domain.T1 : mod.Domain.T0);
            double allowed = Math.Max(VerifyCurvAbsFloor, VerifyCurvRel * Math.Max(kO.Length, kM.Length));
            double diff = (kO - kM).Length;
            if (diff > allowed)
            {
                err = $"Opposite end Curvature changed by {diff:G4} (Preserve=Curvature).";
                return false;
            }
        }

        return true;
    }

    private static int MeasureInternalKnotContinuityFallback(NurbsCurve nc, double t, double posTol, double angDeg, double curvPct)
    {
        Vector3d[] dB = nc.DerivativeAt(t, 3, CurveEvaluationSide.Below);
        Vector3d[] dA = nc.DerivativeAt(t, 3, CurveEvaluationSide.Above);
        if (dB == null || dA == null || dB.Length < 2 || dA.Length < 2) return 0;

        Point3d pB = new Point3d(dB[0]);
        Point3d pA = new Point3d(dA[0]);
        if (pB.DistanceTo(pA) > posTol) return 0;

        Vector3d tB = dB[1], tA = dA[1];
        double lB = tB.Length, lA = tA.Length;
        if (lB <= RhinoMath.ZeroTolerance || lA <= RhinoMath.ZeroTolerance) return 0;
        if (Vector3d.VectorAngle(tB / lB, tA / lA) > RhinoMath.ToRadians(angDeg)) return 0;

        if (dB.Length < 3 || dA.Length < 3) return 1;
        Vector3d uB = tB / lB, uA = tA / lA;
        Vector3d kB = (dB[2] - (dB[2] * uB) * uB) / (lB * lB);
        Vector3d kA = (dA[2] - (dA[2] * uA) * uA) / (lA * lA);

        double maxK = Math.Max(kB.Length, kA.Length);
        double relTol = Math.Max(1e-7, (curvPct / 100.0) * maxK);
        if ((kB - kA).Length > relTol) return 1;

        if (dB.Length >= 4 && dA.Length >= 4)
        {
            Vector3d g3B = ComputeThirdArcLengthDerivative(dB[1], dB[2], dB[3]);
            Vector3d g3A = ComputeThirdArcLengthDerivative(dA[1], dA[2], dA[3]);
            double maxG3 = Math.Max(g3B.Length, g3A.Length);
            double g3Tol = Math.Max(1e-5, Math.Max(curvPct / 100.0, 1e-3) * maxG3);
            if ((g3B - g3A).Length <= g3Tol) return 3;
        }

        return 2;
    }

    private static Vector3d ComputeThirdArcLengthDerivative(Vector3d d1, Vector3d d2, Vector3d d3)
    {
        double v2 = d1.SquareLength;
        double v = Math.Sqrt(v2);
        if (v <= RhinoMath.ZeroTolerance) return Vector3d.Zero;
        double v3 = v2 * v;
        double v5 = v3 * v2;
        double v7 = v5 * v2;
        double d1d2 = d1 * d2;
        double d2d2 = d2.SquareLength;
        double d1d3 = d1 * d3;

        return (d3 / v3)
             - (3.0 * d1d2 / v5) * d2
             + ((15.0 * d1d2 * d1d2 / v7) - (3.0 * (d2d2 + d1d3) / v5)) * d1;
    }

    private static List<Curve> ExtractLeafSegments(Curve crv)
    {
        var list = new List<Curve>();
        AppendLeavesRecursive(crv, list);
        return list;
    }

    private static void AppendLeavesRecursive(Curve crv, List<Curve> leaves)
    {
        if (crv is PolyCurve pc)
        {
            using (var flat = (PolyCurve)pc.DuplicateCurve())
            {
                flat.RemoveNesting();
                for (int i = 0; i < flat.SegmentCount; i++)
                {
                    using (Curve seg = flat.SegmentCurve(i))
                    {
                        AppendLeavesRecursive(seg, leaves);
                    }
                }
            }
            return;
        }

        if (crv is PolylineCurve pl && pl.PointCount >= 3)
        {
            for (int i = 0; i < pl.PointCount - 1; i++)
                leaves.Add(new LineCurve(pl.Point(i), pl.Point(i + 1)));
            return;
        }

        leaves.Add(crv.DuplicateCurve());
    }

    private static bool TryGetInputArc(Curve c, out Arc arc)
    {
        arc = Arc.Unset;
        if (c == null || c.IsClosed) return false;
        if (c is ArcCurve ac)
        {
            arc = ac.Arc;
            return arc.IsValid && !arc.IsCircle;
        }
        if ((!(c is NurbsCurve nc) || nc.IsRational) && c.TryGetArc(out arc, RhinoMath.ZeroTolerance))
        {
            return arc.IsValid && !arc.IsCircle;
        }
        return false;
    }

    private static bool TryGetInputLine(Curve c, out Line line)
    {
        line = Line.Unset;
        if (c == null || c.IsClosed) return false;
        if (c is LineCurve lc)
        {
            line = lc.Line;
            return line.IsValid && line.Length > RhinoMath.ZeroTolerance;
        }
        if (c.IsLinear(RhinoMath.ZeroTolerance))
        {
            line = new Line(c.PointAtStart, c.PointAtEnd);
            return line.IsValid && line.Length > RhinoMath.ZeroTolerance;
        }
        return false;
    }

    private static void InspectWorkingLeafKinds(TestCaseDef tc, out bool hasLineOrArc, out bool hasGeneralNurbs)
    {
        bool foundLineOrArc = false;
        bool foundGeneralNurbs = false;

        var ends = new (Curve Crv, bool PickT1)[]
        {
            (tc.CrvA, tc.PickT1_A),
            (tc.CrvB, tc.PickT1_B)
        };

        for (int i = 0; i < ends.Length; i++)
        {
            List<Curve> leaves = ExtractLeafSegments(ends[i].Crv);
            try
            {
                if (leaves.Count == 0) continue;
                Curve leaf = leaves[ends[i].PickT1 ? leaves.Count - 1 : 0];
                Arc a;
                Line l;
                if (TryGetInputArc(leaf, out a) || TryGetInputLine(leaf, out l))
                    foundLineOrArc = true;
                else
                    foundGeneralNurbs = true;
            }
            finally
            {
                foreach (Curve c in leaves) c.Dispose();
            }
        }

        hasLineOrArc = foundLineOrArc;
        hasGeneralNurbs = foundGeneralNurbs;
    }

    // ==========================================================================
    // REFLECTION API BINDER (18-PARAM PRIMARY + 17-PARAM LEGACY)
    // ==========================================================================

    private static BoundApi BindCadacombsApi()
    {
        Assembly cadAsm = AppDomain.CurrentDomain.GetAssemblies()
            .LastOrDefault(a => !a.IsDynamic && a.GetType("CADacombs.Core.Curves.CurveMatchMath") != null);

        if (cadAsm == null)
        {
            foreach (var kvp in PlugIn.GetInstalledPlugIns())
            {
                if (kvp.Value.IndexOf("CADacombs", StringComparison.OrdinalIgnoreCase) >= 0)
                {
                    PlugIn.LoadPlugIn(kvp.Key);
                    break;
                }
            }
            cadAsm = AppDomain.CurrentDomain.GetAssemblies()
                .LastOrDefault(a => !a.IsDynamic && a.GetType("CADacombs.Core.Curves.CurveMatchMath") != null);
        }

        if (cadAsm == null)
        {
            RhinoApp.WriteLine("[ccMatchCrv Tests] ERROR: Could not locate loaded CADacombs assembly. Run ccMatchCrv once or ensure the plug-in is installed.");
            return null;
        }

        Type tMath = cadAsm.GetType("CADacombs.Core.Curves.CurveMatchMath");
        Type tOpts = cadAsm.GetType("CADacombs.Core.Curves.MatchCrvOptions");
        Type tContUtils = cadAsm.GetTypes().FirstOrDefault(t => t.Name == "ContinuityUtils");

        Type[] sig18 =
        {
            typeof(Curve), typeof(Curve), typeof(bool), typeof(bool),
            typeof(int), typeof(int), typeof(int), typeof(int), typeof(int), typeof(int),
            typeof(double), typeof(bool), typeof(bool), typeof(int),
            typeof(double), typeof(double), typeof(double), typeof(bool)
        };

        Type[] sig17 =
        {
            typeof(Curve), typeof(Curve), typeof(bool), typeof(bool),
            typeof(int), typeof(int), typeof(int), typeof(int), typeof(int),
            typeof(double), typeof(bool), typeof(bool), typeof(int),
            typeof(double), typeof(double), typeof(double), typeof(bool)
        };

        MethodInfo miOne18 = tMath.GetMethod("MatchOneCurve", BindingFlags.Public | BindingFlags.Static, null, sig18, null);
        MethodInfo miBoth18 = tMath.GetMethod("MatchBothCurves", BindingFlags.Public | BindingFlags.Static, null, sig18, null);
        MethodInfo miOne17 = tMath.GetMethod("MatchOneCurve", BindingFlags.Public | BindingFlags.Static, null, sig17, null);
        MethodInfo miBoth17 = tMath.GetMethod("MatchBothCurves", BindingFlags.Public | BindingFlags.Static, null, sig17, null);
        MethodInfo miCont = tMath.GetMethod("AreCurvesAtContinuity", BindingFlags.Public | BindingFlags.Static);
        MethodInfo miMaxD = tMath.GetMethod("GetMaximumDeviation", BindingFlags.Public | BindingFlags.Static);
        MethodInfo miEndAvg = tMath.GetMethod("GetEndSegmentAverageDeviation", BindingFlags.Public | BindingFlags.Static);
        MethodInfo miPickErr = tMath.GetMethod("PickBestErrorMessage", BindingFlags.Public | BindingFlags.Static);

        if (miOne18 == null || miBoth18 == null || miCont == null || miMaxD == null || miEndAvg == null || miPickErr == null)
        {
            RhinoApp.WriteLine("[ccMatchCrv Tests] ERROR: 18-parameter CurveMatchMath signatures (with nurbsMode) were not found. Rebuild CADacombs and restart Rhino.");
            return null;
        }

        MethodInfo miGetVecs = null;
        MethodInfo miGetLevel = null;
        if (tContUtils != null)
        {
            miGetVecs = tContUtils.GetMethods(BindingFlags.Public | BindingFlags.Static)
                .FirstOrDefault(m => m.Name == "GetContinuityVectorsAt" && m.GetParameters().Length == 3);
            miGetLevel = tContUtils.GetMethods(BindingFlags.Public | BindingFlags.Static)
                .FirstOrDefault(m => m.Name == "GetContinuityLevel" && m.GetParameters().Length == 6);
        }

        double defAng = 1.2074182697257333e-06;
        double defCurv = 1e-8;
        if (tOpts != null)
        {
            FieldInfo fAng = tOpts.GetField("DefaultAngleTolDeg", BindingFlags.Public | BindingFlags.Static);
            FieldInfo fCurv = tOpts.GetField("DefaultCurvatureMagTolPct", BindingFlags.Public | BindingFlags.Static);
            if (fAng != null) defAng = (double)fAng.GetValue(null);
            if (fCurv != null) defCurv = (double)fCurv.GetValue(null);
        }

        return new BoundApi
        {
            MatchOne = (MatchOneDelegate)Delegate.CreateDelegate(typeof(MatchOneDelegate), miOne18),
            MatchBoth = (MatchBothDelegate)Delegate.CreateDelegate(typeof(MatchBothDelegate), miBoth18),
            MatchOneLegacy17 = miOne17 != null ? (MatchOneLegacy17Delegate)Delegate.CreateDelegate(typeof(MatchOneLegacy17Delegate), miOne17) : null,
            MatchBothLegacy17 = miBoth17 != null ? (MatchBothLegacy17Delegate)Delegate.CreateDelegate(typeof(MatchBothLegacy17Delegate), miBoth17) : null,
            AreAtContinuity = (AreAtContDelegate)Delegate.CreateDelegate(typeof(AreAtContDelegate), miCont),
            GetMaxDev = (MaxDevDelegate)Delegate.CreateDelegate(typeof(MaxDevDelegate), miMaxD),
            GetEndSegAvgDev = (EndSegAvgDevDelegate)Delegate.CreateDelegate(typeof(EndSegAvgDevDelegate), miEndAvg),
            PickBestError = (PickErrDelegate)Delegate.CreateDelegate(typeof(PickErrDelegate), miPickErr),
            GetContVectorsAt = miGetVecs,
            GetContLevel = miGetLevel,
            DefaultPosTol = RhinoMath.ZeroTolerance,
            DefaultAngleTolDeg = defAng,
            DefaultCurvTolPct = defCurv
        };
    }

    // ==========================================================================
    // VISUAL FAILURE BAKER & CSV REPORT WRITER
    // ==========================================================================

    private static void BakeVisualFailures(RhinoDoc doc, List<FailureRecord> failures)
    {
        const string rootName = "ccMatchCrv_TestSuite";
        const string failSubName = "06_Automated_Failures";
        string fullFailPath = $"{rootName}::{failSubName}";

        int FindLayer(string path)
        {
            for (int i = 0; i < doc.Layers.Count; i++)
                if (!doc.Layers[i].IsDeleted && string.Equals(doc.Layers[i].FullPath, path, StringComparison.OrdinalIgnoreCase))
                    return i;
            return -1;
        }

        int failIdx = FindLayer(fullFailPath);
        if (failIdx >= 0)
        {
            Layer existing = doc.Layers[failIdx];
            existing.IsLocked = false;
            var oldObjs = doc.Objects.FindByLayer(existing);
            if (oldObjs != null)
                foreach (var obj in oldObjs) doc.Objects.Delete(obj, true);
        }

        if (failures.Count == 0)
        {
            doc.Views.Redraw();
            return;
        }

        doc.Views.RedrawEnabled = false;
        try
        {
            int rootIdx = FindLayer(rootName);
            if (rootIdx < 0)
                rootIdx = doc.Layers.Add(new Layer { Name = rootName, Color = Color.White });

            if (failIdx < 0)
            {
                failIdx = doc.Layers.Add(new Layer
                {
                    Name = failSubName,
                    ParentLayerId = doc.Layers[rootIdx].Id,
                    Color = Color.FromArgb(255, 70, 70),
                    IsVisible = true
                });
            }

            int count = Math.Min(MaxVisualFailures, failures.Count);
            for (int i = 0; i < count; i++)
            {
                FailureRecord f = failures[i];
                int row = 9 + (i / 6);
                int col = i % 6;
                Point3d cellDest = new Point3d(col * 28.0, -row * 24.0, 0.0);

                var frame = new[]
                {
                    cellDest,
                    cellDest + new Vector3d(24, 0, 0),
                    cellDest + new Vector3d(24, 19, 0),
                    cellDest + new Vector3d(0, 19, 0),
                    cellDest
                };
                doc.Objects.AddPolyline(frame, new ObjectAttributes
                {
                    LayerIndex = failIdx,
                    ColorSource = ObjectColorSource.ColorFromObject,
                    ObjectColor = Color.FromArgb(140, 60, 60)
                });

                if (f.OrigA != null && f.OrigB != null)
                {
                    BoundingBox bb = f.OrigA.GetBoundingBox(false);
                    bb.Union(f.OrigB.GetBoundingBox(false));
                    Point3d srcCenter = bb.Center;
                    Point3d dstCenter = cellDest + new Vector3d(12.0, 11.5, 0.0);
                    Transform move = Transform.Translation(dstCenter - srcCenter);

                    Curve gA = f.OrigA.DuplicateCurve(); gA.Transform(move);
                    Curve gB = f.OrigB.DuplicateCurve(); gB.Transform(move);
                    var ghostAttr = new ObjectAttributes
                    {
                        LayerIndex = failIdx,
                        ColorSource = ObjectColorSource.ColorFromObject,
                        ObjectColor = Color.FromArgb(110, 110, 110)
                    };
                    doc.Objects.AddCurve(gA, ghostAttr);
                    doc.Objects.AddCurve(gB, ghostAttr);

                    if (f.ResA != null)
                    {
                        Curve cA = f.ResA.DuplicateCurve(); cA.Transform(move);
                        doc.Objects.AddCurve(cA, new ObjectAttributes
                        {
                            LayerIndex = failIdx,
                            ColorSource = ObjectColorSource.ColorFromObject,
                            ObjectColor = Color.FromArgb(255, 80, 80)
                        });
                    }
                    if (f.ResB != null)
                    {
                        Curve cB = f.ResB.DuplicateCurve(); cB.Transform(move);
                        doc.Objects.AddCurve(cB, new ObjectAttributes
                        {
                            LayerIndex = failIdx,
                            ColorSource = ObjectColorSource.ColorFromObject,
                            ObjectColor = Color.FromArgb(255, 155, 50)
                        });
                    }

                    doc.Objects.AddTextDot(new TextDot($"F{i + 1}: {f.CaseId}", dstCenter) { FontHeight = 11 },
                        new ObjectAttributes { LayerIndex = failIdx });
                }

                string note = $"F{i + 1} [{f.CaseId}] {f.Category}\n{f.ConfigSummary}\n{f.Message}";
                doc.Objects.AddText(note, new Plane(cellDest + new Vector3d(0.6, 3.4, 0), Vector3d.XAxis, Vector3d.YAxis),
                    0.38, "Arial", false, false, new ObjectAttributes { LayerIndex = failIdx });
            }
        }
        finally
        {
            doc.Views.RedrawEnabled = true;
            doc.Views.Redraw();
        }
    }

    private static string WriteCsvReport(RhinoDoc doc, List<string> rows)
    {
        string folder = !string.IsNullOrEmpty(doc.Path) ? Path.GetDirectoryName(doc.Path) : Path.GetTempPath();
        if (string.IsNullOrEmpty(folder) || !Directory.Exists(folder))
            folder = Path.GetTempPath();

        string fullPath = Path.Combine(folder, "ccMatchCrv_AutomatedTestReport.csv");
        try
        {
            File.WriteAllLines(fullPath, rows, Encoding.UTF8);
            return fullPath;
        }
        catch
        {
            string fallback = Path.Combine(Path.GetTempPath(), $"ccMatchCrv_TestReport_{DateTime.Now:HHmmss}.csv");
            File.WriteAllLines(fallback, rows, Encoding.UTF8);
            return fallback;
        }
    }

    private static string EscapeCsv(string s)
    {
        if (string.IsNullOrEmpty(s)) return "";
        if (s.Contains(",") || s.Contains("\"") || s.Contains("\n"))
            return "\"" + s.Replace("\"", "\"\"") + "\"";
        return s;
    }

    // ==========================================================================
    // SELF-CONTAINED 54-CASE TEST SUITE FACTORY (48 CANONICAL + 6 EDGE CASES)
    // ==========================================================================

    private static List<TestCaseDef> BuildAllTestCases()
    {
        var list = new List<TestCaseDef>(54);
        Point3d CellO(int r, int c) => new Point3d(c * 28.0, -r * 24.0, 0.0);
        Point3d P(Point3d o, double x, double y, double z = 0.0) => o + new Vector3d(x, y, z);

        void Add(string id, string title, Curve a, bool t1A, Curve b, bool t1B, bool expectClosed = false)
        {
            list.Add(new TestCaseDef
            {
                Id = id, Title = title,
                CrvA = a, PickT1_A = t1A,
                CrvB = b, PickT1_B = t1B,
                ExpectClosedRejection = expectClosed
            });
        }

        // ROW 0: Line - Line
        {
            int r = 0; Point3d o;
            o = CellO(r, 0); Add("L01", "Converging Gap", new LineCurve(P(o, 4, 6), P(o, 9.5, 13)), true, new LineCurve(P(o, 13.5, 13.5), P(o, 20, 6)), false);
            o = CellO(r, 1); Add("L02", "Crossing Overhang", new LineCurve(P(o, 4, 6), P(o, 14.5, 16)), true, new LineCurve(P(o, 9.5, 16), P(o, 20, 6)), false);
            o = CellO(r, 2); Add("L03", "Collinear Facing Gap", new LineCurve(P(o, 3, 9), P(o, 9.5, 12.25)), true, new LineCurve(P(o, 14.5, 14.75), P(o, 21, 18)), false);
            o = CellO(r, 3); Add("L04", "Parallel Offset", new LineCurve(P(o, 3.5, 8.5), P(o, 10.5, 8.5)), true, new LineCurve(P(o, 13.5, 13.5), P(o, 20.5, 13.5)), false);
            o = CellO(r, 4); Add("L05", "Diverging Rays", new LineCurve(P(o, 9.5, 6.5), P(o, 6.0, 14.5)), true, new LineCurve(P(o, 18.0, 14.5), P(o, 14.5, 6.5)), false);
            o = CellO(r, 5);
            double tilt = RhinoMath.ToRadians(0.18);
            Vector3d dA = new Vector3d(Math.Sin(tilt), Math.Cos(tilt), 0) * 6.5;
            Vector3d dB = new Vector3d(-Math.Sin(tilt), Math.Cos(tilt), 0) * 6.5;
            Add("L06", "Runaway Ray (>50x)", new LineCurve(P(o, 10, 6.5), P(o, 10, 6.5) + dA), true, new LineCurve(P(o, 14, 6.5) + dB, P(o, 14, 6.5)), false);
        }

        // ROW 1: Arc - Line
        {
            int r = 1; Point3d o;
            o = CellO(r, 0); Add("AL01", "Standard Tangent Kiss", new ArcCurve(new Arc(P(o, 4, 7), new Vector3d(0.35, 1.0, 0), P(o, 10.5, 13.5))), true, new LineCurve(P(o, 13.5, 14.0), P(o, 20.5, 8.0)), false);
            o = CellO(r, 1); Add("AL02", "Parallel Semicircle", new ArcCurve(new Arc(P(o, 5.5, 7.5), Vector3d.YAxis, P(o, 9.5, 12.5))), true, new LineCurve(P(o, 16.5, 12.0), P(o, 16.5, 6.5)), false);
            o = CellO(r, 2);
            Plane cwPln = new Plane(P(o, 8.5, 9.5), -Vector3d.XAxis, Vector3d.YAxis);
            Add("AL03", "Already-Tangent Circle & Line", new ArcCurve(new Arc(new Circle(cwPln, 4.0), 0.36 * Math.PI)), true, new LineCurve(P(o, 12.0, 13.5), P(o, 20.0, 13.5)), false);
            o = CellO(r, 3); Add("AL04", "Gap > 2R", new ArcCurve(new Arc(P(o, 4.5, 8.0), Vector3d.YAxis, P(o, 7.5, 10.5))), true, new LineCurve(P(o, 16.5, 14.5), P(o, 19.5, 6.5)), false);
            o = CellO(r, 4); Add("AL05", "Arc Start ON Target Line", new ArcCurve(new Arc(P(o, 5.0, 10.0), new Vector3d(0.4, 1.0, 0), P(o, 10.0, 13.5))), true, new LineCurve(P(o, 13.0, 10.0), P(o, 20.5, 10.0)), false);
            o = CellO(r, 5); Add("AL06", "180-Deg Hairpin Trap", new ArcCurve(new Arc(P(o, 5.0, 7.5), new Vector3d(1.0, 1.0, 0), P(o, 8.5, 10.3))), true, new LineCurve(P(o, 6.5, 11.5), P(o, 10.5, 11.5)), true);
        }

        // ROW 2: Arc - Arc
        {
            int r = 2; Point3d o;
            o = CellO(r, 0); Add("AA01", "Same-Sense C-Arcs", new ArcCurve(new Arc(P(o, 3.5, 11.5), new Vector3d(0.75, 0.66, 0), P(o, 12.5, 12.2))), true, new ArcCurve(new Arc(P(o, 13.2, 12.5), new Vector3d(0.65, -0.75, 0), P(o, 17.5, 5.8))), false);
            o = CellO(r, 1); Add("AA02", "Opposite-Sense S-Arcs", new ArcCurve(new Arc(P(o, 3.5, 8.0), new Vector3d(0.5, 1.0, 0), P(o, 10.5, 12.5))), true, new ArcCurve(new Arc(P(o, 13.0, 11.2), new Vector3d(1.0, -0.1, 0), P(o, 20.0, 15.5))), false);
            o = CellO(r, 2);
            Circle sharedC = new Circle(new Plane(P(o, 12.0, 8.0), -Vector3d.XAxis, Vector3d.YAxis), 6.0);
            Add("AA03", "Co-Circular Split Arcs", new ArcCurve(new Arc(sharedC, new Interval(0.08 * Math.PI, 0.42 * Math.PI))), true, new ArcCurve(new Arc(sharedC, new Interval(0.58 * Math.PI, 0.92 * Math.PI))), false);
            o = CellO(r, 3);
            Circle extL = new Circle(new Plane(P(o, 8.4, 10.5), -Vector3d.XAxis, Vector3d.YAxis), 3.6);
            Circle extR = new Circle(new Plane(P(o, 15.6, 10.5), Vector3d.XAxis, Vector3d.YAxis), 3.6);
            Add("AA04", "Externally Tangent Circles", new ArcCurve(new Arc(extL, new Interval(0.30 * Math.PI, 0.84 * Math.PI))), true, new ArcCurve(new Arc(extR, new Interval(1.16 * Math.PI, 1.70 * Math.PI))), false);
            o = CellO(r, 4);
            Circle concIn = new Circle(new Plane(P(o, 12.0, 7.5), -Vector3d.XAxis, Vector3d.YAxis), 4.5);
            Circle concOut = new Circle(new Plane(P(o, 12.0, 7.5), -Vector3d.XAxis, Vector3d.YAxis), 6.5);
            Add("AA05", "Concentric Offset", new ArcCurve(new Arc(concIn, new Interval(0.10 * Math.PI, 0.46 * Math.PI))), true, new ArcCurve(new Arc(concOut, new Interval(0.54 * Math.PI, 0.90 * Math.PI))), false);
            o = CellO(r, 5);
            Circle domL = new Circle(new Plane(P(o, 8.0, 8.5), Vector3d.XAxis, Vector3d.YAxis), 4.5);
            Circle domR = new Circle(new Plane(P(o, 16.0, 8.5), Vector3d.XAxis, Vector3d.YAxis), 4.5);
            var acDomA = new ArcCurve(new Arc(domL, new Interval(0.22 * Math.PI, 0.80 * Math.PI)));
            var acDomB = new ArcCurve(new Arc(domR, new Interval(0.20 * Math.PI, 0.78 * Math.PI))); acDomB.Reverse();
            Add("AA06", "Trimmed AngleDomain T0-T0", acDomA, false, acDomB, false);
        }

        // ROW 3: Hybrid Line/Arc - NURBS
        {
            int r = 3; Point3d o;
            o = CellO(r, 0); Add("LN01", "Line + Cubic Bezier", new LineCurve(P(o, 3.5, 7.5), P(o, 9.8, 12.5)), true, NurbsCurve.Create(false, 3, new[] { P(o, 12.5, 13.5), P(o, 15.5, 14.2), P(o, 18.5, 11.5), P(o, 20.5, 6.5) }), false);
            o = CellO(r, 1); Add("LN02", "Line + Flat-End Bezier", new LineCurve(P(o, 3.5, 11.0), P(o, 10.0, 12.5)), true, NurbsCurve.Create(false, 3, new[] { P(o, 12.5, 13.0), P(o, 15.0, 13.0), P(o, 17.5, 13.0), P(o, 20.5, 6.5) }), false);
            o = CellO(r, 2); Add("LN03", "Line + Multi-Span Deg3", new LineCurve(P(o, 3.5, 7.5), P(o, 9.5, 11.8)), true, NurbsCurve.Create(false, 3, new[] { P(o, 12.0, 12.8), P(o, 14.0, 14.5), P(o, 16.5, 13.8), P(o, 18.0, 10.5), P(o, 19.5, 8.0), P(o, 21.0, 6.5) }), false);
            o = CellO(r, 3); Add("AN01", "Arc + Cubic Bezier", new ArcCurve(new Arc(P(o, 3.5, 7.5), new Vector3d(0.4, 1.0, 0), P(o, 10.2, 13.2))), true, NurbsCurve.Create(false, 3, new[] { P(o, 12.8, 13.5), P(o, 16.0, 13.2), P(o, 18.8, 10.5), P(o, 20.5, 6.5) }), false);
            o = CellO(r, 4); Add("AN02", "Arc + Flat-End Bezier", new ArcCurve(new Arc(P(o, 3.5, 7.5), new Vector3d(0.4, 1.0, 0), P(o, 10.0, 12.8))), true, NurbsCurve.Create(false, 3, new[] { P(o, 12.5, 13.0), P(o, 15.0, 13.0), P(o, 17.5, 13.0), P(o, 20.5, 6.5) }), false);
            o = CellO(r, 5); Add("AN03", "Arc + Deg5 Bezier", new ArcCurve(new Arc(P(o, 3.5, 7.5), new Vector3d(0.45, 1.0, 0), P(o, 10.2, 13.2))), true, NurbsCurve.Create(false, 5, new[] { P(o, 12.5, 13.4), P(o, 14.2, 13.6), P(o, 16.0, 12.8), P(o, 17.8, 11.2), P(o, 19.3, 8.8), P(o, 20.5, 6.5) }), false);
        }

        // ROW 4: NURBS - NURBS
        {
            int r = 4; Point3d o;
            o = CellO(r, 0); Add("NN01", "4-CP Cubic Beziers", NurbsCurve.Create(false, 3, new[] { P(o, 3.5, 6.5), P(o, 5.5, 11.5), P(o, 8.2, 13.2), P(o, 10.8, 13.0) }), true, NurbsCurve.Create(false, 3, new[] { P(o, 13.2, 13.0), P(o, 15.8, 13.2), P(o, 18.5, 11.5), P(o, 20.5, 6.5) }), false);
            o = CellO(r, 1); Add("NN02", "Extra Inflection Trap", NurbsCurve.Create(false, 3, new[] { P(o, 3.5, 6.5), P(o, 4.5, 10.5), P(o, 7.5, 11.5), P(o, 10.8, 10.2) }), true, NurbsCurve.Create(false, 3, new[] { P(o, 12.2, 14.5), P(o, 15.5, 15.2), P(o, 18.5, 12.5), P(o, 20.5, 7.5) }), false);
            o = CellO(r, 2); Add("NN03", "Exact G3 Internal Knot", NurbsCurve.Create(false, 4, new[] { P(o, 3.0, 6.5), P(o, 4.5, 11.0), P(o, 6.8, 13.5), P(o, 9.0, 13.8), P(o, 10.4, 12.8), P(o, 11.4, 11.8) }), true, NurbsCurve.Create(false, 3, new[] { P(o, 13.2, 13.5), P(o, 16.0, 13.0), P(o, 18.5, 10.5), P(o, 20.5, 6.5) }), false);
            o = CellO(r, 3); Add("NN04", "Crv Dev Limit (~0.72)", NurbsCurve.Create(false, 3, new[] { P(o, 3.5, 7.0), P(o, 6.0, 12.0), P(o, 8.8, 13.2), P(o, 11.5, 12.8) }), true, NurbsCurve.Create(false, 3, new[] { P(o, 12.1, 13.2), P(o, 15.2, 13.5), P(o, 18.0, 11.5), P(o, 20.5, 7.0) }), false);
            o = CellO(r, 4); Add("NN05", "Head-to-Head T1-T1", NurbsCurve.Create(false, 3, new[] { P(o, 3.5, 7.0), P(o, 6.0, 11.8), P(o, 8.5, 13.2), P(o, 11.0, 13.0) }), true, NurbsCurve.Create(false, 3, new[] { P(o, 20.5, 7.0), P(o, 18.0, 11.8), P(o, 15.5, 13.2), P(o, 13.0, 13.0) }), true);
            o = CellO(r, 5);
            Point3d[] rPts = { P(o, 3.5, 7.0), P(o, 6.0, 13.8), P(o, 9.0, 14.2), P(o, 11.0, 12.5) };
            NurbsCurve ratA = NurbsCurve.Create(false, 3, rPts);
            ratA.Points.SetPoint(1, rPts[1], 2.4);
            ratA.Points.SetPoint(2, rPts[2], 1.7);
            Add("NN06", "Rational Weighted NURBS", ratA, true, NurbsCurve.Create(false, 3, new[] { P(o, 13.0, 12.8), P(o, 15.8, 13.2), P(o, 18.5, 11.2), P(o, 20.5, 7.0) }), false);
        }

        // ROW 5: Disguised Primitives & Pre-Continuous Pairs
        {
            int r = 5; Point3d o;
            o = CellO(r, 0);
            Point3d pL0 = P(o, 3.5, 7.5), pL1 = P(o, 10.5, 12.4);
            Vector3d vL = pL1 - pL0;
            Add("DP01", "Disguised Line", NurbsCurve.Create(false, 3, new[] { pL0, pL0 + 0.15 * vL, pL0 + 0.85 * vL, pL1 }), true, new ArcCurve(new Arc(P(o, 12.8, 13.0), new Vector3d(1.0, -0.2, 0), P(o, 20.0, 7.5))), false);
            o = CellO(r, 1); Add("DP02", "Disguised Arc", new Arc(P(o, 4.0, 7.5), new Vector3d(0.35, 1.0, 0), P(o, 10.8, 13.2)).ToNurbsCurve(), true, new LineCurve(P(o, 13.5, 13.6), P(o, 20.5, 8.0)), false);
            o = CellO(r, 2);
            Point3d jG0 = P(o, 12.0, 13.0);
            Vector3d dirA = new Vector3d(1.0, 0.45, 0); dirA.Unitize();
            Vector3d dirB = dirA; dirB.Rotate(RhinoMath.ToRadians(-15.0), Vector3d.ZAxis);
            Add("SK01", "Already Exact G0", new LineCurve(jG0 - 7.5 * dirA, jG0), true, new LineCurve(jG0, jG0 + 7.5 * dirB), false);
            o = CellO(r, 3);
            var skArc1 = new ArcCurve(new Arc(new Circle(new Plane(P(o, 9.0, 9.0), -Vector3d.XAxis, Vector3d.YAxis), 4.2), 0.5 * Math.PI));
            Add("SK02", "Already Exact G1", skArc1, true, new LineCurve(skArc1.PointAtEnd, P(o, 20.0, 13.2)), false);
            o = CellO(r, 4);
            Circle skC2 = new Circle(new Plane(P(o, 12.0, 8.0), -Vector3d.XAxis, Vector3d.YAxis), 5.8);
            Add("SK03", "Already Exact G2", new ArcCurve(new Arc(skC2, new Interval(0.12 * Math.PI, 0.50 * Math.PI))), true, new ArcCurve(new Arc(skC2, new Interval(0.50 * Math.PI, 0.88 * Math.PI))), false);
            o = CellO(r, 5);
            Point3d mEndA = P(o, 12.0, 12.5);
            Point3d mStartB = mEndA + new Vector3d(1e-5, 0, 0);
            double microRad = RhinoMath.ToRadians(0.005);
            Add("SK04", "Micro-Gap & Micro-Kink", new LineCurve(P(o, 4.0, 12.5), mEndA), true, new LineCurve(mStartB, mStartB + new Vector3d(Math.Cos(microRad), Math.Sin(microRad), 0) * 8.0), false);
        }

        // ROW 6: 3D Non-Coplanar / Skew
        {
            int r = 6; Point3d o;
            o = CellO(r, 0); Add("3D01", "Skew 3D Lines", new LineCurve(P(o, 4.0, 6.5, 0.0), P(o, 10.5, 13.0, 0.0)), true, new LineCurve(P(o, 13.0, 13.0, 3.0), P(o, 20.0, 6.5, 3.0)), false);
            o = CellO(r, 1); Add("3D02", "3D Arc Roll Around Tangent", new ArcCurve(new Arc(P(o, 4.0, 7.5, 0.0), new Vector3d(0.3, 1.0, 0.0), P(o, 10.5, 13.0, 0.0))), true, new LineCurve(P(o, 13.5, 13.5, 3.5), P(o, 20.0, 7.5, 5.0)), false);
            o = CellO(r, 2); Add("3D03", "Skew Arc Tangent vs Line", new ArcCurve(new Arc(P(o, 4.5, 7.0, 0.0), Vector3d.YAxis, P(o, 10.0, 12.5, 0.0))), true, new LineCurve(P(o, 13.5, 13.5, 3.2), P(o, 20.0, 7.0, 0.5)), false);
            o = CellO(r, 3); Add("3D04", "Non-Coplanar 3D Bi-Arc", new ArcCurve(new Arc(P(o, 4.0, 7.5, 0.0), new Vector3d(0.4, 1.0, 0.25), P(o, 10.2, 12.8, 1.8))), true, new ArcCurve(new Arc(P(o, 13.5, 12.8, 3.2), new Vector3d(0.6, -0.8, -0.35), P(o, 19.8, 7.0, 0.0))), false);
            o = CellO(r, 4); Add("3D05", "3D Spatial Splines", NurbsCurve.Create(false, 5, new[] { P(o, 3.5, 6.5, 0.0), P(o, 5.0, 9.5, 1.5), P(o, 7.0, 12.0, 3.2), P(o, 9.0, 13.2, 3.8), P(o, 10.2, 13.0, 3.2), P(o, 11.2, 12.5, 2.5) }), true, NurbsCurve.Create(false, 5, new[] { P(o, 13.0, 12.8, 3.5), P(o, 14.5, 13.2, 4.2), P(o, 16.5, 12.2, 3.0), P(o, 18.2, 10.2, 1.2), P(o, 19.5, 8.2, 0.3), P(o, 20.5, 6.5, 0.0) }), false);
            o = CellO(r, 5); Add("3D06", "3D Osculating Circle", new ArcCurve(new Arc(P(o, 4.0, 7.5, 0.0), new Vector3d(0.4, 1.0, 0.0), P(o, 10.5, 12.8, 0.0))), true, NurbsCurve.Create(false, 3, new[] { P(o, 13.0, 13.0, 2.8), P(o, 15.8, 13.5, 4.2), P(o, 18.5, 10.8, 2.0), P(o, 20.5, 6.8, 0.0) }), false);
        }

        // ROW 7: Compound Curves (PolylineCurve & PolyCurve)
        {
            int r = 7; Point3d o;
            o = CellO(r, 0); Add("PC01", "PolylineCurve + Line", new PolylineCurve(new[] { P(o, 3.5, 6.5), P(o, 5.5, 12.5), P(o, 8.0, 9.5), P(o, 10.8, 12.8) }), true, new LineCurve(P(o, 14.0, 13.2), P(o, 20.0, 7.0)), false);
            o = CellO(r, 1); Add("PC02", "PolylineCurve + Arc", new PolylineCurve(new[] { P(o, 3.5, 7.0), P(o, 6.0, 13.0), P(o, 10.5, 13.0) }), true, new ArcCurve(new Arc(P(o, 13.2, 12.2), new Vector3d(0.8, -0.6, 0), P(o, 19.8, 6.8))), false);
            o = CellO(r, 2);
            var pc3 = new PolyCurve();
            pc3.Append(new LineCurve(P(o, 3.5, 6.5), P(o, 6.5, 11.5)));
            pc3.Append(new ArcCurve(new Arc(P(o, 6.5, 11.5), new Vector3d(3.0, 5.0, 0), P(o, 11.0, 13.5))));
            Add("PC03", "PolyCurve(Line+Arc) + Line", pc3, true, new LineCurve(P(o, 14.0, 13.2), P(o, 20.5, 7.5)), false);
            o = CellO(r, 3);
            var pc4 = new PolyCurve();
            var leadArc = new ArcCurve(new Arc(P(o, 3.5, 7.0), Vector3d.YAxis, P(o, 7.5, 11.5)));
            pc4.Append(leadArc);
            pc4.Append(new LineCurve(leadArc.PointAtEnd, leadArc.PointAtEnd + leadArc.TangentAtEnd * 3.5));
            Add("PC04", "PolyCurve(Arc+Line) + Arc", pc4, true, new ArcCurve(new Arc(P(o, 14.0, 12.5), new Vector3d(0.85, -0.5, 0), P(o, 20.0, 7.0))), false);
            o = CellO(r, 4);
            var pc5 = new PolyCurve();
            pc5.Append(new LineCurve(P(o, 3.5, 6.5), P(o, 6.5, 10.5)));
            pc5.Append(NurbsCurve.Create(false, 3, new[] { P(o, 6.5, 10.5), P(o, 8.0, 12.5), P(o, 9.5, 13.2), P(o, 11.2, 13.0) }));
            Add("PC05", "PolyCurve(Line+Bez) + Bezier", pc5, true, NurbsCurve.Create(false, 3, new[] { P(o, 13.2, 13.2), P(o, 16.0, 13.0), P(o, 18.5, 10.8), P(o, 20.5, 6.8) }), false);
            o = CellO(r, 5);
            var pc6A = new PolyCurve();
            pc6A.Append(new LineCurve(P(o, 3.5, 6.5), P(o, 6.0, 10.8)));
            pc6A.Append(new ArcCurve(new Arc(P(o, 6.0, 10.8), new Vector3d(2.5, 4.3, 0), P(o, 10.5, 13.2))));
            var pc6B = new PolyCurve();
            var rightArc = new ArcCurve(new Arc(P(o, 18.0, 10.8), new Vector3d(-2.5, 4.3, 0), P(o, 13.5, 13.2)));
            rightArc.Reverse();
            pc6B.Append(rightArc);
            pc6B.Append(new LineCurve(P(o, 18.0, 10.8), P(o, 20.5, 6.5)));
            Add("PC06", "PolyCurve + PolyCurve", pc6A, true, pc6B, false);
        }

        // ROW 8: Supplemental Edge, Guard & NURBS Extend/Trim Cases
        {
            int r = 8; Point3d o;
            // EC01: Nested PolyCurve whose end segment is a multi-segment PolylineCurve
            o = CellO(r, 0);
            var pcNested = new PolyCurve();
            pcNested.AppendSegment(new ArcCurve(new Arc(P(o, 3.0, 6.5), Vector3d.YAxis, P(o, 6.0, 10.5))));
            pcNested.AppendSegment(new PolylineCurve(new[] { P(o, 6.0, 10.5), P(o, 8.2, 12.8), P(o, 10.8, 12.6) }));
            Add("EC01", "Nested PolyCurve(Arc+Polyline)", pcNested, true, new ArcCurve(new Arc(P(o, 13.5, 12.2), new Vector3d(0.8, -0.6, 0), P(o, 19.5, 6.8))), false);

            // EC02: PolyCurve matched at T0 (start segment) against PolylineCurve matched at T0
            o = CellO(r, 1);
            var pcStart = new PolyCurve();
            pcStart.AppendSegment(new ArcCurve(new Arc(P(o, 13.2, 12.6), new Vector3d(0.8, 0.3, 0), P(o, 17.0, 10.5))));
            pcStart.AppendSegment(new LineCurve(P(o, 17.0, 10.5), P(o, 20.5, 6.5)));
            var plStart = new PolylineCurve(new[] { P(o, 10.5, 12.8), P(o, 7.0, 11.5), P(o, 3.5, 6.5) });
            Add("EC02", "Compound T0-to-T0 Match", plStart, false, pcStart, false);

            // EC03: Closed Circle rejection guard
            o = CellO(r, 2);
            Add("EC03", "Closed Circle Guard", new ArcCurve(new Circle(P(o, 8.0, 10.0), 3.5)), true, new LineCurve(P(o, 13.0, 12.0), P(o, 19.0, 8.0)), false, true);

            // EC04: Periodic Closed NURBS rejection guard
            o = CellO(r, 3);
            Curve perNurbs = NurbsCurve.Create(true, 3, new[] { P(o, 5, 8), P(o, 8, 14), P(o, 11, 10), P(o, 8, 6) });
            Add("EC04", "Periodic Closed NURBS Guard", new LineCurve(P(o, 2, 7), P(o, 4.5, 9)), true, perNurbs, false, true);

            // EC05: Converging Multi-Span NURBS Pair whose Smooth Extensions Intersect (tests Extend/Trim zero-knot-addition)
            o = CellO(r, 4);
            NurbsCurve extA = NurbsCurve.Create(false, 3, new[] { P(o, 3.0, 6.0), P(o, 5.0, 9.5), P(o, 7.2, 11.5), P(o, 9.8, 12.6) });
            NurbsCurve extB = NurbsCurve.Create(false, 3, new[] { P(o, 14.2, 12.6), P(o, 16.8, 11.5), P(o, 19.0, 9.5), P(o, 21.0, 6.0) });
            Add("EC05", "Converging NURBS Extend/Trim", extA, true, extB, false);

            // EC06: Overhanging 3-Span NURBS + Arc (tests NURBS Trim + Hybrid G1/G2 Arc Kiss)
            o = CellO(r, 5);
            NurbsCurve trimNurbs = NurbsCurve.Create(false, 3, new[]
            {
                P(o, 3.0, 7.0), P(o, 5.5, 11.5), P(o, 8.5, 13.8),
                P(o, 11.5, 14.0), P(o, 14.0, 13.2), P(o, 16.2, 11.8)
            });
            ArcCurve partnerArc = new ArcCurve(new Arc(P(o, 12.8, 13.6), new Vector3d(0.85, -0.5, 0), P(o, 20.2, 6.8)));
            Add("EC06", "Overhanging Multi-Span NURBS + Arc", trimNurbs, true, partnerArc, false);
        }

        return list;
    }
}
