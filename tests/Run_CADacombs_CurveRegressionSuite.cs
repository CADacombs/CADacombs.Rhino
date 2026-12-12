// #! csharp
#pragma warning disable CS1701, CS1702
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Reflection;
using Rhino;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.PlugIns;

// ==============================================================================
// CADacombs 0.2.12-alpha — Curve Regression Harness + Standalone Spot-Check Suite
// Usage: Open in Rhino 8 _ScriptEditor and click Run (no #r path required).
// ==============================================================================

const bool CreateSpotCheckGeometry = false;
CadacombsCurveRegressionRunner.Run(RhinoDoc.ActiveDoc, CreateSpotCheckGeometry);

sealed class CadacombsCurveRegressionRunner
{
    private const string SpotCheckRootLayer = "CADacombs_Standalone_SpotCheck";
    private const string FallbackDebugRhpPath =
        @"C:\My\Rhino\Projects\CADacombs.Rhino\CADacombs\bin\Debug\net8.0\CADacombs.rhp";

    private sealed class CadacombsApi
    {
        public Assembly Assembly;
        public Type ArcOptionsType;
        public Type LineOptionsType;

        private MethodInfo _miGetArcCurve;
        private MethodInfo _miGetLineCurve6;
        private MethodInfo _miAbsorbMicroSegments;
        private MethodInfo _miOptimizeKnots4;
        private MethodInfo _miConnectEndsWithFallback14;
        private MethodInfo _miConnectOwnEndsWithFallback14;
        private MethodInfo _miTryConvertBezier;
        private MethodInfo _miTryConvertBezierDetailed13;
        private Type _preserveEndEnumType;
        private MethodInfo _miTryMakeUniform5;
        private MethodInfo _miTryMakeUniform7;
        private MethodInfo _miTryMakeUniform8;
        private MethodInfo _miMatchOne18;
        private MethodInfo _miMatchBoth18;
        private MethodInfo _miAreAtContinuity;
        private MethodInfo _miSmoothSolve20;
        private MethodInfo _miExecutePipeline25;

        public static CadacombsApi Bind()
        {
            Assembly asm = ResolveCadacombsAssembly();
            if (asm == null)
                throw new InvalidOperationException("Could not locate or load the CADacombs plug-in assembly.");

            var api = new CadacombsApi { Assembly = asm };

            Type tArc = RequireType(asm, "CADacombs.Core.Curves.ConvertToArcLogic");
            api.ArcOptionsType = RequireType(asm, "CADacombs.Core.Curves.ConvertToArcOptions");
            api._miGetArcCurve = RequireMethod(tArc, "GetArcCurve", 7);

            Type tLine = RequireType(asm, "CADacombs.Core.Curves.ConvertToLineLogic");
            api.LineOptionsType = RequireType(asm, "CADacombs.Core.Curves.ConvertToLineOptions");
            api._miGetLineCurve6 = RequireMethod(tLine, "GetLineCurve", 6);

            Type tAbsorb = RequireType(asm, "CADacombs.Core.Curves.MicroSegmentAbsorber");
            api._miAbsorbMicroSegments = RequireMethod(tAbsorb, "AbsorbMicroSegments", 9);

            Type tKnot = RequireType(asm, "CADacombs.Core.Curves.KnotRemovalUtils");
            api._miOptimizeKnots4 = RequireMethod(tKnot, "OptimizeKnots", 4);

            Type tConn = RequireType(asm, "CADacombs.Core.Curves.CurveConnectLogic");
            api._miConnectEndsWithFallback14 = RequireMethod(tConn, "TryConnectCurveEndsWithFallback", 14);
            api._miConnectOwnEndsWithFallback14 = RequireMethod(tConn, "TryConnectOwnEndsWithFallback", 14);

            Type tBez = RequireType(asm, "CADacombs.Core.Curves.ConvertToBezierLogic");
            api._miTryConvertBezier = RequireMethod(tBez, "TryConvert", 12);
            api._miTryConvertBezierDetailed13 = RequireMethod(tBez, "TryConvertDetailed", 13);
            api._preserveEndEnumType = api._miTryConvertBezier.GetParameters()[4].ParameterType;

            Type tUni = RequireType(asm, "CADacombs.Core.Curves.ConvertToUniformCurveLogic");
            api._miTryMakeUniform5 = RequireMethod(tUni, "TryMakeUniform", 5);
            api._miTryMakeUniform7 = RequireMethod(tUni, "TryMakeUniform", 7);
            api._miTryMakeUniform8 = RequireMethod(tUni, "TryMakeUniform", 8);

            Type tMatch = RequireType(asm, "CADacombs.Core.Curves.CurveMatchMath");
            api._miMatchOne18 = RequireMethod(tMatch, "MatchOneCurve", 18);
            api._miMatchBoth18 = RequireMethod(tMatch, "MatchBothCurves", 18);
            api._miAreAtContinuity = RequireMethod(tMatch, "AreCurvesAtContinuity", 8);

            Type tSmooth = RequireType(asm, "CADacombs.Core.Curves.PolyCurveSmoothingSolver");
            api._miSmoothSolve20 = RequireMethod(tSmooth, "Solve", 20);

            Type tSimp = RequireType(asm, "CADacombs.Core.Curves.SimplifyCrvLogic");
            api._miExecutePipeline25 = RequireMethod(tSimp, "ExecutePipeline", 25);

            return api;
        }

        private static Assembly ResolveCadacombsAssembly()
        {
            Assembly FindLoaded()
            {
                return AppDomain.CurrentDomain.GetAssemblies()
                    .LastOrDefault(a => !a.IsDynamic &&
                        string.Equals(a.GetName().Name, "CADacombs", StringComparison.OrdinalIgnoreCase));
            }

            Assembly loaded = FindLoaded();
            if (loaded != null) return loaded;

            Dictionary<Guid, string> installed = PlugIn.GetInstalledPlugIns();
            foreach (var kvp in installed)
            {
                if (kvp.Value != null && kvp.Value.IndexOf("CADacombs", StringComparison.OrdinalIgnoreCase) >= 0)
                {
                    PlugIn.LoadPlugIn(kvp.Key);
                    PlugIn inst = PlugIn.Find(kvp.Key);
                    if (inst != null) return inst.GetType().Assembly;
                    loaded = FindLoaded();
                    if (loaded != null) return loaded;
                }
            }

            if (File.Exists(FallbackDebugRhpPath))
            {
                PlugIn.LoadPlugIn(FallbackDebugRhpPath, out Guid plugId);
                if (plugId != Guid.Empty)
                {
                    PlugIn inst = PlugIn.Find(plugId);
                    if (inst != null) return inst.GetType().Assembly;
                }
                return FindLoaded();
            }

            return null;
        }

        private static Type RequireType(Assembly asm, string fullName)
        {
            Type t = asm.GetType(fullName, throwOnError: false);
            if (t == null)
                throw new MissingMemberException($"Type '{fullName}' not found in {asm.FullName}.");
            return t;
        }

        private static MethodInfo RequireMethod(Type t, string name, int paramCount)
        {
            MethodInfo mi = t.GetMethods(BindingFlags.Public | BindingFlags.Static)
                .FirstOrDefault(m => m.Name == name && m.GetParameters().Length == paramCount);
            if (mi == null)
                throw new MissingMethodException($"Static method '{t.Name}.{name}' with {paramCount} parameters not found.");
            return mi;
        }

        private static T GetField<T>(object boxedTuple, string fieldName)
        {
            FieldInfo fi = boxedTuple.GetType().GetField(fieldName);
            return (T)fi.GetValue(boxedTuple);
        }

        public (ArcCurve Arc, double Dev, string Log) GetArcCurve(
            GeometryBase geom,
            double docTol,
            double? overrideDevTol = null,
            double? overrideMinLen = null,
            bool bypassMaxRadius = false,
            double? overrideTanTol = null,
            bool? overrideTolByRatio = null)
        {
            object raw = _miGetArcCurve.Invoke(null, new object[]
            {
                geom, docTol, overrideDevTol, overrideMinLen, bypassMaxRadius, overrideTanTol, overrideTolByRatio
            });
            if (raw is ValueTuple<ArcCurve, double, string> vt) return vt;
            return (GetField<ArcCurve>(raw, "Item1"), GetField<double>(raw, "Item2"), GetField<string>(raw, "Item3"));
        }

        public (LineCurve Line, double Dev, string Log) GetLineCurve(
            GeometryBase geom,
            double docTol,
            double? overrideDevTol = null,
            double? overrideMinLen = null,
            bool? overrideTolByRatio = null,
            bool? overrideProcessArcs = null)
        {
            object raw = _miGetLineCurve6.Invoke(null, new object[]
            {
                geom, docTol, overrideDevTol, overrideMinLen, overrideTolByRatio, overrideProcessArcs
            });
            if (raw is ValueTuple<LineCurve, double, string> vt) return vt;
            return (GetField<LineCurve>(raw, "Item1"), GetField<double>(raw, "Item2"), GetField<string>(raw, "Item3"));
        }

        public Curve AbsorbMicroSegments(
            Curve currentCurve,
            Curve inputRefCurve,
            double minSegLen,
            double distTol,
            double lineTol,
            double minKinkAngleDeg,
            List<int> bezierDegrees,
            bool convertToNonrational,
            double docAbsTol)
        {
            return (Curve)_miAbsorbMicroSegments.Invoke(null, new object[]
            {
                currentCurve, inputRefCurve, minSegLen, distTol, lineTol,
                minKinkAngleDeg, bezierDegrees, convertToNonrational, docAbsTol
            });
        }

        public (NurbsCurve Optimized, double MaxDev, string Log) OptimizeKnots(
            NurbsCurve curveIn, double devTol, string preserveEndName = "Tangency", bool debug = false)
        {
            object enumVal = Enum.Parse(_preserveEndEnumType, preserveEndName);
            object raw = _miOptimizeKnots4.Invoke(null, new object[] { curveIn, devTol, enumVal, debug });
            if (raw is ValueTuple<NurbsCurve, double, string> vt) return vt;
            return (GetField<NurbsCurve>(raw, "Item1"), GetField<double>(raw, "Item2"), GetField<string>(raw, "Item3"));
        }

        public bool TryConnectCurveEndsWithFallback(
            Curve crvA, bool modT1A, Curve crvB, bool modT1B,
            double tolerance, double maxExcursionLimit,
            Point3d? pickPtA, Point3d? pickPtB,
            bool allowClosestPointFallback,
            out Curve outA, out Curve outB, out double residualGap, out string logMessage,
            bool debug = false)
        {
            object[] args =
            {
                crvA, modT1A, crvB, modT1B,
                tolerance, maxExcursionLimit,
                pickPtA, pickPtB,
                allowClosestPointFallback,
                null, null, 0.0, string.Empty, debug
            };
            bool ok = (bool)_miConnectEndsWithFallback14.Invoke(null, args);
            outA = (Curve)args[9];
            outB = (Curve)args[10];
            residualGap = (double)args[11];
            logMessage = (string)args[12];
            return ok;
        }

        public bool TryConnectOwnEndsWithFallback(
            Curve crv, double tolerance, double maxExcursionLimit,
            Point3d? pickPt1, Point3d? pickPt2,
            bool closeIfWithinJoinTol, double joinTol,
            bool allowClosestPointFallback,
            out Curve outCurve, out double initGap, out double residualGap, out bool wasClosed, out string logMessage,
            bool debug = false)
        {
            object[] args =
            {
                crv, tolerance, maxExcursionLimit,
                pickPt1, pickPt2,
                closeIfWithinJoinTol, joinTol,
                allowClosestPointFallback,
                null, 0.0, 0.0, false, string.Empty, debug
            };
            bool ok = (bool)_miConnectOwnEndsWithFallback14.Invoke(null, args);
            outCurve = (Curve)args[8];
            initGap = (double)args[9];
            residualGap = (double)args[10];
            wasClosed = (bool)args[11];
            logMessage = (string)args[12];
            return ok;
        }

        public (NurbsCurve Bezier, double Dev, string Log) TryConvertBezier(
            Curve crvIn,
            List<int> targetDegrees,
            bool limitDev,
            double devTol,
            string preserveEndsName,
            bool convertToNonrational = true,
            bool includeLines = false,
            bool includeArcs = false,
            bool includeOtherConical = true,
            bool includeRational = true,
            bool includeBeziers = true)
        {
            object enumVal = Enum.Parse(_preserveEndEnumType, preserveEndsName);
            object raw = _miTryConvertBezier.Invoke(null, new object[]
            {
                crvIn, targetDegrees, limitDev, devTol, enumVal, convertToNonrational,
                includeLines, includeArcs, includeOtherConical, includeRational, includeBeziers, false
            });
            if (raw is ValueTuple<NurbsCurve, double, string> vt) return vt;
            return (GetField<NurbsCurve>(raw, "Item1"), GetField<double>(raw, "Item2"), GetField<string>(raw, "Item3"));
        }

        public (NurbsCurve Bezier, double Dev, bool WasSkipped, string Log) TryConvertBezierDetailed(
            Curve crvIn,
            List<int> targetDegrees,
            bool limitDev,
            double devTol,
            string preserveEndsName,
            bool matchInputDegree,
            bool convertToNonrational = true,
            bool includeLines = false,
            bool includeArcs = false,
            bool includeOtherConical = true,
            bool includeRational = true,
            bool includeBeziers = false)
        {
            object enumVal = Enum.Parse(_preserveEndEnumType, preserveEndsName);
            object raw = _miTryConvertBezierDetailed13.Invoke(null, new object[]
            {
                crvIn, targetDegrees, limitDev, devTol, enumVal, convertToNonrational,
                includeLines, includeArcs, includeOtherConical, includeRational, includeBeziers, false, matchInputDegree
            });
            if (raw is ValueTuple<NurbsCurve, double, bool, string> vt) return vt;
            return (
                GetField<NurbsCurve>(raw, "Item1"),
                GetField<double>(raw, "Item2"),
                GetField<bool>(raw, "Item3"),
                GetField<string>(raw, "Item4"));
        }

        public (NurbsCurve Uniform, double Dev, string Log) TryMakeUniformStandalone(
            Curve crvIn, bool limitDev, double devTol, bool preserveEndTangents, bool preserveEndCurvatures)
        {
            object raw = _miTryMakeUniform5.Invoke(null, new object[]
            {
                crvIn, limitDev, devTol, preserveEndTangents, preserveEndCurvatures
            });
            if (raw is ValueTuple<NurbsCurve, double, string> vt) return vt;
            return (GetField<NurbsCurve>(raw, "Item1"), GetField<double>(raw, "Item2"), GetField<string>(raw, "Item3"));
        }

        public (NurbsCurve Uniform, double Dev, string Log) TryMakeUniformWithSpans(
            Curve crvIn, bool limitDev, double devTol, bool preserveEndTangents, bool preserveEndCurvatures,
            bool increaseSpansAsNeeded, int maxSpans = 64)
        {
            object raw = _miTryMakeUniform7.Invoke(null, new object[]
            {
                crvIn, limitDev, devTol, preserveEndTangents, preserveEndCurvatures, increaseSpansAsNeeded, maxSpans
            });
            if (raw is ValueTuple<NurbsCurve, double, string> vt) return vt;
            return (GetField<NurbsCurve>(raw, "Item1"), GetField<double>(raw, "Item2"), GetField<string>(raw, "Item3"));
        }

        public (NurbsCurve Uniform, double Dev, string Log) TryMakeUniformFull(
            Curve crvIn, bool limitDev, double devTol, bool preserveEndTangents, bool preserveEndCurvatures,
            bool increaseSpansAsNeeded, int maxSpans, bool convertToNonrational)
        {
            object raw = _miTryMakeUniform8.Invoke(null, new object[]
            {
                crvIn, limitDev, devTol, preserveEndTangents, preserveEndCurvatures,
                increaseSpansAsNeeded, maxSpans, convertToNonrational
            });
            if (raw is ValueTuple<NurbsCurve, double, string> vt) return vt;
            return (GetField<NurbsCurve>(raw, "Item1"), GetField<double>(raw, "Item2"), GetField<string>(raw, "Item3"));
        }

        public (Curve Result, string ErrorMsg) MatchOneCurve(
            Curve crvToMod, Curve crvRef, bool modT1, bool refT1,
            int continuity, int preserveOtherEnd,
            int lineMode, int arcMode, int nurbsMode, int incrAsNeeded,
            double devTol, bool preventExtraInflections,
            bool preserveInternalContinuity, int maxInternalContinuity = 2,
            double posTol = 1e-6, double angleTolDeg = 0.05, double curvTolPct = 1.0)
        {
            object raw = _miMatchOne18.Invoke(null, new object[]
            {
                crvToMod, crvRef, modT1, refT1, continuity, preserveOtherEnd,
                lineMode, arcMode, nurbsMode, incrAsNeeded, devTol,
                preventExtraInflections, preserveInternalContinuity, maxInternalContinuity,
                posTol, angleTolDeg, curvTolPct, false
            });
            if (raw is ValueTuple<Curve, string> vt) return vt;
            return (GetField<Curve>(raw, "Item1"), GetField<string>(raw, "Item2"));
        }

        public (Curve ResultA, Curve ResultB, string ErrorMsg) MatchBothCurves(
            Curve crvA, Curve crvB, bool modT1A, bool modT1B,
            int continuity, int preserveOtherEnd,
            int lineMode, int arcMode, int nurbsMode, int incrAsNeeded,
            double devTol, bool preventExtraInflections,
            bool preserveInternalContinuity, int maxInternalContinuity = 2,
            double posTol = 1e-6, double angleTolDeg = 0.05, double curvTolPct = 1.0)
        {
            object raw = _miMatchBoth18.Invoke(null, new object[]
            {
                crvA, crvB, modT1A, modT1B, continuity, preserveOtherEnd,
                lineMode, arcMode, nurbsMode, incrAsNeeded, devTol,
                preventExtraInflections, preserveInternalContinuity, maxInternalContinuity,
                posTol, angleTolDeg, curvTolPct, false
            });
            if (raw is ValueTuple<Curve, Curve, string> vt) return vt;
            return (GetField<Curve>(raw, "Item1"), GetField<Curve>(raw, "Item2"), GetField<string>(raw, "Item3"));
        }

        public bool AreCurvesAtContinuity(
            Curve cA, bool t1A, Curve cB, bool t1B,
            int targetContinuity, double posTol = 1e-3, double angleTolDeg = 0.1, double curvTolPct = 5.0)
        {
            return (bool)_miAreAtContinuity.Invoke(null, new object[]
            {
                cA, t1A, cB, t1B, targetContinuity, posTol, angleTolDeg, curvTolPct
            });
        }

        public Curve SmoothPolyCurve(
            PolyCurve pc, int continuityMode, double minKinkAngle,
            bool limitCrvDev, double devTol,
            int lineMode = 1, int arcMode = 1, int nurbsMode = 2, int incrAsNeeded = 0)
        {
            return (Curve)_miSmoothSolve20.Invoke(null, new object[]
            {
                pc, continuityMode, minKinkAngle, 0.05, 1.0, devTol,
                true, limitCrvDev, lineMode, arcMode, nurbsMode, incrAsNeeded,
                true, true, 2, 2, 1e-6, null, double.MaxValue, false
            });
        }

        public (Curve ResultCurve, int OrigSegs, int NewSegs, double MaxDev) SimplifyPipeline(
            Curve input, double distTol, double minKinkDeg,
            double lineTol, double arcBulgeTol, double minSegLen,
            bool doLines, bool doArcs, bool doSmooth, int smoothMode,
            bool doBeziers, List<int> bezDegrees,
            bool doUniform, List<int> uniDegrees,
            int knotSplitMode, bool doPolylineOutput, int priorityMode)
        {
            object raw = _miExecutePipeline25.Invoke(null, new object[]
            {
                input, distTol, minKinkDeg, lineTol, arcBulgeTol, minSegLen,
                doLines, doArcs, doSmooth, smoothMode,
                doBeziers, bezDegrees, doUniform, knotSplitMode, doPolylineOutput,
                1, 1, 2, 0, true, true, 2, 2, uniDegrees, priorityMode
            });
            if (raw is ValueTuple<Curve, int, int, double> vt) return vt;
            return (
                GetField<Curve>(raw, "Item1"),
                GetField<int>(raw, "Item2"),
                GetField<int>(raw, "Item3"),
                GetField<double>(raw, "Item4"));
        }
    }

    public static void Run(RhinoDoc doc, bool createSpotCheckGeometry)
    {
        if (doc == null)
        {
            RhinoApp.WriteLine("[Error] No active Rhino document.");
            return;
        }

        Stopwatch totalSw = Stopwatch.StartNew();
        CadacombsApi api;
        try
        {
            api = CadacombsApi.Bind();
        }
        catch (Exception ex)
        {
            RhinoApp.WriteLine($"[FATAL] CADacombs binding failed: {ex.Message}");
            return;
        }

        string loc = string.IsNullOrEmpty(api.Assembly.Location) ? "(in-memory)" : api.Assembly.Location;
        string stamp = File.Exists(loc) ? File.GetLastWriteTime(loc).ToString("yyyy-MM-dd HH:mm:ss") : "n/a";
        double docTol = doc.ModelAbsoluteTolerance > 0.0 ? doc.ModelAbsoluteTolerance : 0.01;

        RhinoApp.WriteLine("======================================================================");
        RhinoApp.WriteLine("CADacombs 0.2.12-alpha Curve Regression Suite");
        RhinoApp.WriteLine($"Assembly : {api.Assembly.GetName().Name} v{api.Assembly.GetName().Version}");
        RhinoApp.WriteLine($"Location : {loc} (Built: {stamp})");
        RhinoApp.WriteLine($"DocTol   : {docTol:G} ({doc.ModelUnitSystem})");
        RhinoApp.WriteLine("----------------------------------------------------------------------");

        int passCount = 0;
        int failCount = 0;
        var failures = new List<string>();

        void Check(string id, string title, Func<(bool Ok, string Detail)> testFn)
        {
            Stopwatch sw = Stopwatch.StartNew();
            try
            {
                var (ok, detail) = testFn();
                sw.Stop();
                if (ok)
                {
                    passCount++;
                    RhinoApp.WriteLine($"[PASS] {id,-7} {title,-46} ({sw.ElapsedMilliseconds} ms) {detail}");
                }
                else
                {
                    failCount++;
                    string msg = $"[FAIL] {id,-7} {title} -> {detail}";
                    failures.Add(msg);
                    RhinoApp.WriteLine(msg);
                }
            }
            catch (Exception ex)
            {
                sw.Stop();
                Exception root = ex is TargetInvocationException tie && tie.InnerException != null ? tie.InnerException : ex;
                failCount++;
                string msg = $"[FAIL] {id,-7} {title} -> Exception ({root.GetType().Name}): {root.Message}";
                failures.Add(msg);
                RhinoApp.WriteLine(msg);
            }
        }

        // ------------------------------------------------------------------
        // 1. ConvertToArcLogic (Standalone Options Snapshot & Restore)
        // ------------------------------------------------------------------
        RunArcTests(doc, api, docTol, Check);

        // ------------------------------------------------------------------
        // 2. ConvertToLineLogic (Standalone Options Snapshot & Restore)
        // ------------------------------------------------------------------
        RunLineTests(doc, api, docTol, Check);

        // ------------------------------------------------------------------
        // 3. ConvertToBezierLogic
        // ------------------------------------------------------------------
        RunBezierTests(api, Check);

        // ------------------------------------------------------------------
        // 4. ConvertToUniformCurveLogic (5-Param Standalone Overload)
        // ------------------------------------------------------------------
        RunUniformTests(api, Check);

        // ------------------------------------------------------------------
        // 5. KnotRemovalUtils (ccRemoveCrvKnots Core)
        // ------------------------------------------------------------------
        RunKnotRemovalTests(api, Check);

        // ------------------------------------------------------------------
        // 6. CurveConnectLogic (ccConnectCrv Core Edge Cases)
        // ------------------------------------------------------------------
        RunConnectTests(api, Check);

        // ------------------------------------------------------------------
        // 7. CurveMatchMath (Standalone ccMatchCrv Entry Points)
        // ------------------------------------------------------------------
        RunMatchTests(api, Check);

        // ------------------------------------------------------------------
        // 8. Compound Guard Rails (ccSmoothPolycrvJoints & ccSimplifyCrv)
        // ------------------------------------------------------------------
        RunCompoundGuardTests(api, docTol, Check);

        totalSw.Stop();
        RhinoApp.WriteLine("----------------------------------------------------------------------");
        RhinoApp.WriteLine($"Summary  : {passCount} PASSED, {failCount} FAILED in {totalSw.ElapsedMilliseconds} ms.");
        if (failures.Count > 0)
        {
            RhinoApp.WriteLine("Failures :");
            foreach (string f in failures)
                RhinoApp.WriteLine("  " + f);
        }

        if (createSpotCheckGeometry)
        {
            GenerateSpotCheckLayer(doc);
        }
        RhinoApp.WriteLine("======================================================================");
    }

    // ==========================================================================
    // 1. ARC CONVERSION TESTS
    // ==========================================================================
    private static void RunArcTests(
        RhinoDoc doc, CadacombsApi api, double docTol, Action<string, string, Func<(bool, string)>> Check)
    {
        Type opt = api.ArcOptionsType;
        object GetOpt(string prop) => opt.GetProperty(prop, BindingFlags.Public | BindingFlags.Static).GetValue(null);
        void SetOpt(string prop, object val) => opt.GetProperty(prop, BindingFlags.Public | BindingFlags.Static).SetValue(null, val);

        object origByRatio = GetOpt("TolByRatio");
        object origRatio = GetOpt("TolRatio");
        object origDevTol = GetOpt("DevTol");
        object origTanTol = GetOpt("TanTol");
        object origMinLen = GetOpt("MinNewCrvLen");
        object origMinBulge = GetOpt("MinArcBulge");

        try
        {
            SetOpt("TolByRatio", false);
            SetOpt("TolRatio", 1000.0);
            SetOpt("DevTol", 1e-4);
            SetOpt("TanTol", 1.0);
            SetOpt("MinNewCrvLen", 0.1);
            SetOpt("MinArcBulge", 0.1);

            Check("ARC-01", "Standalone rational 90-deg NURBS arc -> ArcCurve", () =>
            {
                using var nc = new Arc(Plane.WorldXY, 10.0, 0.5 * Math.PI).ToNurbsCurve();
                var res = api.GetArcCurve(nc, docTol);
                using var arc = res.Arc;
                bool ok = arc != null && Math.Abs(arc.Radius - 10.0) < 1e-4 && res.Dev <= 1e-4;
                return (ok, arc != null ? $"R={arc.Radius:F4}, Dev={res.Dev:E2}" : $"Null ({res.Log})");
            });

            Check("ARC-02", "Cubic Bezier arc approx respects DevTol threshold", () =>
            {
                using var cubArc = BuildCubicQuarterArcApprox(10.0);
                SetOpt("DevTol", 1e-5);
                var tight = api.GetArcCurve(cubArc, 1e-4);
                tight.Arc?.Dispose();

                SetOpt("DevTol", 0.01);
                var loose = api.GetArcCurve(cubArc, 1e-4);
                using var arc = loose.Arc;

                bool ok = tight.Arc == null && arc != null && Math.Abs(arc.Radius - 10.0) < 0.02 && loose.Dev <= 0.01;
                return (ok, $"TightNull={tight.Arc == null}, LooseDev={loose.Dev:E3}");
            });

            Check("ARC-03", "Closed 4-span rational NURBS circle -> closed ArcCurve", () =>
            {
                SetOpt("DevTol", 1e-4);
                using var circleNc = new Circle(Plane.WorldXY, 8.0).ToNurbsCurve();
                var res = api.GetArcCurve(circleNc, docTol);
                using var arc = res.Arc;
                bool ok = arc != null && arc.IsClosed && Math.Abs(arc.Radius - 8.0) < 1e-4;
                return (ok, arc != null ? $"Closed={arc.IsClosed}, R={arc.Radius:F4}" : $"Null ({res.Log})");
            });

            Check("ARC-04", "MinArcBulge guard & bypass + Line/S-crv reject", () =>
            {
                SetOpt("DevTol", 0.05);
                SetOpt("MinArcBulge", 0.1);
                using var shallowArcNc = new Arc(
                    new Point3d(0, 0, 0), new Point3d(10, 0.002, 0), new Point3d(20, 0, 0)).ToNurbsCurve();

                var blocked = api.GetArcCurve(shallowArcNc, 1e-4, bypassMaxRadius: false);
                var bypassed = api.GetArcCurve(shallowArcNc, 1e-4, bypassMaxRadius: true);
                using var bypArc = bypassed.Arc;
                blocked.Arc?.Dispose();

                using var line = new LineCurve(Point3d.Origin, new Point3d(10, 0, 0));
                var lineRes = api.GetArcCurve(line, 1e-4);
                lineRes.Arc?.Dispose();

                using var sCrv = NurbsCurve.Create(false, 3, new[]
                {
                    new Point3d(0, 0, 0), new Point3d(3, 4, 0), new Point3d(7, -4, 0), new Point3d(10, 0, 0)
                });
                var sRes = api.GetArcCurve(sCrv, 1e-4);
                sRes.Arc?.Dispose();

                bool ok = blocked.Arc == null && bypArc != null && lineRes.Arc == null && sRes.Arc == null;
                return (ok, $"Blocked={blocked.Arc == null}, Bypassed={bypArc != null}, SRejected={sRes.Arc == null}");
            });

            Check("ARC-05", "TolByRatio pass/fail & MinNewCrvLen rejection", () =>
            {
                using var cubArc = BuildCubicQuarterArcApprox(10.0); // len ~ 15.708, dev ~ 0.00273 => ratio ~ 5750
                SetOpt("TolByRatio", true);
                SetOpt("MinArcBulge", 0.0);
                SetOpt("MinNewCrvLen", 0.1);
                SetOpt("TanTol", 1.0);

                SetOpt("TolRatio", 10000.0);
                var strictRatio = api.GetArcCurve(cubArc, 1e-4);
                strictRatio.Arc?.Dispose();

                SetOpt("TolRatio", 1000.0);
                var passRatio = api.GetArcCurve(cubArc, 1e-4);
                using var ratioArc = passRatio.Arc;

                SetOpt("TolByRatio", false);
                SetOpt("DevTol", 0.05);
                SetOpt("MinNewCrvLen", 5.0);
                using var shortArcNc = new Arc(Plane.WorldXY, 1.0, 0.5 * Math.PI).ToNurbsCurve(); // len ~ 1.57 < 5.0
                var tooShort = api.GetArcCurve(shortArcNc, 1e-4);
                tooShort.Arc?.Dispose();

                var overrideShort = api.GetArcCurve(shortArcNc, 1e-4, overrideMinLen: 0.5);
                using var shortOk = overrideShort.Arc;

                bool ok = strictRatio.Arc == null && ratioArc != null && tooShort.Arc == null && shortOk != null;
                return (ok, $"StrictRatioNull={strictRatio.Arc == null}, PassRatio={ratioArc != null}, TooShortNull={tooShort.Arc == null}");
            });

            Check("ARC-06", "TanTol rejects excessive end tangent within DevTol", () =>
            {
                SetOpt("TolByRatio", false);
                SetOpt("DevTol", 0.1);
                SetOpt("MinNewCrvLen", 0.1);
                SetOpt("MinArcBulge", 0.0);
                SetOpt("TanTol", 1.0);

                using var exactArcNc = new Arc(Plane.WorldXY, 10.0, Math.PI / 3.0).ToNurbsCurve();
                using var twisted = exactArcNc.Rebuild(12, 3, true);
                // Rotate P[1] around P[0] by 8 deg so end tangent diverges ~8 deg while curve stays within ~0.025 < DevTol=0.1
                Point3d p0 = twisted.Points[0].Location;
                Point3d p1 = twisted.Points[1].Location;
                Vector3d leg = p1 - p0;
                leg.Rotate(RhinoMath.ToRadians(8.0), Vector3d.ZAxis);
                twisted.Points.SetPoint(1, p0 + leg);

                var blockedByTan = api.GetArcCurve(twisted, 1e-4);
                blockedByTan.Arc?.Dispose();

                var relaxedTan = api.GetArcCurve(twisted, 1e-4, overrideTanTol: 15.0);
                using var tanOkArc = relaxedTan.Arc;

                bool ok = blockedByTan.Arc == null && tanOkArc != null && Math.Abs(tanOkArc.Radius - 10.0) < 0.15;
                return (ok, $"BlockedAt1Deg={blockedByTan.Arc == null}, PassedAt15Deg={tanOkArc != null} (Dev={relaxedTan.Dev:F4})");
            });

            Check("ARC-07", "ConvertToArcOptions.SyncForDocument unit scaling", () =>
            {
                FieldInfo fiUnits = opt.GetField("_lastUnitSystem", BindingFlags.NonPublic | BindingFlags.Static);
                FieldInfo fiMpu = opt.GetField("_lastMetersPerUnit", BindingFlags.NonPublic | BindingFlags.Static);
                FieldInfo fiDev = opt.GetField("_devTol", BindingFlags.NonPublic | BindingFlags.Static);
                FieldInfo fiMinL = opt.GetField("_minNewCrvLen", BindingFlags.NonPublic | BindingFlags.Static);
                FieldInfo fiBulge = opt.GetField("_minArcBulge", BindingFlags.NonPublic | BindingFlags.Static);
                MethodInfo miSync = opt.GetMethod("SyncForDocument", BindingFlags.Public | BindingFlags.Static);

                object savedUnits = fiUnits.GetValue(null);
                object savedMpu = fiMpu.GetValue(null);
                object savedDev = fiDev.GetValue(null);
                object savedMinL = fiMinL.GetValue(null);
                object savedBulge = fiBulge.GetValue(null);

                try
                {
                    UnitSystem curUnits = doc.ModelUnitSystem;
                    UnitSystem simPrev = curUnits == UnitSystem.Meters ? UnitSystem.Millimeters : UnitSystem.Meters;
                    double expectedScale = RhinoMath.UnitScale(simPrev, curUnits);

                    SetOpt("DevTol", 0.5);
                    SetOpt("MinNewCrvLen", 2.0);
                    SetOpt("MinArcBulge", 0.25);
                    fiUnits.SetValue(null, simPrev);
                    fiMpu.SetValue(null, RhinoMath.UnitScale(simPrev, UnitSystem.Meters));

                    miSync.Invoke(null, new object[] { doc });

                    double sDev = (double)GetOpt("DevTol");
                    double sMinL = (double)GetOpt("MinNewCrvLen");
                    double sBulge = (double)GetOpt("MinArcBulge");

                    if (curUnits == UnitSystem.None || curUnits == UnitSystem.Unset)
                        return (true, "Skipped scaling assertion on unitless doc");

                    double tol = 1e-9 * Math.Max(1.0, expectedScale);
                    bool ok = Math.Abs(sDev - 0.5 * expectedScale) <= tol &&
                              Math.Abs(sMinL - 2.0 * expectedScale) <= tol &&
                              Math.Abs(sBulge - 0.25 * expectedScale) <= tol;
                    return (ok, $"Scale={expectedScale:G}, Dev={sDev:G}, MinLen={sMinL:G}, Bulge={sBulge:G}");
                }
                finally
                {
                    fiDev.SetValue(null, savedDev);
                    fiMinL.SetValue(null, savedMinL);
                    fiBulge.SetValue(null, savedBulge);
                    fiUnits.SetValue(null, savedUnits);
                    fiMpu.SetValue(null, savedMpu);
                }
            });
        }
        finally
        {
            SetOpt("TolByRatio", origByRatio);
            SetOpt("TolRatio", origRatio);
            SetOpt("DevTol", origDevTol);
            SetOpt("TanTol", origTanTol);
            SetOpt("MinNewCrvLen", origMinLen);
            SetOpt("MinArcBulge", origMinBulge);
        }
    }

    // ==========================================================================
    // 2. BEZIER CONVERSION TESTS
    // ==========================================================================
    private static void RunBezierTests(
        CadacombsApi api, Action<string, string, Func<(bool, string)>> Check)
    {
        Check("BEZ-01", "Symmetric Deg-5 Bezier -> Deg-3 cubic bulge fit", () =>
        {
            using var deg5 = BuildB1BezierOnly();
            var res = api.TryConvertBezier(deg5, new List<int> { 2, 3, 5 }, true, 0.05, "Tangency");
            using var bez = res.Bezier;
            bool tansOk = bez != null &&
                          RhinoMath.ToDegrees(Vector3d.VectorAngle(deg5.TangentAtStart, bez.TangentAtStart)) < 0.05 &&
                          RhinoMath.ToDegrees(Vector3d.VectorAngle(deg5.TangentAtEnd, bez.TangentAtEnd)) < 0.05;
            bool ok = bez != null && !bez.IsRational && bez.SpanCount == 1 && bez.Degree == 3 && res.Dev <= 0.05 && tansOk;
            return (ok, bez != null ? $"Deg={bez.Degree}, Dev={res.Dev:F5}" : $"Null ({res.Log})");
        });

        Check("BEZ-02", "Asymmetric 3D Deg-4 Bezier -> Deg-3 cubic fit", () =>
        {
            using var bez3d = BuildB4BezierOnly();
            var res = api.TryConvertBezier(bez3d, new List<int> { 3 }, true, 0.08, "Tangency");
            using var bez = res.Bezier;
            bool tansOk = bez != null &&
                          RhinoMath.ToDegrees(Vector3d.VectorAngle(bez3d.TangentAtStart, bez.TangentAtStart)) < 0.05 &&
                          RhinoMath.ToDegrees(Vector3d.VectorAngle(bez3d.TangentAtEnd, bez.TangentAtEnd)) < 0.05;
            bool ok = bez != null && bez.Degree == 3 && bez.SpanCount == 1 && res.Dev <= 0.08 && tansOk;
            return (ok, bez != null ? $"Deg={bez.Degree}, Dev={res.Dev:F5}" : $"Null ({res.Log})");
        });

        Check("BEZ-03", "Unbounded (LimitDev=No) & tight Deg4->Deg5 elevation", () =>
        {
            using var c3Bez = BuildC3BezierOnly();
            var unbound = api.TryConvertBezier(c3Bez, new List<int> { 3 }, false, 0.0, "Tangency");
            using var bUnb = unbound.Bezier;

            var tightElev = api.TryConvertBezier(c3Bez, new List<int> { 2, 3, 5 }, true, 1e-4, "Tangency");
            using var bElev = tightElev.Bezier;

            bool ok = bUnb != null && bUnb.Degree == 3 && unbound.Dev < 0.05 &&
                      bElev != null && bElev.Degree == 5 && tightElev.Dev <= 1e-9;
            return (ok, $"UnboundDeg={bUnb?.Degree} (Dev={unbound.Dev:F4}), TightElevDeg={bElev?.Degree}");
        });

        Check("BEZ-04", "Multi-span D4 disposal guard & C2 knot removal", () =>
        {
            using var d4 = BuildD4_NonUniformMultiSpan();
            var failRes = api.TryConvertBezier(d4, new List<int> { 2, 3, 5 }, true, 1e-4, "Tangency");
            failRes.Bezier?.Dispose();
            bool d4StillAlive = d4.IsValid && d4.Degree == 3;

            using var splitCubic = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(0, 0, 0), new Point3d(3, 5, 0), new Point3d(8, 4, 0), new Point3d(12, 0, 0)
            });
            Interval dom = splitCubic.Domain;
            splitCubic.Knots.InsertKnot(dom.ParameterAt(0.35));
            splitCubic.Knots.InsertKnot(dom.ParameterAt(0.70));

            var collapseRes = api.TryConvertBezier(splitCubic, new List<int> { 3 }, true, 1e-4, "Tangency");
            using var collapsed = collapseRes.Bezier;

            bool ok = failRes.Bezier == null && d4StillAlive &&
                      collapsed != null && collapsed.SpanCount == 1 && collapsed.Degree == 3 && collapseRes.Dev <= 1e-4;
            return (ok, $"D4Alive={d4StillAlive}, CollapsedSpans={collapsed?.SpanCount}");
        });

        Check("BEZ-05", "PreserveEnds=Curvature reduces Deg-6 -> Deg-5 G2", () =>
        {
            using var deg6 = BuildB1BezierOnly();
            deg6.IncreaseDegree(6);
            Point3d midCv = deg6.Points[3].Location;
            deg6.Points.SetPoint(3, midCv + new Vector3d(0.0, 0.02, 0.0));

            Vector3d k0 = deg6.CurvatureAt(deg6.Domain.T0);
            Vector3d k1 = deg6.CurvatureAt(deg6.Domain.T1);

            var res = api.TryConvertBezier(deg6, new List<int> { 2, 3, 5 }, true, 0.1, "Curvature");
            using var bez = res.Bezier;
            bool curvOk = bez != null &&
                          RelativeVectorError(k0, bez.CurvatureAt(bez.Domain.T0)) <= 0.02 &&
                          RelativeVectorError(k1, bez.CurvatureAt(bez.Domain.T1)) <= 0.02;

            bool ok = bez != null && bez.Degree == 5 && bez.SpanCount == 1 && curvOk;
            return (ok, bez != null ? $"Deg={bez.Degree}, CurvPreserved={curvOk}" : $"Null ({res.Log})");
        });

        Check("BEZ-06", "Same-deg 2-span D3 cubic fallback & MatchInputDegree", () =>
        {
            Point3d b0 = new Point3d(0, 0, 0), b1 = new Point3d(3, 6, 0), b2 = new Point3d(9, 6, 0), b3 = new Point3d(12, 0, 0);
            using var deg3TwoSpan = new NurbsCurve(3, false, 4, 5);
            double[] knots = { 0, 0, 0, 0.5, 1, 1, 1 };
            for (int i = 0; i < knots.Length; i++) deg3TwoSpan.Knots[i] = knots[i];
            Point3d[] cvs = { b0, 0.5 * (b0 + b1), 0.5 * (b1 + b2) + new Vector3d(0, 1.5, 0), 0.5 * (b2 + b3), b3 };
            for (int i = 0; i < cvs.Length; i++) deg3TwoSpan.Points.SetPoint(i, cvs[i]);

            var r3 = api.TryConvertBezier(deg3TwoSpan, new List<int> { 3 }, true, 0.1, "Tangency");
            using var bez3 = r3.Bezier;

            using var deg4TwoSpan = (NurbsCurve)deg3TwoSpan.DuplicateCurve();
            deg4TwoSpan.IncreaseDegree(4);
            var rMatch4 = api.TryConvertBezierDetailed(deg4TwoSpan, null, true, 0.1, "Tangency", matchInputDegree: true);
            using var bez4 = rMatch4.Bezier;

            bool ok = bez3 != null && bez3.Degree == 3 && bez3.SpanCount == 1 && r3.Dev < 0.06 &&
                      bez4 != null && bez4.Degree == 4 && bez4.SpanCount == 1 && rMatch4.Dev <= 0.1;
            return (ok, $"D3Dev={r3.Dev:F4}, MatchD4Deg={bez4?.Degree} (Dev={rMatch4.Dev:E3})");
        });

        Check("BEZ-07", "Piecewise-Bezier C1 domain matching collapses 1:20 spans", () =>
        {
            using var baseCub = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(0, 0, 0), new Point3d(3, 5, 0), new Point3d(9, 4, 0), new Point3d(12, 0, 0)
            });
            double tSplit = baseCub.Domain.ParameterAt(0.35);
            Curve[] halves = baseCub.Split(tSplit);
            using var s0 = halves[0].ToNurbsCurve();
            using var s1 = halves[1].ToNurbsCurve();
            halves[0].Dispose();
            halves[1].Dispose();
            s0.Domain = new Interval(0.0, 1.0);
            s1.Domain = new Interval(1.0, 21.0); // 1 : 20 skewed parameterization

            Curve[] joined = Curve.JoinCurves(new Curve[] { s0, s1 }, 1e-6, true);
            using var skewedNc = joined[0].ToNurbsCurve();
            foreach (var jc in joined) jc.Dispose();

            var res = api.TryConvertBezier(skewedNc, new List<int> { 3 }, true, 1e-5, "Tangency");
            using var bez = res.Bezier;
            bool ok = bez != null && bez.SpanCount == 1 && bez.Degree == 3 && res.Dev <= 1e-5;
            return (ok, bez != null ? $"Spans={bez.SpanCount}, Dev={res.Dev:E2}" : $"Null ({res.Log})");
        });

        Check("BEZ-08", "Non-rat Deg-2 Bezier elevates with OtherConical=No", () =>
        {
            using var deg2Bez = NurbsCurve.Create(false, 2, new[]
            {
                new Point3d(0, 0, 0), new Point3d(5, 4, 0), new Point3d(10, 0, 0)
            });

            var elevRes = api.TryConvertBezierDetailed(
                deg2Bez, new List<int> { 3, 5 }, true, 0.01, "Tangency",
                matchInputDegree: false, convertToNonrational: true,
                includeLines: false, includeArcs: false, includeOtherConical: false,
                includeRational: false, includeBeziers: true);
            using var elevBez = elevRes.Bezier;

            var skipBezOff = api.TryConvertBezierDetailed(
                deg2Bez, new List<int> { 3, 5 }, true, 0.01, "Tangency",
                matchInputDegree: false, convertToNonrational: true,
                includeLines: false, includeArcs: false, includeOtherConical: false,
                includeRational: false, includeBeziers: false);
            skipBezOff.Bezier?.Dispose();

            using var ratHyp = new NurbsCurve(3, true, 3, 3);
            ratHyp.Knots.CreateUniformKnots(1.0);
            ratHyp.Points.SetPoint(0, new Point3d(0, 0, 0), 1.0);
            ratHyp.Points.SetPoint(1, new Point3d(5, 6, 0), 1.6);
            ratHyp.Points.SetPoint(2, new Point3d(10, 0, 0), 1.0);

            var skipConic = api.TryConvertBezierDetailed(
                ratHyp, new List<int> { 3, 5 }, true, 0.5, "Tangency",
                matchInputDegree: false, convertToNonrational: true,
                includeLines: false, includeArcs: false, includeOtherConical: false,
                includeRational: true, includeBeziers: true);
            skipConic.Bezier?.Dispose();

            bool elevOk = elevBez != null && !elevBez.IsRational && elevBez.SpanCount == 1 &&
                          elevBez.Degree == 3 && !elevRes.WasSkipped && elevRes.Dev <= 1e-9;
            bool skipOk = skipBezOff.Bezier == null && skipBezOff.WasSkipped &&
                          skipConic.Bezier == null && skipConic.WasSkipped;
            return (elevOk && skipOk, $"ElevDeg={elevBez?.Degree}, BezOffSkipped={skipBezOff.WasSkipped}, RatConicSkipped={skipConic.WasSkipped}");
        });
    }

    // ==========================================================================
    // 3. UNIFORM CURVE CONVERSION TESTS (5-PARAM STANDALONE OVERLOAD)
    // ==========================================================================
    private static void RunUniformTests(
        CadacombsApi api, Action<string, string, Func<(bool, string)>> Check)
    {
        Check("UNI-01", "Already-uniform multi-span cubic returns null", () =>
        {
            using var uni = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(0, 0, 0), new Point3d(3, 4, 0), new Point3d(7, 5, 0),
                new Point3d(11, 2, 0), new Point3d(15, 3, 0), new Point3d(19, 8, 0)
            });
            var res = api.TryMakeUniformStandalone(uni, true, 0.1, true, false);
            using var uOut = res.Uniform;
            return (uOut == null, $"ReturnedNull={uOut == null}");
        });

        Check("UNI-02", "Standalone Deg-4 non-uniform keeps Deg 4 & G1 ends", () =>
        {
            using var nu4 = BuildNonUniformClampedDeg4();
            var res = api.TryMakeUniformStandalone(nu4, false, 0.0, true, false);
            using var uOut = res.Uniform;

            bool tansOk = uOut != null &&
                          RhinoMath.ToDegrees(Vector3d.VectorAngle(nu4.TangentAtStart, uOut.TangentAtStart)) < 0.05 &&
                          RhinoMath.ToDegrees(Vector3d.VectorAngle(nu4.TangentAtEnd, uOut.TangentAtEnd)) < 0.05;
            bool ok = uOut != null && uOut.Degree == 4 && IsSpanVectorUniform(uOut) && tansOk;
            return (ok, uOut != null ? $"Deg={uOut.Degree}, Uniform={IsSpanVectorUniform(uOut)}, Dev={res.Dev:F4}" : $"Null ({res.Log})");
        });

        Check("UNI-03", "Standalone double-knot D4 & Deg-5 G2 end curvature", () =>
        {
            using var d4 = BuildD4_NonUniformMultiSpan();
            var rD4 = api.TryMakeUniformStandalone(d4, true, 1.0, true, false);
            using var uD4 = rD4.Uniform;

            using var nu5 = BuildNonUniformClampedDeg5();
            Vector3d kS = nu5.CurvatureAt(nu5.Domain.T0);
            Vector3d kE = nu5.CurvatureAt(nu5.Domain.T1);
            var r5 = api.TryMakeUniformStandalone(nu5, false, 0.0, true, true);
            using var u5 = r5.Uniform;

            bool curvOk = u5 != null &&
                          RelativeVectorError(kS, u5.CurvatureAt(u5.Domain.T0)) <= 0.02 &&
                          RelativeVectorError(kE, u5.CurvatureAt(u5.Domain.T1)) <= 0.02;

            bool ok = uD4 != null && IsSpanVectorUniform(uD4) && rD4.Dev <= 1.0 &&
                      u5 != null && IsSpanVectorUniform(u5) && curvOk;
            return (ok, $"D4Uniform={uD4 != null}, Deg5CurvOk={curvOk}");
        });

        Check("UNI-04", "Closed periodic non-uniform cubic -> periodic uniform", () =>
        {
            using var perNu = BuildNonUniformPeriodicCubic();
            var res = api.TryMakeUniformStandalone(perNu, false, 0.0, false, false);
            using var uOut = res.Uniform;
            bool ok = uOut != null && !uOut.IsRational && uOut.IsClosed && uOut.IsPeriodic && IsSpanVectorUniform(uOut);
            return (ok, uOut != null ? $"Closed={uOut.IsClosed}, Periodic={uOut.IsPeriodic}, Dev={res.Dev:F4}" : $"Null ({res.Log})");
        });

        Check("UNI-05", "Rational uniform-knot NURBS converts to non-rational", () =>
        {
            using var ratUniform = new NurbsCurve(3, true, 4, 6);
            ratUniform.Knots.CreateUniformKnots(1.0);
            Point3d[] rPts =
            {
                new Point3d(0, 0, 0), new Point3d(3, 5, 0), new Point3d(7, 6, 0),
                new Point3d(11, 2, 0), new Point3d(15, 4, 0), new Point3d(19, 8, 0)
            };
            double[] wts = { 1.0, 1.35, 0.8, 1.25, 0.9, 1.0 };
            for (int i = 0; i < rPts.Length; i++) ratUniform.Points.SetPoint(i, rPts[i], wts[i]);

            var fixedRes = api.TryMakeUniformWithSpans(ratUniform, false, 0.0, true, true, false, 64);
            using var uFixed = fixedRes.Uniform;

            using var ratArc = new Arc(Plane.WorldXY, 10.0, 0.5 * Math.PI).ToNurbsCurve();
            var arcRes = api.TryMakeUniformWithSpans(ratArc, true, 1e-4, true, false, true, 32);
            using var uArc = arcRes.Uniform;

            bool ok = uFixed != null && !uFixed.IsRational && IsSpanVectorUniform(uFixed) &&
                      uArc != null && !uArc.IsRational && IsSpanVectorUniform(uArc) && arcRes.Dev <= 1e-4;
            return (ok, $"FixedNonRat={uFixed != null && !uFixed.IsRational} (Dev={fixedRes.Dev:F4}), ArcSpans={uArc?.SpanCount}");
        });

        Check("UNI-06", "Least-dev refit & exact 1:2:1 knot subdivision", () =>
        {
            using var nu4 = BuildNonUniformClampedDeg4();
            var lsRes = api.TryMakeUniformStandalone(nu4, false, 0.0, true, false);
            using var uLs = lsRes.Uniform;

            using var ratio121 = new NurbsCurve(3, false, 4, 6);
            double[] k121 = { 0, 0, 0, 1.0, 3.0, 4.0, 4.0, 4.0 };
            for (int i = 0; i < ratio121.Knots.Count; i++) ratio121.Knots[i] = k121[i];
            Point3d[] p121 =
            {
                new Point3d(0, 0, 0), new Point3d(2, 4, 0), new Point3d(6, 5, 0),
                new Point3d(10, 1, 0), new Point3d(14, 3, 0), new Point3d(18, 7, 0)
            };
            for (int i = 0; i < p121.Length; i++) ratio121.Points.SetPoint(i, p121[i]);

            var exactRes = api.TryMakeUniformWithSpans(ratio121, true, 1e-7, true, true, true, 16);
            using var uExact = exactRes.Uniform;

            bool ok = uLs != null && !uLs.IsRational && lsRes.Dev < 0.12 &&
                      uExact != null && !uExact.IsRational && uExact.SpanCount == 4 &&
                      IsSpanVectorUniform(uExact) && exactRes.Dev <= 1e-7;
            return (ok, $"Deg4Dev={lsRes.Dev:F4}, SubdivSpans={uExact?.SpanCount} (Dev={exactRes.Dev:E2})");
        });

        Check("UNI-07", "IncreaseSpansAsNeeded & MaxSpans cap enforcement", () =>
        {
            using var d4 = BuildD4_NonUniformMultiSpan();
            var noIncr = api.TryMakeUniformWithSpans(d4, true, 0.005, true, false, false, 64);
            using var uNoIncr = noIncr.Uniform;

            var withIncr = api.TryMakeUniformWithSpans(d4, true, 0.005, true, false, true, 64);
            using var uWithIncr = withIncr.Uniform;

            var cappedLow = api.TryMakeUniformWithSpans(d4, true, 1e-5, true, false, true, 6);
            using var uCapped = cappedLow.Uniform;

            bool ok = uNoIncr == null &&
                      uWithIncr != null && !uWithIncr.IsRational && uWithIncr.Degree == 3 &&
                      uWithIncr.SpanCount > 5 && uWithIncr.SpanCount <= 64 &&
                      IsSpanVectorUniform(uWithIncr) && withIncr.Dev <= 0.005 &&
                      uCapped == null;
            return (ok, $"NoIncrNull={uNoIncr == null}, IncrSpans={uWithIncr?.SpanCount} (Dev={withIncr.Dev:E3}), Cap6Null={uCapped == null}");
        });

        Check("UNI-08", "ConvertToNonrational=No skips uniform rat & subdivides 1:2:1 rat", () =>
        {
            using var ratUniform = new NurbsCurve(3, true, 4, 6);
            ratUniform.Knots.CreateUniformKnots(1.0);
            Point3d[] rPts =
            {
                new Point3d(0, 0, 0), new Point3d(3, 5, 0), new Point3d(7, 6, 0),
                new Point3d(11, 2, 0), new Point3d(15, 4, 0), new Point3d(19, 8, 0)
            };
            double[] wts = { 1.0, 1.35, 0.8, 1.25, 0.9, 1.0 };
            for (int i = 0; i < rPts.Length; i++) ratUniform.Points.SetPoint(i, rPts[i], wts[i]);

            var skipRes = api.TryMakeUniformFull(ratUniform, true, 0.01, true, false, false, 64, convertToNonrational: false);
            using var uSkip = skipRes.Uniform;

            using var rat121 = new NurbsCurve(3, true, 4, 6);
            double[] k121 = { 0, 0, 0, 1.0, 3.0, 4.0, 4.0, 4.0 };
            for (int i = 0; i < rat121.Knots.Count; i++) rat121.Knots[i] = k121[i];
            for (int i = 0; i < rPts.Length; i++) rat121.Points.SetPoint(i, rPts[i], wts[i]);

            var subRatRes = api.TryMakeUniformFull(rat121, true, 1e-7, true, true, true, 16, convertToNonrational: false);
            using var uSubRat = subRatRes.Uniform;

            bool ok = uSkip == null &&
                      uSubRat != null && uSubRat.IsRational && uSubRat.SpanCount == 4 &&
                      IsSpanVectorUniform(uSubRat) && subRatRes.Dev <= 1e-7;
            return (ok, $"UniformRatSkipped={uSkip == null}, SubdivRat={uSubRat?.IsRational} (Spans={uSubRat?.SpanCount}, Dev={subRatRes.Dev:E2})");
        });
    }

    // ==========================================================================
    // 4. CURVE MATCH MATH TESTS (ccMatchCrv CORE)
    // ==========================================================================
    private static void RunMatchTests(
        CadacombsApi api, Action<string, string, Func<(bool, string)>> Check)
    {
        Check("MAT-01", "MatchOne G1 Deg-2 Bezier -> Line elevates degree", () =>
        {
            using var lineRef = new LineCurve(new Point3d(0, 0, 0), new Point3d(10, 0, 0));
            using var deg2Mod = NurbsCurve.Create(false, 2, new[]
            {
                new Point3d(10.0, 0.25, 0), new Point3d(14.0, 1.2, 0), new Point3d(18.0, 5.0, 0)
            });
            Vector3d origEndTan = deg2Mod.TangentAtEnd;

            var res = api.MatchOneCurve(
                deg2Mod, lineRef, modT1: false, refT1: true,
                continuity: 1, preserveOtherEnd: 2,
                lineMode: 0, arcMode: 0, nurbsMode: 2, incrAsNeeded: 0,
                devTol: double.MaxValue, preventExtraInflections: true, preserveInternalContinuity: true);
            using var outCrv = res.Result;

            bool atG1 = outCrv != null && api.AreCurvesAtContinuity(outCrv, false, lineRef, true, 1);
            bool endPreserved = outCrv != null &&
                                RhinoMath.ToDegrees(Vector3d.VectorAngle(origEndTan, outCrv.TangentAtEnd)) < 0.05;
            return (atG1 && endPreserved, outCrv != null ? $"G1={atG1}, EndTanOk={endPreserved}" : $"Err={res.ErrorMsg}");
        });

        Check("MAT-02", "MatchOne G2 Deg-3 Bezier -> Arc (Incr=Deg, no scope)", () =>
        {
            using var arcRef = new ArcCurve(new Arc(new Point3d(0, 0, 0), new Point3d(5, 2.0, 0), new Point3d(10, 0, 0)));
            using var cubMod = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(10.0, 0.1, 0), new Point3d(13.0, -1.3, 0), new Point3d(17.0, -1.2, 0), new Point3d(21.0, 0.5, 0)
            });

            var res = api.MatchOneCurve(
                cubMod, arcRef, modT1: false, refT1: true,
                continuity: 2, preserveOtherEnd: 2,
                lineMode: 0, arcMode: 0, nurbsMode: 2, incrAsNeeded: 0,
                devTol: double.MaxValue, preventExtraInflections: false, preserveInternalContinuity: true);
            using var outCrv = res.Result;

            bool atG2 = outCrv != null && api.AreCurvesAtContinuity(outCrv, false, arcRef, true, 2);
            return (atG2, outCrv is NurbsCurve nc ? $"G2={atG2}, Deg={nc.Degree}, Spans={nc.SpanCount}" : $"Err={res.ErrorMsg}");
        });

        Check("MAT-03", "MatchOne G2 Deg-3 Bezier -> Arc (Incr=Span count)", () =>
        {
            using var arcRef = new ArcCurve(new Arc(new Point3d(0, 0, 0), new Point3d(5, 2.0, 0), new Point3d(10, 0, 0)));
            using var cubMod = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(10.0, 0.1, 0), new Point3d(13.0, -1.3, 0), new Point3d(17.0, -1.2, 0), new Point3d(21.0, 0.5, 0)
            });

            var res = api.MatchOneCurve(
                cubMod, arcRef, modT1: false, refT1: true,
                continuity: 2, preserveOtherEnd: 3,
                lineMode: 0, arcMode: 0, nurbsMode: 2, incrAsNeeded: 1,
                devTol: double.MaxValue, preventExtraInflections: false, preserveInternalContinuity: true);
            using var outCrv = res.Result;
            var nc = outCrv as NurbsCurve;

            bool atG2 = nc != null && api.AreCurvesAtContinuity(nc, false, arcRef, true, 2);
            bool usedSpans = nc != null && nc.Degree == 3 && nc.SpanCount > 1;
            return (atG2 && usedSpans, nc != null ? $"G2={atG2}, Deg={nc.Degree}, Spans={nc.SpanCount}" : $"Err={res.ErrorMsg}");
        });

        Check("MAT-04", "MatchBoth G2 between two Deg-4 Beziers", () =>
        {
            using var crvA = NurbsCurve.Create(false, 4, new[]
            {
                new Point3d(0, 0, 0), new Point3d(2.5, 2.2, 0), new Point3d(5.5, 3.6, 0),
                new Point3d(8.0, 4.0, 0), new Point3d(10.0, 3.9, 0)
            });
            using var crvB = NurbsCurve.Create(false, 4, new[]
            {
                new Point3d(10.05, 4.0, 0), new Point3d(12.2, 3.7, 0), new Point3d(15.0, 2.8, 0),
                new Point3d(17.8, 1.3, 0), new Point3d(20.0, 0.0, 0)
            });

            var res = api.MatchBothCurves(
                crvA, crvB, modT1A: true, modT1B: false,
                continuity: 2, preserveOtherEnd: 2,
                lineMode: 0, arcMode: 0, nurbsMode: 2, incrAsNeeded: 0,
                devTol: double.MaxValue, preventExtraInflections: true, preserveInternalContinuity: true);
            using var outA = res.ResultA;
            using var outB = res.ResultB;

            bool atG2 = outA != null && outB != null && api.AreCurvesAtContinuity(outA, true, outB, false, 2);
            return (atG2, atG2 ? "Mutual G2 achieved" : $"Err={res.ErrorMsg}");
        });

        Check("MAT-05", "MatchOne preserves internal C2 knots on multi-span", () =>
        {
            using var lineRef = new LineCurve(new Point3d(0, 0, 0), new Point3d(8, 0, 0));
            using var multiMod = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(8.0, 0.15, 0), new Point3d(11.0, 0.4, 0), new Point3d(14.5, 2.0, 0),
                new Point3d(18.0, 5.0, 0), new Point3d(21.5, 7.5, 0), new Point3d(25.0, 9.0, 0)
            });

            var res = api.MatchOneCurve(
                multiMod, lineRef, modT1: false, refT1: true,
                continuity: 2, preserveOtherEnd: 2,
                lineMode: 0, arcMode: 0, nurbsMode: 2, incrAsNeeded: 0,
                devTol: double.MaxValue, preventExtraInflections: false, preserveInternalContinuity: true);
            using var outCrv = res.Result;
            var nc = outCrv as NurbsCurve;

            bool atG2 = nc != null && api.AreCurvesAtContinuity(nc, false, lineRef, true, 2);
            bool knotsG2 = nc != null && AllInteriorKnotsAreG2(nc);
            return (atG2 && knotsG2, nc != null ? $"EndG2={atG2}, InteriorG2={knotsG2}" : $"Err={res.ErrorMsg}");
        });
    }

    // ==========================================================================
    // 5. COMPOUND COMMAND GUARD RAILS (ccSmoothPolycrvJoints & ccSimplifyCrv)
    // ==========================================================================
    private static void RunCompoundGuardTests(
        CadacombsApi api, double docTol, Action<string, string, Func<(bool, string)>> Check)
    {
        var bez235 = new List<int> { 2, 3, 5 };
        var uni35 = new List<int> { 3, 5 };

        Check("CMP-01", "SmoothJoints A1 Line-Arc-Line refillets to exact G1", () =>
        {
            using var a1 = BuildA1_LineArcLine90();
            using var solved = api.SmoothPolyCurve(a1, continuityMode: 1, minKinkAngle: 5.0, limitCrvDev: false, devTol: 1.0);
            var pc = solved as PolyCurve;
            bool typesOk = pc != null && pc.SegmentCount == 3 &&
                           pc.SegmentCurve(0) is LineCurve &&
                           pc.SegmentCurve(1) is ArcCurve &&
                           pc.SegmentCurve(2) is LineCurve;
            bool g1Ok = typesOk &&
                        api.AreCurvesAtContinuity(pc.SegmentCurve(0), true, pc.SegmentCurve(1), false, 1) &&
                        api.AreCurvesAtContinuity(pc.SegmentCurve(1), true, pc.SegmentCurve(2), false, 1);
            return (typesOk && g1Ok, pc != null ? $"Segs={pc.SegmentCount}, G1={g1Ok}" : "Null");
        });

        Check("CMP-02", "SmoothJoints B1 Line-Deg5Bez-Line reaches true G2", () =>
        {
            using var b1 = BuildB1_LineBezierLineG2();
            using var solved = api.SmoothPolyCurve(b1, continuityMode: 1, minKinkAngle: 5.0, limitCrvDev: false, devTol: 1.0);
            var pc = solved as PolyCurve;
            bool g2Ok = pc != null && pc.SegmentCount == 3 &&
                        pc.SegmentCurve(0) is LineCurve &&
                        pc.SegmentCurve(2) is LineCurve &&
                        api.AreCurvesAtContinuity(pc.SegmentCurve(0), true, pc.SegmentCurve(1), false, 2) &&
                        api.AreCurvesAtContinuity(pc.SegmentCurve(1), true, pc.SegmentCurve(2), false, 2);
            return (g2Ok, $"G2BothEnds={g2Ok}");
        });

        Check("CMP-03", "SimplifyCrv C3 MergePolylines Off explodes polylines", () =>
        {
            using var c3 = BuildC3_ChildPolylineAndNurbs();
            var offRes = api.SimplifyPipeline(
                c3, 0.2, 5.0, 1e-5, 0.1, 1.0,
                true, true, true, 1, true, bez235, true, uni35,
                2, doPolylineOutput: false, priorityMode: 1);
            using var crvOff = offRes.ResultCurve;

            var onRes = api.SimplifyPipeline(
                c3, 0.2, 5.0, 1e-5, 0.1, 1.0,
                true, true, true, 1, true, bez235, true, uni35,
                2, doPolylineOutput: true, priorityMode: 1);
            using var crvOn = onRes.ResultCurve;

            bool noPlWhenOff = crvOff != null && !ContainsPolyline(crvOff);
            bool hasPlWhenOn = crvOn != null && ContainsPolyline(crvOn);
            return (noPlWhenOff && hasPlWhenOn, $"OffHasPl={!noPlWhenOff}, OnHasPl={hasPlWhenOn}");
        });

        Check("CMP-04", "SimplifyCrv C4 Priority Simpler vs JointContinuity", () =>
        {
            using var c4 = BuildC4_DevSandboxMixed();
            var simpler = api.SimplifyPipeline(
                c4, 0.1, 5.0, 1e-5, 0.1, 1.0,
                true, true, true, 0, true, bez235, true, uni35,
                2, doPolylineOutput: true, priorityMode: 0);
            using var crvSimp = simpler.ResultCurve;

            var jointPrio = api.SimplifyPipeline(
                c4, 0.1, 5.0, 1e-5, 0.1, 1.0,
                true, true, true, 0, true, bez235, true, uni35,
                2, doPolylineOutput: true, priorityMode: 1);
            using var crvJoint = jointPrio.ResultCurve;

            int arcsSimpler = CountSegmentType<ArcCurve>(crvSimp);
            int g1Simpler = CountG1PlusPolyJoints(api, crvSimp as PolyCurve);
            int g1Joint = CountG1PlusPolyJoints(api, crvJoint as PolyCurve);

            bool ok = arcsSimpler >= 1 && g1Joint > g1Simpler;
            return (ok, $"Simpler(Arcs={arcsSimpler}, G1+={g1Simpler}) vs JointPrio(G1+={g1Joint})");
        });

        Check("CMP-05", "SimplifyCrv D3 merges collinear linear NURBS in Mode 1", () =>
        {
            using var d3 = BuildD3_ContiguousLinesArcSpline(docTol);
            var res = api.SimplifyPipeline(
                d3, 0.1, 45.0, 1e-5, 0.1, 1.0,
                true, true, true, 1, true, bez235, true, uni35,
                2, doPolylineOutput: false, priorityMode: 1);
            using var outCrv = res.ResultCurve;
            var pc = outCrv as PolyCurve;

            int lineCnt = CountSegmentType<LineCurve>(pc);
            int arcCnt = CountSegmentType<ArcCurve>(pc);
            bool ok = pc != null && pc.SegmentCount == 4 && lineCnt == 2 && arcCnt == 1;
            return (ok, pc != null ? $"Segs={pc.SegmentCount}, Lines={lineCnt}, Arcs={arcCnt}" : "Null");
        });

        Check("CMP-06", "SimplifyCrv global MinKink stops interior NURBS merge", () =>
        {
            using var kinkedSingleNurbs = BuildSingleNurbsWithSharpKink35();
            var res = api.SimplifyPipeline(
                kinkedSingleNurbs, 5.0, 5.0, 1e-5, 0.1, 0.5,
                true, true, true, 1, true, bez235, true, uni35,
                1, doPolylineOutput: false, priorityMode: 0);
            using var outCrv = res.ResultCurve;

            bool preservedCorner = outCrv is PolyCurve pc && pc.SegmentCount == 2 && HasSharpPolyJoint(pc, 20.0);
            return (preservedCorner, outCrv is PolyCurve p ? $"Segs={p.SegmentCount}, SharpCornerPreserved={preservedCorner}" : "MergedAcrossKink");
        });

        Check("CMP-07", "ProcessArcs=Yes does not collapse arcs in micro-sliver", () =>
        {
            Type lineOpt = api.LineOptionsType;
            object GetLineOpt(string prop) => lineOpt.GetProperty(prop, BindingFlags.Public | BindingFlags.Static).GetValue(null);
            void SetLineOpt(string prop, object val) => lineOpt.GetProperty(prop, BindingFlags.Public | BindingFlags.Static).SetValue(null, val);

            object origProcessArcs = GetLineOpt("ProcessArcs");
            object origTolByRatio = GetLineOpt("TolByRatio");

            try
            {
                SetLineOpt("ProcessArcs", true);
                SetLineOpt("TolByRatio", true);

                // Shallow circular arc (chord = 10, sagitta = 0.0625 < distTol = 0.1, R ~ 200.03)
                Arc shallowArcGeom = new Arc(new Point3d(0, 0, 0), new Point3d(5, 0.0625, 0), new Point3d(10, 0, 0));
                using var shallowArc = new ArcCurve(shallowArcGeom);

                // Standalone GetLineCurve honors ProcessArcs=Yes when overrideProcessArcs is null,
                // and rejects the arc when overrideProcessArcs is false.
                var allowArc = api.GetLineCurve(shallowArc, docTol, overrideDevTol: 0.1, overrideMinLen: 0.0, overrideTolByRatio: false, overrideProcessArcs: null);
                bool standaloneConverted = allowArc.Line != null;
                allowArc.Line?.Dispose();

                var blockArc = api.GetLineCurve(shallowArc, docTol, overrideDevTol: 0.1, overrideMinLen: 0.0, overrideTolByRatio: false, overrideProcessArcs: false);
                bool overrideBlocked = blockArc.Line == null;
                blockArc.Line?.Dispose();

                // Split shallow arc into main arc (~9.6) + micro-arc sliver (~0.4 < minSegLen = 1.0)
                double tSplit = shallowArc.Domain.ParameterAt(0.96);
                Curve s0 = shallowArc.Trim(shallowArc.Domain.T0, tSplit);
                Curve s1 = shallowArc.Trim(tSplit, shallowArc.Domain.T1);
                using var shallowPoly = MakePolyCurve(s0, s1);

                Curve absorbed = api.AbsorbMicroSegments(
                    shallowPoly, shallowPoly,
                    minSegLen: 1.0, distTol: 0.1, lineTol: 1e-4,
                    minKinkAngleDeg: 5.0, bezierDegrees: bez235,
                    convertToNonrational: true, docAbsTol: docTol);

                try
                {
                    bool stayedArc = absorbed is ArcCurve outArc && Math.Abs(outArc.Radius - shallowArcGeom.Radius) < 0.05;
                    bool ok = standaloneConverted && overrideBlocked && stayedArc;
                    return (ok, $"StandaloneLine={standaloneConverted}, OverrideBlocked={overrideBlocked}, AbsorbedType={absorbed?.GetType().Name ?? "Null"}");
                }
                finally
                {
                    if (absorbed != null && !ReferenceEquals(absorbed, shallowPoly))
                        absorbed.Dispose();
                }
            }
            finally
            {
                SetLineOpt("ProcessArcs", origProcessArcs);
                SetLineOpt("TolByRatio", origTolByRatio);
            }
        });
    }

    // ==========================================================================
    // 2. LINE CONVERSION TESTS (ccConvertCrvToLine CORE)
    // ==========================================================================
    private static void RunLineTests(
        RhinoDoc doc, CadacombsApi api, double docTol, Action<string, string, Func<(bool, string)>> Check)
    {
        Type opt = api.LineOptionsType;
        object GetOpt(string prop) => opt.GetProperty(prop, BindingFlags.Public | BindingFlags.Static).GetValue(null);
        void SetOpt(string prop, object val) => opt.GetProperty(prop, BindingFlags.Public | BindingFlags.Static).SetValue(null, val);

        object origByRatio = GetOpt("TolByRatio");
        object origRatio = GetOpt("TolRatio");
        object origDevTol = GetOpt("DevTol");
        object origMinLen = GetOpt("MinNewCrvLen");
        object origProcessArcs = GetOpt("ProcessArcs");

        try
        {
            SetOpt("TolByRatio", false);
            SetOpt("TolRatio", 100.0);
            SetOpt("DevTol", 0.01);
            SetOpt("MinNewCrvLen", 0.1);
            SetOpt("ProcessArcs", false);

            Check("LIN-01", "Near-linear NURBS respects DevTol pass/fail", () =>
            {
                // Max deviation from chord (0..12) at u=0.5 is 0.75 * 0.004 = 0.003
                using var nearLin = NurbsCurve.Create(false, 3, new[]
                {
                    new Point3d(0, 0, 0), new Point3d(4, 0.004, 0),
                    new Point3d(8, 0.004, 0), new Point3d(12, 0, 0)
                });

                SetOpt("DevTol", 0.001);
                var tight = api.GetLineCurve(nearLin, docTol);
                tight.Line?.Dispose();

                SetOpt("DevTol", 0.01);
                var loose = api.GetLineCurve(nearLin, docTol);
                using var ln = loose.Line;

                bool ok = tight.Line == null && ln != null &&
                          Math.Abs(ln.GetLength() - 12.0) < 1e-6 &&
                          loose.Dev <= 0.01 && Math.Abs(loose.Dev - 0.003) < 5e-4;
                return (ok, $"TightNull={tight.Line == null}, LooseDev={loose.Dev:E3}");
            });

            Check("LIN-02", "TolByRatio=Yes ratio pass/fail", () =>
            {
                // Length = 12.0, Dev = 0.003 => ratio = 4000
                using var nearLin = NurbsCurve.Create(false, 3, new[]
                {
                    new Point3d(0, 0, 0), new Point3d(4, 0.004, 0),
                    new Point3d(8, 0.004, 0), new Point3d(12, 0, 0)
                });

                SetOpt("TolByRatio", true);
                SetOpt("TolRatio", 10000.0);
                var strictRes = api.GetLineCurve(nearLin, docTol);
                strictRes.Line?.Dispose();

                SetOpt("TolRatio", 1000.0);
                var passRes = api.GetLineCurve(nearLin, docTol);
                using var ln = passRes.Line;

                SetOpt("TolByRatio", false);
                bool ok = strictRes.Line == null && ln != null;
                return (ok, $"StrictNull={strictRes.Line == null}, PassRatio={ln != null}");
            });

            Check("LIN-03", "Rejects existing LineCurve, closed curve, and short curve", () =>
            {
                SetOpt("TolByRatio", false);
                SetOpt("DevTol", 0.05);
                SetOpt("MinNewCrvLen", 2.0);

                using var existingLine = new LineCurve(Point3d.Origin, new Point3d(10, 0, 0));
                var rExist = api.GetLineCurve(existingLine, docTol);
                rExist.Line?.Dispose();

                using var closedCir = new Circle(Plane.WorldXY, 5.0).ToNurbsCurve();
                var rClosed = api.GetLineCurve(closedCir, docTol);
                rClosed.Line?.Dispose();

                using var shortCrv = NurbsCurve.Create(false, 3, new[]
                {
                    new Point3d(0, 0, 0), new Point3d(0.2, 0.0005, 0),
                    new Point3d(0.3, 0.0005, 0), new Point3d(0.5, 0, 0)
                });
                var rShort = api.GetLineCurve(shortCrv, docTol);
                rShort.Line?.Dispose();

                var rShortOverride = api.GetLineCurve(shortCrv, docTol, overrideMinLen: 0.1);
                using var lnShort = rShortOverride.Line;

                bool ok = rExist.Line == null && rClosed.Line == null && rShort.Line == null && lnShort != null;
                return (ok, $"ExistNull={rExist.Line == null}, ClosedNull={rClosed.Line == null}, ShortNull={rShort.Line == null}");
            });

            Check("LIN-04", "Direct IsPolyCurveSingleArc guard on co-circular PolyCurve", () =>
            {
                // Directly invokes ConvertToLineLogic.GetLineCurve on a 2-segment co-circular PolyCurve
                Arc shallowArcGeom = new Arc(new Point3d(0, 0, 0), new Point3d(5, 0.0625, 0), new Point3d(10, 0, 0));
                using var shallowArc = new ArcCurve(shallowArcGeom);
                double tSplit = shallowArc.Domain.ParameterAt(0.5);
                Curve s0 = shallowArc.Trim(shallowArc.Domain.T0, tSplit);
                Curve s1 = shallowArc.Trim(tSplit, shallowArc.Domain.T1);
                using var arcPoly = MakePolyCurve(s0, s1);

                var blocked = api.GetLineCurve(arcPoly, docTol, overrideDevTol: 0.1, overrideMinLen: 0.0, overrideTolByRatio: false, overrideProcessArcs: false);
                blocked.Line?.Dispose();

                var allowed = api.GetLineCurve(arcPoly, docTol, overrideDevTol: 0.1, overrideMinLen: 0.0, overrideTolByRatio: false, overrideProcessArcs: true);
                using var lnAllowed = allowed.Line;

                // Ensure a non-arc bent linear PolyCurve still converts when overrideProcessArcs=false
                using var bentLinePoly = MakePolyCurve(
                    new LineCurve(new Point3d(0, 0, 0), new Point3d(5, 0.002, 0)),
                    new LineCurve(new Point3d(5, 0.002, 0), new Point3d(10, 0, 0)));
                var linearPolyRes = api.GetLineCurve(bentLinePoly, docTol, overrideDevTol: 0.01, overrideMinLen: 0.0, overrideTolByRatio: false, overrideProcessArcs: false);
                using var lnBent = linearPolyRes.Line;

                bool ok = blocked.Line == null && lnAllowed != null && lnBent != null;
                return (ok, $"ArcPolyBlocked={blocked.Line == null}, ArcPolyAllowed={lnAllowed != null}, LinearPolyOk={lnBent != null}");
            });

            Check("LIN-05", "ConvertToLineOptions.SyncForDocument unit scaling", () =>
            {
                FieldInfo fiUnits = opt.GetField("_lastUnitSystem", BindingFlags.NonPublic | BindingFlags.Static);
                FieldInfo fiMpu = opt.GetField("_lastMetersPerUnit", BindingFlags.NonPublic | BindingFlags.Static);
                FieldInfo fiDev = opt.GetField("_devTol", BindingFlags.NonPublic | BindingFlags.Static);
                FieldInfo fiMinL = opt.GetField("_minNewCrvLen", BindingFlags.NonPublic | BindingFlags.Static);
                MethodInfo miSync = opt.GetMethod("SyncForDocument", BindingFlags.Public | BindingFlags.Static);

                object savedUnits = fiUnits.GetValue(null);
                object savedMpu = fiMpu.GetValue(null);
                object savedDev = fiDev.GetValue(null);
                object savedMinL = fiMinL.GetValue(null);

                try
                {
                    UnitSystem curUnits = doc.ModelUnitSystem;
                    UnitSystem simPrev = curUnits == UnitSystem.Meters ? UnitSystem.Millimeters : UnitSystem.Meters;
                    double expectedScale = RhinoMath.UnitScale(simPrev, curUnits);

                    SetOpt("DevTol", 0.5);
                    SetOpt("MinNewCrvLen", 2.0);
                    fiUnits.SetValue(null, simPrev);
                    fiMpu.SetValue(null, RhinoMath.UnitScale(simPrev, UnitSystem.Meters));

                    miSync.Invoke(null, new object[] { doc });

                    double sDev = (double)GetOpt("DevTol");
                    double sMinL = (double)GetOpt("MinNewCrvLen");

                    if (curUnits == UnitSystem.None || curUnits == UnitSystem.Unset)
                        return (true, "Skipped scaling assertion on unitless doc");

                    double tol = 1e-9 * Math.Max(1.0, expectedScale);
                    bool ok = Math.Abs(sDev - 0.5 * expectedScale) <= tol &&
                              Math.Abs(sMinL - 2.0 * expectedScale) <= tol;
                    return (ok, $"Scale={expectedScale:G}, Dev={sDev:G}, MinLen={sMinL:G}");
                }
                finally
                {
                    fiDev.SetValue(null, savedDev);
                    fiMinL.SetValue(null, savedMinL);
                    fiUnits.SetValue(null, savedUnits);
                    fiMpu.SetValue(null, savedMpu);
                }
            });
        }
        finally
        {
            SetOpt("TolByRatio", origByRatio);
            SetOpt("TolRatio", origRatio);
            SetOpt("DevTol", origDevTol);
            SetOpt("MinNewCrvLen", origMinLen);
            SetOpt("ProcessArcs", origProcessArcs);
        }
    }

    // ==========================================================================
    // 5. KNOT REMOVAL TESTS (ccRemoveCrvKnots / KnotRemovalUtils)
    // ==========================================================================
    private static void RunKnotRemovalTests(
        CadacombsApi api, Action<string, string, Func<(bool, string)>> Check)
    {
        Check("KRU-01", "Partial multi-span removal drops redundant knots", () =>
        {
            using var sWave = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(0, 0, 0), new Point3d(3, 6, 0), new Point3d(7, -5, 0),
                new Point3d(11, 5, 0), new Point3d(15, -4, 0), new Point3d(18, 0, 0)
            });
            Interval dom = sWave.Domain;
            sWave.Knots.InsertKnot(dom.ParameterAt(0.20));
            sWave.Knots.InsertKnot(dom.ParameterAt(0.55));
            sWave.Knots.InsertKnot(dom.ParameterAt(0.85));
            int origKnots = sWave.Knots.Count;

            var res = api.OptimizeKnots(sWave, 1e-5, "Tangency");
            NurbsCurve optCrv = res.Optimized;
            try
            {
                bool ok = optCrv != null && !ReferenceEquals(optCrv, sWave) &&
                          optCrv.Knots.Count <= origKnots - 3 &&
                          optCrv.SpanCount >= 2 &&
                          res.MaxDev <= 1e-5;
                return (ok, $"Knots={origKnots}->{optCrv?.Knots.Count}, Spans={optCrv?.SpanCount}, Dev={res.MaxDev:E2}");
            }
            finally
            {
                if (optCrv != null && !ReferenceEquals(optCrv, sWave)) optCrv.Dispose();
            }
        });

        Check("KRU-02", "Full-multiplicity skewed 1:15 knot collapses to 1 span", () =>
        {
            using var baseCub = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(0, 0, 0), new Point3d(3, 5, 0), new Point3d(9, 4, 0), new Point3d(12, 0, 0)
            });
            Curve[] halves = baseCub.Split(baseCub.Domain.ParameterAt(0.35));
            using var s0 = halves[0].ToNurbsCurve();
            using var s1 = halves[1].ToNurbsCurve();
            halves[0].Dispose();
            halves[1].Dispose();
            s0.Domain = new Interval(0.0, 1.0);
            s1.Domain = new Interval(1.0, 16.0);

            Curve[] joined = Curve.JoinCurves(new Curve[] { s0, s1 }, 1e-6, true);
            using var skewed = joined[0].ToNurbsCurve();
            foreach (var jc in joined) jc.Dispose();

            var res = api.OptimizeKnots(skewed, 1e-5, "Tangency");
            NurbsCurve optCrv = res.Optimized;
            try
            {
                bool ok = optCrv != null && !ReferenceEquals(optCrv, skewed) &&
                          optCrv.SpanCount == 1 && optCrv.Degree == 3 && res.MaxDev <= 1e-5;
                return (ok, $"Spans={skewed.SpanCount}->{optCrv?.SpanCount}, Dev={res.MaxDev:E2}");
            }
            finally
            {
                if (optCrv != null && !ReferenceEquals(optCrv, skewed)) optCrv.Dispose();
            }
        });

        Check("KRU-03", "Rational skewed multi-span knot removal (wRatio domain)", () =>
        {
            using var ratCub = new NurbsCurve(3, true, 4, 4);
            ratCub.Knots.CreateUniformKnots(1.0);
            ratCub.Points.SetPoint(0, new Point3d(0, 0, 0), 1.0);
            ratCub.Points.SetPoint(1, new Point3d(3, 5, 0), 1.8);
            ratCub.Points.SetPoint(2, new Point3d(9, 4, 0), 0.65);
            ratCub.Points.SetPoint(3, new Point3d(12, 0, 0), 1.0);

            Curve[] halves = ratCub.Split(ratCub.Domain.ParameterAt(0.40));
            using var s0 = halves[0].ToNurbsCurve();
            using var s1 = halves[1].ToNurbsCurve();
            halves[0].Dispose();
            halves[1].Dispose();
            s0.Domain = new Interval(0.0, 1.0);
            s1.Domain = new Interval(1.0, 13.0);

            Curve[] joined = Curve.JoinCurves(new Curve[] { s0, s1 }, 1e-6, true);
            using var ratSkewed = joined[0].ToNurbsCurve();
            foreach (var jc in joined) jc.Dispose();

            var res = api.OptimizeKnots(ratSkewed, 1e-5, "Tangency");
            NurbsCurve optCrv = res.Optimized;
            try
            {
                bool ok = optCrv != null && !ReferenceEquals(optCrv, ratSkewed) &&
                          optCrv.IsValid && optCrv.SpanCount == 1 && res.MaxDev <= 1e-5;
                return (ok, $"RatSpans={ratSkewed.SpanCount}->{optCrv?.SpanCount}, Dev={res.MaxDev:E2}");
            }
            finally
            {
                if (optCrv != null && !ReferenceEquals(optCrv, ratSkewed)) optCrv.Dispose();
            }
        });

        Check("KRU-04", "PreserveEndType.Curvature guards <6 CV & >=6 CV curves", () =>
        {
            // Part A: <6 CV exact redundant knot removal -> must succeed and preserve curvature
            using var exactTwoSpan = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(0, 0, 0), new Point3d(3, 5, 0), new Point3d(8, 4, 0), new Point3d(12, 0, 0)
            });
            exactTwoSpan.Knots.InsertKnot(exactTwoSpan.Domain.Mid);

            var rExact = api.OptimizeKnots(exactTwoSpan, 1e-5, "Curvature");
            NurbsCurve outExact = rExact.Optimized;
            bool partAOk;
            try
            {
                partAOk = outExact != null && !ReferenceEquals(outExact, exactTwoSpan) &&
                          outExact.SpanCount == 1 && rExact.MaxDev <= 1e-5 &&
                          RelativeVectorError(exactTwoSpan.CurvatureAt(exactTwoSpan.Domain.T0), outExact.CurvatureAt(outExact.Domain.T0)) <= 0.01 &&
                          RelativeVectorError(exactTwoSpan.CurvatureAt(exactTwoSpan.Domain.T1), outExact.CurvatureAt(outExact.Domain.T1)) <= 0.01;
            }
            finally
            {
                if (outExact != null && !ReferenceEquals(outExact, exactTwoSpan)) outExact.Dispose();
            }

            // Part B: <6 CV non-redundant knot -> Patch_55 must reject curvature-degrading collapse even at devTol=5.0
            using var pertTwoSpan = (NurbsCurve)exactTwoSpan.DuplicateCurve();
            pertTwoSpan.Points.SetPoint(2, pertTwoSpan.Points[2].Location + new Vector3d(0, 1.5, 0));

            var rPert = api.OptimizeKnots(pertTwoSpan, 5.0, "Curvature");
            NurbsCurve outPert = rPert.Optimized;
            bool partBOk;
            try
            {
                partBOk = ReferenceEquals(outPert, pertTwoSpan) ||
                          (outPert != null &&
                           RelativeVectorError(pertTwoSpan.CurvatureAt(pertTwoSpan.Domain.T0), outPert.CurvatureAt(outPert.Domain.T0)) <= 0.01 &&
                           RelativeVectorError(pertTwoSpan.CurvatureAt(pertTwoSpan.Domain.T1), outPert.CurvatureAt(outPert.Domain.T1)) <= 0.01);
            }
            finally
            {
                if (outPert != null && !ReferenceEquals(outPert, pertTwoSpan)) outPert.Dispose();
            }

            // Part C: >=6 CV multi-span curve preserves end curvature
            using var multi7 = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(0, 0, 0), new Point3d(3, 4, 0), new Point3d(6, 5, 0),
                new Point3d(10, 3, 0), new Point3d(14, 5, 0), new Point3d(18, 0, 0)
            });
            multi7.Knots.InsertKnot(multi7.Domain.Mid);
            multi7.Points.SetPoint(3, multi7.Points[3].Location + new Vector3d(0, 0.05, 0));

            var rMulti = api.OptimizeKnots(multi7, 0.25, "Curvature");
            NurbsCurve outMulti = rMulti.Optimized;
            bool partCOk;
            string partCDiag;
            try
            {
                bool sameRef = ReferenceEquals(outMulti, multi7);
                double errT0 = outMulti != null
                    ? RelativeVectorError(multi7.CurvatureAt(multi7.Domain.T0), outMulti.CurvatureAt(outMulti.Domain.T0))
                    : double.NaN;
                double errT1 = outMulti != null
                    ? RelativeVectorError(multi7.CurvatureAt(multi7.Domain.T1), outMulti.CurvatureAt(outMulti.Domain.T1))
                    : double.NaN;
                partCOk = outMulti != null && !sameRef &&
                          outMulti.Knots.Count < multi7.Knots.Count && rMulti.MaxDev <= 0.25 &&
                          errT0 <= 0.02 && errT1 <= 0.02;
                partCDiag = $"SameRef={sameRef}, Knots={multi7.Knots.Count}->{outMulti?.Knots.Count}, CVs={outMulti?.Points.Count}, Dev={rMulti.MaxDev:E2}, ErrT0={errT0:E2}, ErrT1={errT1:E2}";
            }
            finally
            {
                if (outMulti != null && !ReferenceEquals(outMulti, multi7)) outMulti.Dispose();
            }

            return (partAOk && partBOk && partCOk, $"Exact<6={partAOk}, RejectDegrade<6={partBOk}, Multi>=6={partCOk} ({partCDiag})");
        });

        Check("KRU-05", "Periodic closed cubic removes knots while staying closed", () =>
        {
            var pts = new Point3d[8];
            for (int i = 0; i < 8; i++)
            {
                double a = i * (2.0 * Math.PI / 8.0);
                pts[i] = new Point3d(10.0 * Math.Cos(a), 10.0 * Math.Sin(a), 0.0);
            }
            using var periodicCrv = NurbsCurve.Create(true, 3, pts);
            int origKnots = periodicCrv.Knots.Count;

            var res = api.OptimizeKnots(periodicCrv, 0.5, "Tangency");
            NurbsCurve optCrv = res.Optimized;
            try
            {
                bool ok = optCrv != null && !ReferenceEquals(optCrv, periodicCrv) &&
                          optCrv.IsValid && optCrv.IsClosed &&
                          optCrv.Knots.Count < origKnots && res.MaxDev <= 0.5;
                return (ok, $"Knots={origKnots}->{optCrv?.Knots.Count}, Closed={optCrv?.IsClosed}, Dev={res.MaxDev:F4}");
            }
            finally
            {
                if (optCrv != null && !ReferenceEquals(optCrv, periodicCrv)) optCrv.Dispose();
            }
        });
    }

    // ==========================================================================
    // 6. CURVE CONNECT TESTS (ccConnectCrv EDGE CASES)
    // ==========================================================================
    private static void RunConnectTests(
        CadacombsApi api, Action<string, string, Func<(bool, string)>> Check)
    {
        Check("CON-01", "Arc-Line, Arc-Arc connections & 1.96*pi arc sweep cap", () =>
        {
            // 1a. Arc (R=10, 0..40 deg) + Line at y=8 (-4..2) -> meet at (6, 8, 0)
            using var arc1 = new ArcCurve(new Arc(
                new Point3d(10, 0, 0),
                new Point3d(10 * Math.Cos(RhinoMath.ToRadians(20)), 10 * Math.Sin(RhinoMath.ToRadians(20)), 0),
                new Point3d(10 * Math.Cos(RhinoMath.ToRadians(40)), 10 * Math.Sin(RhinoMath.ToRadians(40)), 0)));
            using var line1 = new LineCurve(new Point3d(-4, 8, 0), new Point3d(2, 8, 0));

            bool okAL = api.TryConnectCurveEndsWithFallback(
                arc1, true, line1, true, 1e-4, double.MaxValue,
                arc1.PointAt(arc1.Domain.ParameterAt(0.8)), line1.PointAt(line1.Domain.ParameterAt(0.8)),
                false, out Curve outArc1, out Curve outLine1, out double gapAL, out _);
            bool alValid;
            using (outArc1) using (outLine1)
            {
                alValid = okAL && outArc1 is ArcCurve && outLine1 is LineCurve && gapAL <= 1e-6 &&
                          outArc1.PointAtEnd.DistanceTo(new Point3d(6, 8, 0)) <= 1e-5 &&
                          outLine1.PointAtEnd.DistanceTo(new Point3d(6, 8, 0)) <= 1e-5;
            }

            // 1b. Arc (center 0,0 R=10, 0..35 deg) + Arc (center 12,0 R=10, 180..145 deg) -> meet at (6, 8, 0)
            using var arcA = new ArcCurve(new Arc(
                new Point3d(10, 0, 0),
                new Point3d(10 * Math.Cos(RhinoMath.ToRadians(17.5)), 10 * Math.Sin(RhinoMath.ToRadians(17.5)), 0),
                new Point3d(10 * Math.Cos(RhinoMath.ToRadians(35)), 10 * Math.Sin(RhinoMath.ToRadians(35)), 0)));
            using var arcB = new ArcCurve(new Arc(
                new Point3d(2, 0, 0),
                new Point3d(12 + 10 * Math.Cos(RhinoMath.ToRadians(162.5)), 10 * Math.Sin(RhinoMath.ToRadians(162.5)), 0),
                new Point3d(12 + 10 * Math.Cos(RhinoMath.ToRadians(145)), 10 * Math.Sin(RhinoMath.ToRadians(145)), 0)));

            bool okAA = api.TryConnectCurveEndsWithFallback(
                arcA, true, arcB, true, 1e-4, double.MaxValue,
                arcA.PointAt(arcA.Domain.ParameterAt(0.8)), arcB.PointAt(arcB.Domain.ParameterAt(0.8)),
                false, out Curve outAA, out Curve outAB, out double gapAA, out _);
            bool aaValid;
            using (outAA) using (outAB)
            {
                aaValid = okAA && outAA is ArcCurve && outAB is ArcCurve && gapAA <= 1e-6 &&
                          outAA.PointAtEnd.DistanceTo(new Point3d(6, 8, 0)) <= 1e-5 &&
                          outAB.PointAtEnd.DistanceTo(new Point3d(6, 8, 0)) <= 1e-5;
            }

            // 1c. Nearly full 355-deg arc (> 1.96*pi cap) + distant line -> fails safely without wrapping >= 2*pi
            using var fullArc = new ArcCurve(new Arc(Plane.WorldXY, 5.0, RhinoMath.ToRadians(355.0)));
            using var farLine = new LineCurve(new Point3d(25, 0, 0), new Point3d(35, 0, 0));
            bool okCap = api.TryConnectCurveEndsWithFallback(
                fullArc, true, farLine, false, 1e-4, double.MaxValue,
                null, null, false, out Curve outCapA, out Curve outCapB, out _, out _);
            outCapA?.Dispose();
            outCapB?.Dispose();

            bool ok = alValid && aaValid && !okCap;
            return (ok, $"ArcLine={alValid}, ArcArc={aaValid}, CapSafe={!okCap}");
        });

        Check("CON-02", "NURBS-NURBS smooth extension preserves NurbsCurve type", () =>
        {
            using var ncA = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(0, 0, 0), new Point3d(2.5, 1.5, 0), new Point3d(5.5, 3.2, 0), new Point3d(8.0, 4.5, 0)
            });
            using var ncB = NurbsCurve.Create(false, 3, new[]
            {
                new Point3d(20, 0, 0), new Point3d(17.5, 1.5, 0), new Point3d(14.5, 3.2, 0), new Point3d(12.0, 4.5, 0)
            });

            bool ok = api.TryConnectCurveEndsWithFallback(
                ncA, true, ncB, true, 1e-4, double.MaxValue,
                ncA.PointAt(ncA.Domain.ParameterAt(0.75)), ncB.PointAt(ncB.Domain.ParameterAt(0.75)),
                false, out Curve outA, out Curve outB, out double gap, out _);
            using (outA) using (outB)
            {
                bool valid = ok && outA is NurbsCurve && outB is NurbsCurve && gap <= 1e-5 &&
                             Math.Abs(outA.PointAtEnd.X - 10.0) <= 1e-3 &&
                             Math.Abs(outB.PointAtEnd.X - 10.0) <= 1e-3;
                return (valid, $"Ok={ok}, Types={outA?.GetType().Name}/{outB?.GetType().Name}, Gap={gap:E2}");
            }
        });

        Check("CON-03", "Parallel & diverging lines rejected even with Fallback=Yes", () =>
        {
            using var parA = new LineCurve(new Point3d(0, 0, 0), new Point3d(10, 0, 0));
            using var parB = new LineCurve(new Point3d(0, 5, 0), new Point3d(10, 5, 0));
            bool okPar = api.TryConnectCurveEndsWithFallback(
                parA, true, parB, true, 1e-4, double.MaxValue,
                new Point3d(8, 0, 0), new Point3d(8, 5, 0),
                true, out Curve pA, out Curve pB, out _, out _);
            pA?.Dispose();
            pB?.Dispose();

            using var divA = new LineCurve(new Point3d(0, 0, 0), new Point3d(5, 0, 0));
            using var divB = new LineCurve(new Point3d(0, 2, 0), new Point3d(5, 4, 0));
            bool okDivNoFb = api.TryConnectCurveEndsWithFallback(
                divA, true, divB, true, 1e-4, double.MaxValue,
                new Point3d(4, 0, 0), new Point3d(4, 3.6, 0),
                false, out Curve d1A, out Curve d1B, out _, out _);
            d1A?.Dispose();
            d1B?.Dispose();

            bool okDivFb = api.TryConnectCurveEndsWithFallback(
                divA, true, divB, true, 1e-4, double.MaxValue,
                new Point3d(4, 0, 0), new Point3d(4, 3.6, 0),
                true, out Curve d2A, out Curve d2B, out _, out _);
            d2A?.Dispose();
            d2B?.Dispose();

            bool ok = !okPar && !okDivNoFb && !okDivFb;
            return (ok, $"ParRejected={!okPar}, DivNoFbRejected={!okDivNoFb}, DivFbRejected={!okDivFb}");
        });

        Check("CON-04", "PolylineCurve self-close type & tilted 3D planarity lock", () =>
        {
            // 4a. PolylineCurve self-connect stays a closed PolylineCurve
            using var openPl = new PolylineCurve(new[]
            {
                new Point3d(2, 0, 0), new Point3d(10, 0, 0),
                new Point3d(10, 8, 0), new Point3d(2, 2, 0)
            });
            bool okPl = api.TryConnectOwnEndsWithFallback(
                openPl, 1e-4, double.MaxValue,
                new Point3d(3, 0, 0), new Point3d(3, 2.75, 0),
                true, 0.002, false,
                out Curve outPl, out _, out double plGap, out bool plClosed, out _);
            bool plValid;
            using (outPl)
            {
                plValid = okPl && outPl is PolylineCurve plRes && plClosed && plRes.IsClosed && plGap <= 1e-9;
            }

            // 4b. Tilted 3D plane Arc + Line connect maintains exact zero out-of-plane drift
            Vector3d normal = new Vector3d(0.37, -0.51, 0.776);
            normal.Unitize();
            Plane tilted = new Plane(new Point3d(3.1, -2.4, 5.7), normal);
            Point3d OnPlane(double u, double v) => tilted.ClosestPoint(tilted.PointAt(u, v));

            using var tArc = new ArcCurve(new Arc(
                OnPlane(10, 0),
                OnPlane(10 * Math.Cos(RhinoMath.ToRadians(20)), 10 * Math.Sin(RhinoMath.ToRadians(20))),
                OnPlane(10 * Math.Cos(RhinoMath.ToRadians(40)), 10 * Math.Sin(RhinoMath.ToRadians(40)))));
            using var tLine = new LineCurve(OnPlane(-4, 8), OnPlane(2, 8));

            bool okTilt = api.TryConnectCurveEndsWithFallback(
                tArc, true, tLine, true, 1e-4, double.MaxValue,
                tArc.PointAt(tArc.Domain.ParameterAt(0.8)), tLine.PointAt(tLine.Domain.ParameterAt(0.8)),
                false, out Curve outTA, out Curve outTB, out double tGap, out _);

            bool planarOk = false;
            using (outTA) using (outTB)
            {
                if (okTilt && outTA is ArcCurve && outTB is LineCurve && tGap <= 1e-6 &&
                    outTA.IsPlanar(RhinoMath.ZeroTolerance) && outTB.IsPlanar(RhinoMath.ZeroTolerance))
                {
                    double worst = 0.0;
                    foreach (Curve c in new[] { outTA, outTB })
                    {
                        using var nc = c.ToNurbsCurve();
                        for (int i = 0; i < nc.Points.Count; i++)
                            worst = Math.Max(worst, Math.Abs(tilted.DistanceTo(nc.Points[i].Location)));
                    }
                    planarOk = worst <= RhinoMath.ZeroTolerance;
                }
            }

            bool ok = plValid && planarOk;
            return (ok, $"PolylineClosed={plValid}, TiltedPlanarZeroDrift={planarOk}");
        });
    }

    // ==========================================================================
    // PART B: MANUAL UI SPOT-CHECK GEOMETRY GENERATOR (S1..S8 AT Y = +55)
    // ==========================================================================
    private static void GenerateSpotCheckLayer(RhinoDoc doc)
    {
        uint undoSn = doc.BeginUndoRecord("Generate CADacombs Standalone Spot-Check Suite");
        try
        {
            int rootIdx = EnsureLayer(doc, SpotCheckRootLayer, Color.White, Guid.Empty, false);
            Guid rootId = doc.Layers[rootIdx].Id;
            ClearExistingLayerTreeObjects(doc, rootId);

            int lyrLabels = EnsureLayer(doc, "00_Labels", Color.FromArgb(235, 235, 235), rootId, false);
            int lyrGhosts = EnsureLayer(doc, "01_Reference_Ghosts", Color.FromArgb(110, 110, 110), rootId, false);
            int lyrArc = EnsureLayer(doc, "02_ccConvertToArc", Color.FromArgb(0, 215, 255), rootId, false);
            int lyrBez = EnsureLayer(doc, "03_ccConvertToBezier", Color.FromArgb(255, 185, 45), rootId, false);
            int lyrUni = EnsureLayer(doc, "04_ccConvertToUniformCurve", Color.FromArgb(165, 235, 95), rootId, false);
            int lyrMat = EnsureLayer(doc, "05_ccMatchCrv", Color.FromArgb(235, 115, 255), rootId, false);

            const double colStep = 42.0;
            const double rowBaseY = 55.0;
            const double rowStepY = 32.0;
            int added = 0;

            void AddSet(int col, int row, int layerIdx, string code, string desc, params Curve[] curves)
            {
                Vector3d offset = new Vector3d(col * colStep, rowBaseY + row * rowStepY, 0.0);
                BoundingBox unionBox = BoundingBox.Empty;

                foreach (Curve c in curves)
                {
                    if (c == null || !c.IsValid) { c?.Dispose(); continue; }
                    c.Translate(offset);
                    unionBox.Union(c.GetBoundingBox(true));

                    using (Curve ghost = c.DuplicateCurve())
                    {
                        var gAttr = new ObjectAttributes { LayerIndex = lyrGhosts, Name = $"{code}_Ghost" };
                        doc.Objects.AddCurve(ghost, gAttr);
                    }

                    var attr = new ObjectAttributes { LayerIndex = layerIdx, Name = $"{code}: {desc}" };
                    doc.Objects.AddCurve(c, attr);
                    c.Dispose();
                    added++;
                }

                if (unionBox.IsValid)
                {
                    Point3d dotPt = new Point3d(0.5 * (unionBox.Min.X + unionBox.Max.X), unionBox.Max.Y + 3.0, 0.0);
                    using var dot = new TextDot($"{code}: {desc}", dotPt) { FontHeight = 11 };
                    doc.Objects.AddTextDot(dot, new ObjectAttributes { LayerIndex = lyrLabels, Name = $"{code}_Label" });
                }
            }

            // Row 0 (Y = +55): Arc & Bezier standalone spot checks
            AddSet(0, 0, lyrArc, "S1", "Cubic R=10 Arc Approx (Dev~0.0027)", BuildCubicQuarterArcApprox(10.0));
            AddSet(1, 0, lyrArc, "S2", "Closed Rational Circle NURBS (R=8)", new Circle(new Point3d(8, 8, 0), 8.0).ToNurbsCurve());
            AddSet(2, 0, lyrBez, "S3", "3D Asymmetric Deg-4 Bezier (Cubic Dev~0.041)", BuildB4BezierOnly());

            NurbsCurve deg6ForCurv = BuildB1BezierOnly();
            deg6ForCurv.IncreaseDegree(6);
            deg6ForCurv.Points.SetPoint(3, deg6ForCurv.Points[3].Location + new Vector3d(0, 0.02, 0));
            AddSet(3, 0, lyrBez, "S4", "Deg-6 Bezier (Test PreserveEnds=Curvature)", deg6ForCurv);

            // Row 1 (Y = +87): Uniform & MatchCrv standalone spot checks
            AddSet(0, 1, lyrUni, "S5", "Non-Uniform Clamped Deg-4 (3 Spans)", BuildNonUniformClampedDeg4());
            AddSet(1, 1, lyrUni, "S6", "Closed Periodic Non-Uniform Cubic", BuildNonUniformPeriodicCubic());
            AddSet(2, 1, lyrMat, "S7", "MatchOne G2: Deg-3 Bezier -> Arc",
                new ArcCurve(new Arc(new Point3d(0, 0, 0), new Point3d(5, 2.5, 0), new Point3d(10, 0, 0))),
                NurbsCurve.Create(false, 3, new[]
                {
                    new Point3d(10.2, 0.3, 0), new Point3d(13.0, -1.2, 0), new Point3d(17.0, -1.0, 0), new Point3d(21.0, 2.0, 0)
                }));
            AddSet(3, 1, lyrMat, "S8", "MatchBoth G2: Two Deg-4 Beziers",
                NurbsCurve.Create(false, 4, new[]
                {
                    new Point3d(0, 0, 0), new Point3d(2.5, 2.5, 0), new Point3d(5.5, 4.0, 0),
                    new Point3d(8.0, 4.3, 0), new Point3d(10.0, 4.0, 0)
                }),
                NurbsCurve.Create(false, 4, new[]
                {
                    new Point3d(10.2, 4.3, 0), new Point3d(12.5, 3.8, 0), new Point3d(15.2, 2.8, 0),
                    new Point3d(18.0, 1.3, 0), new Point3d(20.5, 0.0, 0)
                }));

            if (doc.Layers.CurrentLayerIndex == lyrGhosts)
                doc.Layers.SetCurrentLayerIndex(rootIdx, true);
            doc.Layers[lyrGhosts].IsLocked = true;

            doc.Views.Redraw();
            RhinoApp.WriteLine($"SpotCheck: Created {added} curve(s) on layer '{SpotCheckRootLayer}' (Y = +55..+95).");
        }
        finally
        {
            doc.EndUndoRecord(undoSn);
        }
    }

    // ==========================================================================
    // GEOMETRY BUILDERS & VERIFICATION HELPERS
    // ==========================================================================
    private static NurbsCurve BuildCubicQuarterArcApprox(double radius)
    {
        double k = 4.0 * (Math.Sqrt(2.0) - 1.0) / 3.0 * radius;
        return NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(radius, 0.0, 0.0),
            new Point3d(radius, k, 0.0),
            new Point3d(k, radius, 0.0),
            new Point3d(0.0, radius, 0.0)
        });
    }

    private static NurbsCurve BuildB1BezierOnly()
    {
        return NurbsCurve.Create(false, 5, new[]
        {
            new Point3d(7.0, 0.0, 0.0),
            new Point3d(9.2, -0.06, 0.0),
            new Point3d(11.2, 2.5, 0.0),
            new Point3d(12.8, 9.5, 0.0),
            new Point3d(14.8, 12.06, 0.0),
            new Point3d(17.0, 12.0, 0.0)
        });
    }

    private static NurbsCurve BuildB4BezierOnly()
    {
        Arc arc3d = new Arc(new Point3d(0, 0, 0), new Vector3d(1, 0, 0.25), new Point3d(8, 6, 3));
        using var ac = new ArcCurve(arc3d);
        Point3d p1 = ac.PointAtEnd;
        Vector3d t1 = ac.TangentAtEnd;
        t1.Unitize();
        t1.Rotate(RhinoMath.ToRadians(1.5), new Vector3d(0.3, 0.4, 0.86));

        Point3d p2 = new Point3d(17.0, 13.0, 8.5);
        Vector3d lineDir = new Vector3d(0.8, 0.5, -0.3);
        lineDir.Unitize();
        Vector3d bezEndTan = lineDir;
        bezEndTan.Rotate(RhinoMath.ToRadians(-1.4), Vector3d.XAxis);

        return NurbsCurve.Create(false, 4, new[]
        {
            p1,
            p1 + 2.6 * t1,
            0.5 * (p1 + p2) + new Vector3d(0.0, 1.2, 1.5),
            p2 - 2.6 * bezEndTan,
            p2
        });
    }

    private static NurbsCurve BuildC3BezierOnly()
    {
        Vector3d lastDir = new Point3d(12, 2, 0) - new Point3d(6, 0, 0);
        lastDir.Unitize();
        lastDir.Rotate(RhinoMath.ToRadians(1.35), Vector3d.ZAxis);
        Point3d pJoin = new Point3d(12, 2, 0);
        return NurbsCurve.Create(false, 4, new[]
        {
            pJoin,
            pJoin + 3.0 * lastDir,
            new Point3d(17.5, 4.8, 0.0),
            new Point3d(20.5, 9.2, 0.0),
            new Point3d(22.0, 15.0, 0.0)
        });
    }

    private static NurbsCurve BuildD4_NonUniformMultiSpan()
    {
        var nc = new NurbsCurve(3, false, 4, 8);
        double[] knots = { 0.0, 0.0, 0.0, 1.0, 3.7, 3.7, 5.9, 8.2, 8.2, 8.2 };
        for (int i = 0; i < nc.Knots.Count; i++) nc.Knots[i] = knots[i];

        Point3d[] pts =
        {
            new Point3d(0, 0, 0), new Point3d(3, 5, 0), new Point3d(7, 6, 0), new Point3d(11, 6, 0),
            new Point3d(15, 6, 0), new Point3d(18, 11, 0), new Point3d(21, 15, 0), new Point3d(24, 16, 0)
        };
        for (int i = 0; i < pts.Length; i++) nc.Points.SetPoint(i, pts[i]);
        return nc;
    }

    private static NurbsCurve BuildNonUniformClampedDeg4()
    {
        var nc = new NurbsCurve(3, false, 5, 7);
        double[] knots = { 0, 0, 0, 0, 1.0, 4.3, 9.0, 9.0, 9.0, 9.0 };
        for (int i = 0; i < nc.Knots.Count; i++) nc.Knots[i] = knots[i];

        Point3d[] pts =
        {
            new Point3d(0, 0, 0), new Point3d(2.5, 4.0, 0), new Point3d(6.0, 5.5, 0),
            new Point3d(10.5, 3.0, 0), new Point3d(15.0, 1.5, 0), new Point3d(18.5, 4.5, 0), new Point3d(22.0, 9.0, 0)
        };
        for (int i = 0; i < pts.Length; i++) nc.Points.SetPoint(i, pts[i]);
        return nc;
    }

    private static NurbsCurve BuildNonUniformClampedDeg5()
    {
        var nc = new NurbsCurve(3, false, 6, 8);
        double[] knots = { 0, 0, 0, 0, 0, 1.2, 5.4, 9.0, 9.0, 9.0, 9.0, 9.0 };
        for (int i = 0; i < nc.Knots.Count; i++) nc.Knots[i] = knots[i];

        Point3d[] pts =
        {
            new Point3d(0, 0, 0), new Point3d(2.0, 3.0, 0), new Point3d(5.0, 5.0, 0), new Point3d(8.5, 4.5, 0),
            new Point3d(12.5, 2.0, 0), new Point3d(16.0, 2.5, 0), new Point3d(19.0, 6.0, 0), new Point3d(22.0, 10.0, 0)
        };
        for (int i = 0; i < pts.Length; i++) nc.Points.SetPoint(i, pts[i]);
        return nc;
    }

    private static NurbsCurve BuildNonUniformPeriodicCubic()
    {
        Point3d ctr = new Point3d(9, 8, 0);
        var pts = new Point3d[6];
        for (int i = 0; i < 6; i++)
        {
            double a = i * (2.0 * Math.PI / 6.0);
            double r = (i % 2 == 0) ? 8.5 : 6.5;
            pts[i] = ctr + new Vector3d(r * Math.Cos(a), r * Math.Sin(a), 0.0);
        }

        NurbsCurve nc = NurbsCurve.Create(true, 3, pts);
        double[] u = { 0.0, 1.0, 3.5, 4.5, 7.5, 8.5, 10.0 };
        double period = 10.0;
        for (int k = 0; k <= 6; k++) nc.Knots[2 + k] = u[k];
        nc.Knots[1] = u[5] - period;
        nc.Knots[0] = u[4] - period;
        nc.Knots[9] = u[1] + period;
        nc.Knots[10] = u[2] + period;
        return nc;
    }

    private static PolyCurve MakePolyCurve(params Curve[] segs)
    {
        var pc = new PolyCurve();
        foreach (var s in segs) { pc.AppendSegment(s); s.Dispose(); }
        return pc;
    }

    private static PolyCurve BuildA1_LineArcLine90()
    {
        Point3d p0 = new Point3d(0, 0, 0);
        Point3d p1 = new Point3d(10.22, 0, 0);
        Point3d p2 = new Point3d(18.0, 7.74, 0);
        Point3d p3 = new Point3d(18.0, 20.0, 0);
        double ang = -0.25 * Math.PI;
        Point3d pm = new Point3d(10.0 + 8.0 * Math.Cos(ang) + 0.14, 8.0 + 8.0 * Math.Sin(ang) - 0.14, 0.0);
        return MakePolyCurve(new LineCurve(p0, p1), new ArcCurve(new Arc(p1, pm, p2)), new LineCurve(p2, p3));
    }

    private static PolyCurve BuildB1_LineBezierLineG2()
    {
        return MakePolyCurve(
            new LineCurve(new Point3d(0, 0, 0), new Point3d(7, 0, 0)),
            BuildB1BezierOnly(),
            new LineCurve(new Point3d(17, 12, 0), new Point3d(24, 12, 0)));
    }

    private static PolyCurve BuildC3_ChildPolylineAndNurbs()
    {
        var pl = new PolylineCurve(new[]
        {
            new Point3d(0, 8, 0), new Point3d(0, 0, 0), new Point3d(6, 0, 0), new Point3d(12, 2, 0)
        });
        return MakePolyCurve(pl, BuildC3BezierOnly());
    }

    private static PolyCurve BuildC4_DevSandboxMixed()
    {
        var s0 = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(0, 0, 0), new Point3d(3, 0, 0), new Point3d(6, 0, 0), new Point3d(9, 0, 0)
        });
        Vector3d tinyRot = Vector3d.XAxis;
        tinyRot.Rotate(RhinoMath.ToRadians(0.25), Vector3d.ZAxis);
        var s1 = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(9, 0, 0), new Point3d(9, 0, 0) + 3.0 * tinyRot, new Point3d(15, 1.5, 0), new Point3d(18, 3, 0)
        });
        var s2 = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(18, 3, 0), new Point3d(18, 6, 0), new Point3d(18, 9, 0), new Point3d(18, 12, 0)
        });
        Vector3d bigKink = Vector3d.YAxis;
        bigKink.Rotate(RhinoMath.ToRadians(3.8), Vector3d.ZAxis);
        var s3 = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(18, 12, 0), new Point3d(18, 12, 0) + 4.0 * bigKink, new Point3d(14, 18, 0), new Point3d(9, 20, 0)
        });
        return MakePolyCurve(s0, s1, s2, s3);
    }

    private static PolyCurve BuildD3_ContiguousLinesArcSpline(double docTol)
    {
        double eps = Math.Min(0.025 * docTol, 0.02);
        NurbsCurve Deg3Lin(Point3d a, Point3d b) =>
            NurbsCurve.Create(false, 3, new[] { a, a + (b - a) / 3.0, a + 2.0 * (b - a) / 3.0, b });

        Point3d v0 = new Point3d(0, 10, 0);
        Point3d v1 = new Point3d(0, 0, 0);
        Point3d v2 = new Point3d(6, 0, 0);
        Point3d v3 = new Point3d(12.0 + eps, 0, 0);
        Point3d v4 = new Point3d(18.0, 6.0 - eps, 0);

        double ang = -0.25 * Math.PI;
        Point3d vMid = new Point3d(12.0 + 6.0 * Math.Cos(ang) + 0.5 * eps, 6.0 + 6.0 * Math.Sin(ang) - 0.5 * eps, 0);
        NurbsCurve arcNc = new ArcCurve(new Arc(v3, vMid, v4)).ToNurbsCurve();
        var freeform = NurbsCurve.Create(false, 3, new[]
        {
            v4, v4 + new Vector3d(0, 3.5, 0), new Point3d(20, 13.5, 0), new Point3d(24, 18, 0)
        });

        return MakePolyCurve(Deg3Lin(v0, v1), Deg3Lin(v1, v2), Deg3Lin(v2, v3), arcNc, freeform);
    }

    private static NurbsCurve BuildSingleNurbsWithSharpKink35()
    {
        var c1 = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(0, 0, 0), new Point3d(3, 1.5, 0), new Point3d(6, 2.0, 0), new Point3d(9, 2.0, 0)
        });
        Vector3d dir = Vector3d.XAxis;
        dir.Rotate(RhinoMath.ToRadians(-35.0), Vector3d.ZAxis);
        var c2 = NurbsCurve.Create(false, 3, new[]
        {
            new Point3d(9, 2.0, 0), new Point3d(9, 2.0, 0) + 3.0 * dir,
            new Point3d(15, -1.5, 0), new Point3d(18, -3.0, 0)
        });
        using var pc = MakePolyCurve(c1, c2);
        return pc.ToNurbsCurve();
    }

    private static double RelativeVectorError(Vector3d a, Vector3d b)
    {
        double denom = Math.Max(a.Length, b.Length);
        return denom <= 1e-12 ? 0.0 : (a - b).Length / denom;
    }

    private static bool IsSpanVectorUniform(NurbsCurve nc)
    {
        if (nc == null) return false;
        double[] spans = nc.SpanVector();
        if (spans == null || spans.Length < 2) return false;
        double first = spans[1] - spans[0];
        if (first <= RhinoMath.ZeroTolerance) return false;
        for (int i = 1; i < spans.Length - 1; i++)
        {
            if (Math.Abs((spans[i + 1] - spans[i]) - first) > 1e-5 * first)
                return false;
        }
        return true;
    }

    private static bool AllInteriorKnotsAreG2(NurbsCurve nc)
    {
        double[] spans = nc.SpanVector();
        if (spans == null || spans.Length <= 2) return true;
        for (int i = 1; i < spans.Length - 1; i++)
        {
            double t = spans[i];
            Vector3d[] dB = nc.DerivativeAt(t, 2, CurveEvaluationSide.Below);
            Vector3d[] dA = nc.DerivativeAt(t, 2, CurveEvaluationSide.Above);
            if (dB == null || dA == null || dB.Length < 3 || dA.Length < 3) return false;

            Vector3d tB = dB[1];
            Vector3d tA = dA[1];
            if (RhinoMath.ToDegrees(Vector3d.VectorAngle(tB, tA)) > 0.1) return false;

            Vector3d kB = Vector3d.CrossProduct(dB[1], Vector3d.CrossProduct(dB[2], dB[1])) / Math.Pow(dB[1].Length, 4);
            Vector3d kA = Vector3d.CrossProduct(dA[1], Vector3d.CrossProduct(dA[2], dA[1])) / Math.Pow(dA[1].Length, 4);
            if (RelativeVectorError(kB, kA) > 0.05) return false;
        }
        return true;
    }

    private static bool ContainsPolyline(Curve crv)
    {
        if (crv is PolylineCurve) return true;
        if (crv is PolyCurve pc)
        {
            for (int i = 0; i < pc.SegmentCount; i++)
                if (ContainsPolyline(pc.SegmentCurve(i))) return true;
        }
        return false;
    }

    private static int CountSegmentType<T>(Curve crv) where T : Curve
    {
        if (crv is T) return 1;
        if (crv is PolyCurve pc)
        {
            int c = 0;
            for (int i = 0; i < pc.SegmentCount; i++)
                if (pc.SegmentCurve(i) is T) c++;
            return c;
        }
        return 0;
    }

    private static int CountG1PlusPolyJoints(CadacombsApi api, PolyCurve pc)
    {
        if (pc == null) return 0;
        int c = 0;
        for (int i = 1; i < pc.SegmentCount; i++)
        {
            if (api.AreCurvesAtContinuity(pc.SegmentCurve(i - 1), true, pc.SegmentCurve(i), false, 1))
                c++;
        }
        return c;
    }

    private static bool HasSharpPolyJoint(PolyCurve pc, double minDeg)
    {
        for (int i = 1; i < pc.SegmentCount; i++)
        {
            Vector3d t0 = pc.SegmentCurve(i - 1).TangentAtEnd;
            Vector3d t1 = pc.SegmentCurve(i).TangentAtStart;
            if (RhinoMath.ToDegrees(Vector3d.VectorAngle(t0, t1)) >= minDeg)
                return true;
        }
        return false;
    }

    private static int EnsureLayer(RhinoDoc doc, string name, Color color, Guid parentId, bool locked)
    {
        for (int i = 0; i < doc.Layers.Count; i++)
        {
            Layer l = doc.Layers[i];
            if (!l.IsDeleted && l.ParentLayerId == parentId &&
                string.Equals(l.Name, name, StringComparison.OrdinalIgnoreCase))
            {
                l.Color = color;
                l.IsVisible = true;
                l.IsLocked = locked;
                return i;
            }
        }

        return doc.Layers.Add(new Layer
        {
            Name = name,
            Color = color,
            ParentLayerId = parentId,
            IsVisible = true,
            IsLocked = locked
        });
    }

    private static void ClearExistingLayerTreeObjects(RhinoDoc doc, Guid rootLayerId)
    {
        var indices = new HashSet<int>();
        for (int i = 0; i < doc.Layers.Count; i++)
        {
            Layer l = doc.Layers[i];
            if (!l.IsDeleted && (l.Id == rootLayerId || l.ParentLayerId == rootLayerId))
            {
                if (l.IsLocked) l.IsLocked = false;
                indices.Add(i);
            }
        }

        var ids = new List<Guid>();
        foreach (RhinoObject obj in doc.Objects)
        {
            if (!obj.IsDeleted && indices.Contains(obj.Attributes.LayerIndex))
                ids.Add(obj.Id);
        }
        foreach (Guid id in ids)
            doc.Objects.Delete(id, true);
    }
}
