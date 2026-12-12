using System;
using System.Collections.Generic;
using System.Linq;
using Rhino;
using Rhino.Geometry;

namespace CADacombs.Core.Curves
{
    /// <summary>
    /// Thread-local nested progress and cooperative cancellation scope for long-running single-curve operations.
    /// Zero overhead when inactive; enables smooth intra-curve progress bars and mid-curve Esc / timeout aborts.
    /// </summary>
    public static class CurveProgressScope
    {
        private sealed class ScopeState
        {
            public Action<double> OnProgress;
            public Func<bool> ShouldAbort;
            public double RangeStart;
            public double RangeEnd;
        }

        private sealed class PopToken : IDisposable
        {
            private bool _disposed;
            public void Dispose()
            {
                if (_disposed) return;
                _disposed = true;
                if (_stack != null && _stack.Count > 0)
                    _stack.Pop();
            }
        }

        private sealed class EmptyToken : IDisposable
        {
            public static readonly EmptyToken Instance = new EmptyToken();
            public void Dispose() { }
        }

        [ThreadStatic]
        private static Stack<ScopeState> _stack;

        public static bool IsActive => _stack != null && _stack.Count > 0;

        public static IDisposable Push(Action<double> onProgress, Func<bool> shouldAbort)
        {
            if (_stack == null) _stack = new Stack<ScopeState>();
            _stack.Push(new ScopeState
            {
                OnProgress = onProgress,
                ShouldAbort = shouldAbort,
                RangeStart = 0.0,
                RangeEnd = 1.0
            });
            return new PopToken();
        }

        public static IDisposable PushSubRange(double localStart, double localEnd)
        {
            if (_stack == null || _stack.Count == 0) return EmptyToken.Instance;
            ScopeState parent = _stack.Peek();
            double s = Math.Max(0.0, Math.Min(1.0, localStart));
            double e = Math.Max(s, Math.Min(1.0, localEnd));
            double span = parent.RangeEnd - parent.RangeStart;
            _stack.Push(new ScopeState
            {
                OnProgress = parent.OnProgress,
                ShouldAbort = parent.ShouldAbort,
                RangeStart = parent.RangeStart + span * s,
                RangeEnd = parent.RangeStart + span * e
            });
            return new PopToken();
        }

        public static void Report(double localFraction)
        {
            if (_stack == null || _stack.Count == 0) return;
            ScopeState cur = _stack.Peek();
            double clamped = Math.Max(0.0, Math.Min(1.0, localFraction));
            double mapped = cur.RangeStart + (cur.RangeEnd - cur.RangeStart) * clamped;
            cur.OnProgress?.Invoke(mapped);
        }

        public static bool IsAbortRequested()
        {
            if (_stack == null || _stack.Count == 0) return false;
            var fn = _stack.Peek().ShouldAbort;
            return fn != null && fn();
        }

        public static void ThrowIfAborted()
        {
            if (IsAbortRequested())
                throw new OperationCanceledException();
        }
    }

    public static class SimplifyCrvLogic
    {
        private struct ContinuityTiers
        {
            public int Gap;
            public int G0;
            public int G1;
            public int G2;
            public int G3Plus;

            public int BelowG1 => Gap + G0;
            public int BelowG2 => Gap + G0 + G1;
            public int BelowG3 => Gap + G0 + G1 + G2;
        }

        // Backward-compatible 15-parameter overload
        public static (Curve ResultCurve, int OriginalSegments, int NewSegments, double MaxDev) ExecutePipeline(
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
            bool doPolylineOutput)
        {
            return ExecutePipeline(
                inputCurve,
                distTol,
                minKinkAngleDeg,
                lineTol,
                arcBulgeTol,
                minSegLen,
                doSpansToLines,
                doSpansToArcs,
                doSmoothJoints,
                smoothJointsMode,
                doSpansToBeziers,
                targetDegrees,
                doMakeUniform,
                knotSplitMode,
                doPolylineOutput,
                SimplifyCrvOptions.SmoothLineMode,
                SimplifyCrvOptions.SmoothArcMode,
                SimplifyCrvOptions.SmoothNurbsMode,
                SimplifyCrvOptions.SmoothIncrAsNeeded,
                SimplifyCrvOptions.SmoothPreventExtraInflections,
                SimplifyCrvOptions.SmoothPreserveInternalContinuity,
                SimplifyCrvOptions.SmoothMaxInternalContinuity,
                SimplifyCrvOptions.SmoothPreserveOpenEnds,
                SimplifyCrvOptions.UniformTargetDegrees,
                SimplifyCrvOptions.PriorityMode,
                SimplifyCrvOptions.BezierMatchInputDegree,
                SimplifyCrvOptions.UniformIncreaseSpans,
                SimplifyCrvOptions.ConvertToNonrational,
                SimplifyCrvOptions.PreserveArcShapedCurves,
                SimplifyCrvOptions.PreserveOtherRationalConics,
                SimplifyCrvOptions.AbsorbMicroSegments);
        }

        // Backward-compatible 25-parameter overload (kept intact for existing reflection test binders)
        public static (Curve ResultCurve, int OriginalSegments, int NewSegments, double MaxDev) ExecutePipeline(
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
            int smoothMaxInternalContinuity = 2,
            int smoothPreserveOpenEnds = 2,
            List<int> uniformTargetDegrees = null,
            int priorityMode = -1)
        {
            return ExecutePipeline(
                inputCurve,
                distTol,
                minKinkAngleDeg,
                lineTol,
                arcBulgeTol,
                minSegLen,
                doSpansToLines,
                doSpansToArcs,
                doSmoothJoints,
                smoothJointsMode,
                doSpansToBeziers,
                targetDegrees,
                doMakeUniform,
                knotSplitMode,
                doPolylineOutput,
                smoothLineMode,
                smoothArcMode,
                smoothNurbsMode,
                smoothIncrAsNeeded,
                smoothPreventExtraInflections,
                smoothPreserveInternalContinuity,
                smoothMaxInternalContinuity,
                smoothPreserveOpenEnds,
                uniformTargetDegrees,
                priorityMode,
                SimplifyCrvOptions.BezierMatchInputDegree,
                SimplifyCrvOptions.UniformIncreaseSpans,
                SimplifyCrvOptions.ConvertToNonrational,
                SimplifyCrvOptions.PreserveArcShapedCurves,
                SimplifyCrvOptions.PreserveOtherRationalConics,
                SimplifyCrvOptions.AbsorbMicroSegments);
        }

        // Backward-compatible 30-parameter pipeline overload
        public static (Curve ResultCurve, int OriginalSegments, int NewSegments, double MaxDev) ExecutePipeline(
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
            bool preserveOtherRationalConics)
        {
            return ExecutePipeline(
                inputCurve,
                distTol,
                minKinkAngleDeg,
                lineTol,
                arcBulgeTol,
                minSegLen,
                doSpansToLines,
                doSpansToArcs,
                doSmoothJoints,
                smoothJointsMode,
                doSpansToBeziers,
                targetDegrees,
                doMakeUniform,
                knotSplitMode,
                doPolylineOutput,
                smoothLineMode,
                smoothArcMode,
                smoothNurbsMode,
                smoothIncrAsNeeded,
                smoothPreventExtraInflections,
                smoothPreserveInternalContinuity,
                smoothMaxInternalContinuity,
                smoothPreserveOpenEnds,
                uniformTargetDegrees,
                priorityMode,
                bezierMatchInputDegree,
                uniformIncreaseSpans,
                convertToNonrational,
                preserveArcShapedCurves,
                preserveOtherRationalConics,
                SimplifyCrvOptions.AbsorbMicroSegments);
        }

        // Backward-compatible 31-parameter pipeline overload
        public static (Curve ResultCurve, int OriginalSegments, int NewSegments, double MaxDev) ExecutePipeline(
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
            bool absorbMicroSegments)
        {
            return ExecutePipeline(
                inputCurve,
                distTol,
                minKinkAngleDeg,
                lineTol,
                arcBulgeTol,
                minSegLen,
                doSpansToLines,
                doSpansToArcs,
                doSmoothJoints,
                smoothJointsMode,
                doSpansToBeziers,
                targetDegrees,
                doMakeUniform,
                knotSplitMode,
                doPolylineOutput,
                smoothLineMode,
                smoothArcMode,
                smoothNurbsMode,
                smoothIncrAsNeeded,
                smoothPreventExtraInflections,
                smoothPreserveInternalContinuity,
                smoothMaxInternalContinuity,
                smoothPreserveOpenEnds,
                uniformTargetDegrees,
                priorityMode,
                bezierMatchInputDegree,
                uniformIncreaseSpans,
                convertToNonrational,
                preserveArcShapedCurves,
                preserveOtherRationalConics,
                absorbMicroSegments,
                SimplifyCrvOptions.PriorityBudgetPct);
        }

        // Full 32-parameter pipeline entry point (priorityMode: 0 = Simpler curve types, 1 = Joint continuity; priorityBudgetPct: 5..95, <=0 uses SimplifyCrvOptions.PriorityBudgetPct)
        public static (Curve ResultCurve, int OriginalSegments, int NewSegments, double MaxDev) ExecutePipeline(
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
            bool absorbMicroSegments,
            int priorityBudgetPct)
        {
            if (inputCurve == null) return (null, 0, 0, 0.0);

            int effPriority = priorityMode >= 0 ? priorityMode : SimplifyCrvOptions.PriorityMode;
            bool prioritizeContinuity = effPriority == 1;

            // When Convert to non-rational is off, arc-shaped curves and other rational conics are automatically preserved.
            if (!convertToNonrational)
            {
                preserveArcShapedCurves = true;
                preserveOtherRationalConics = true;
            }

            List<int> effUniformDegrees = uniformTargetDegrees ?? SimplifyCrvOptions.UniformTargetDegrees;
            int rawBudgetPct = priorityBudgetPct > 0 ? priorityBudgetPct : SimplifyCrvOptions.PriorityBudgetPct;
            int effBudgetPct = Math.Max(5, Math.Min(95, rawBudgetPct));
            bool hasBezierTargetsGlobal = bezierMatchInputDegree || (targetDegrees != null && targetDegrees.Count > 0);
            bool hasDistTolConversions = doSpansToArcs ||
                                         (doSpansToBeziers && hasBezierTargetsGlobal) ||
                                         (doMakeUniform && effUniformDegrees != null && effUniformDegrees.Count > 0);
            double primarySoftTol = (doSmoothJoints && hasDistTolConversions)
                ? distTol * (effBudgetPct / 100.0)
                : distTol;

            double docAbsTol = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelAbsoluteTolerance : 1e-3;
            double arcSampleTol = Math.Min(Math.Max(1e-6, 0.1 * docAbsTol), Math.Max(1e-6, distTol));
            int originalSegs = (inputCurve is PolyCurve pcOriginal) ? pcOriginal.SegmentCount : 1;

            bool hasStrictInputPlane = PlanarityLockUtils.TryGetStrictPlane(inputCurve, out Plane inputStrictPlane);

            Curve currentCurve = inputCurve.DuplicateCurve();
            double globalMaxDev = 0.0;
            bool anyGeometricChange = false;

            // If polyline merging is disabled, explode any input PolylineCurves upfront into LineCurves
            if (!doPolylineOutput)
            {
                Curve preExploded = ExplodePolylinesToLineSegments(currentCurve, docAbsTol);
                if (preExploded != null && !ReferenceEquals(preExploded, currentCurve))
                {
                    Curve standaloneExp = preExploded.DuplicateCurve();
                    preExploded.Dispose();
                    if (standaloneExp != null && standaloneExp.IsValid)
                    {
                        currentCurve.Dispose();
                        currentCurve = standaloneExp;
                    }
                    else
                    {
                        standaloneExp?.Dispose();
                    }
                }
            }

            SpanConversionUtils.CurveEvaluator lineEval = c =>
            {
                bool savedTolByRatio = ConvertToLineOptions.TolByRatio;
                ConvertToLineOptions.TolByRatio = false;
                try
                {
                    var evalRes = ConvertToLineLogic.GetLineCurve(c, Math.Min(docAbsTol, lineTol), lineTol, 0.0);
                    return (evalRes.lineCurve, evalRes.deviation, evalRes.log);
                }
                finally
                {
                    ConvertToLineOptions.TolByRatio = savedTolByRatio;
                }
            };

            SpanConversionUtils.CurveEvaluator arcEval = c =>
            {
                if (c != null && c.IsClosed && HasClosedSeamHardKink(c, minKinkAngleDeg))
                {
                    return (null, 0.0, "Skipped closed curve with intentional seam kink.");
                }

                double arcPrimaryTol = (!prioritizeContinuity && primarySoftTol < distTol) ? primarySoftTol : distTol;
                var evalRes = ConvertToArcLogic.GetArcCurve(
                    c,
                    docTol: arcSampleTol,
                    overrideDevTol: arcPrimaryTol,
                    overrideMinLen: 0.0,
                    bypassMaxRadius: true,
                    overrideTanTol: 30.0,
                    overrideTolByRatio: false);

                if (evalRes.arcCurve == null && arcPrimaryTol < distTol)
                {
                    evalRes = ConvertToArcLogic.GetArcCurve(
                        c,
                        docTol: arcSampleTol,
                        overrideDevTol: distTol,
                        overrideMinLen: 0.0,
                        bypassMaxRadius: true,
                        overrideTanTol: 30.0,
                        overrideTolByRatio: false);
                }

                if (evalRes.arcCurve != null && !c.IsClosed)
                {
                    Arc a = evalRes.arcCurve.Arc;
                    double sagitta = a.Radius * (1.0 - Math.Cos(0.5 * a.Angle));
                    if (sagitta <= evalRes.deviation)
                    {
                        evalRes.arcCurve.Dispose();
                        return (null, evalRes.deviation, "Skipped S-curve or near-linear span whose deviation exceeds arc bulge.");
                    }

                    Point3d[] infPts = c.InflectionPoints();
                    if (infPts != null && infPts.Length > 0 && evalRes.deviation > 0.1 * sagitta)
                    {
                        evalRes.arcCurve.Dispose();
                        return (null, evalRes.deviation, "Skipped inflected span.");
                    }
                }

                return (evalRes.arcCurve, evalRes.deviation, evalRes.log);
            };

            void ApplyStepIfValid(Func<Curve, Curve> stepAction)
            {
                Curve proposedCurve = stepAction(currentCurve);
                if (proposedCurve == null || ReferenceEquals(proposedCurve, currentCurve))
                    return;

                Curve standaloneProposed = proposedCurve.DuplicateCurve();
                proposedCurve.Dispose();
                if (standaloneProposed == null || !standaloneProposed.IsValid)
                {
                    standaloneProposed?.Dispose();
                    return;
                }

                double stepDev = CurveMatchMath.GetMaximumDeviation(inputCurve, standaloneProposed);
                if (stepDev <= distTol)
                {
                    currentCurve.Dispose();
                    currentCurve = standaloneProposed;
                    globalMaxDev = Math.Max(globalMaxDev, stepDev);
                    anyGeometricChange = true;
                }
                else
                {
                    standaloneProposed.Dispose();
                }
            }

            void ApplyExactSplitStep(int splitModeToRun)
            {
                Curve splitCurve = SplitKnots(currentCurve, splitModeToRun, distTol, minKinkAngleDeg);
                if (splitCurve != null && !ReferenceEquals(splitCurve, currentCurve))
                {
                    Curve standaloneSplit = splitCurve.DuplicateCurve();
                    splitCurve.Dispose();
                    if (standaloneSplit != null && standaloneSplit.IsValid)
                    {
                        currentCurve.Dispose();
                        currentCurve = standaloneSplit;
                    }
                    else
                    {
                        standaloneSplit?.Dispose();
                    }
                }
            }

            (Curve Curve, double Dev) ProcessSpans(
                Curve curve,
                SpanConversionUtils.CurveEvaluator evaluator,
                Func<Curve, bool> skipCheck,
                bool tolByRatio,
                double tolRatio,
                double devTol,
                double minLen,
                double bulgeTol,
                bool onlySplitAtFullyMultipleKnots,
                int batchSplitGuardMode)
            {
                double localDev = 0.0;
                if (curve is PolyCurve pc)
                {
                    PolyCurve newPc = new PolyCurve();
                    bool modified = false;
                    var batch = new List<Curve>();
                    var batchCachedSingle = new List<Curve>();
                    var batchCachedDev = new List<double>();

                    void ClearBatchResources()
                    {
                        for (int k = 0; k < batch.Count; k++)
                            batch[k]?.Dispose();
                        for (int k = 0; k < batchCachedSingle.Count; k++)
                            batchCachedSingle[k]?.Dispose();
                        batch.Clear();
                        batchCachedSingle.Clear();
                        batchCachedDev.Clear();
                    }

                    void FlushBatch()
                    {
                        if (batch.Count == 0) return;

                        // Fast path: 1-segment batch whose single atomic span was already converted during probing
                        if (batch.Count == 1 && batchCachedSingle[0] != null)
                        {
                            Curve singleConv = batchCachedSingle[0];
                            double singleDev = batchCachedDev[0];
                            bool acceptSingle = singleConv.IsValid && singleConv.GetLength() >= minLen;

                            if (acceptSingle && bulgeTol > 0.0 && singleConv is ArcCurve singleArc)
                            {
                                double sagitta = singleArc.Radius * (1.0 - Math.Cos(singleArc.AngleRadians * 0.5));
                                if (sagitta < bulgeTol) acceptSingle = false;
                            }

                            if (acceptSingle)
                            {
                                modified = true;
                                localDev = Math.Max(localDev, singleDev);
                                AppendSegmentSafe(newPc, singleConv);
                            }
                            else
                            {
                                AppendSegmentSafe(newPc, batch[0]);
                            }

                            ClearBatchResources();
                            return;
                        }

                        // Multi-segment or multi-span batch: release any single-segment probe caches before ConvertBetweenKnots
                        for (int k = 0; k < batchCachedSingle.Count; k++)
                        {
                            batchCachedSingle[k]?.Dispose();
                            batchCachedSingle[k] = null;
                        }

                        Curve crvToEval = batch[0];
                        PolyCurve tempPc = null;
                        try
                        {
                            if (batch.Count > 1)
                            {
                                tempPc = new PolyCurve();
                                foreach (var c in batch) AppendSegmentSafe(tempPc, c);
                                crvToEval = (Curve)tempPc.ToNurbsCurve() ?? tempPc;
                            }

                            var nc = crvToEval.ToNurbsCurve();
                            if (nc != null)
                            {
                                CurveProgressScope.ThrowIfAborted();
                                IList<Curve> srcSegs = batch.Count > 1 ? batch : null;
                                int batchEvalCount = 0;
                                double batchEstEvals = Math.Max(4.0, nc.SpanCount * 3.0);
                                SpanConversionUtils.CurveEvaluator trackedBatchEval = CurveProgressScope.IsActive
                                    ? (SpanConversionUtils.CurveEvaluator)(sp =>
                                    {
                                        CurveProgressScope.ThrowIfAborted();
                                        batchEvalCount++;
                                        CurveProgressScope.Report(batchEvalCount / (batchEvalCount + batchEstEvals));
                                        return evaluator(sp);
                                    })
                                    : evaluator;
                                (Curve[] Segments, double MaxDev)? result;
                                try
                                {
                                    result = SpanConversionUtils.ConvertBetweenKnots(
                                        nc, trackedBatchEval, tolByRatio, tolRatio, devTol, minLen, bulgeTol,
                                        onlySplitAtFullyMultipleKnots, minKinkAngleDeg, srcSegs);
                                }
                                finally
                                {
                                    nc.Dispose();
                                }

                                if (result.HasValue)
                                {
                                    modified = true;
                                    localDev = Math.Max(localDev, result.Value.MaxDev);
                                    foreach (var resSeg in result.Value.Segments)
                                    {
                                        AppendSegmentSafe(newPc, resSeg);
                                        resSeg?.Dispose();
                                    }
                                    ClearBatchResources();
                                    return;
                                }
                            }

                            foreach (var c in batch)
                                AppendSegmentSafe(newPc, c);

                            ClearBatchResources();
                        }
                        finally
                        {
                            if (crvToEval != null &&
                                (batch.Count == 0 || !ReferenceEquals(crvToEval, batch[0])) &&
                                !ReferenceEquals(crvToEval, tempPc))
                            {
                                crvToEval.Dispose();
                            }
                            tempPc?.Dispose();
                        }
                    }

                    int segTotal = Math.Max(1, pc.SegmentCount);
                    try
                    {
                        for (int i = 0; i < pc.SegmentCount; i++)
                        {
                            CurveProgressScope.ThrowIfAborted();
                            double s0 = i / (double)segTotal;
                            double s1 = (i + 1) / (double)segTotal;
                            using (CurveProgressScope.PushSubRange(s0, s1))
                            {
                                Curve rawSeg = pc.SegmentCurve(i);
                                Curve seg = rawSeg?.DuplicateCurve();
                                if (seg == null) continue;

                                Curve cachedConv = null;
                                try
                                {
                                    double cachedDev = 0.0;
                                    bool canBatch = !skipCheck(seg) &&
                                                    TryProbePolySegment(
                                                        seg, evaluator, tolByRatio, tolRatio, devTol,
                                                        onlySplitAtFullyMultipleKnots, minKinkAngleDeg,
                                                        out cachedConv, out cachedDev);

                                    if (!canBatch)
                                    {
                                        cachedConv?.Dispose();
                                        cachedConv = null;
                                        FlushBatch();
                                        AppendSegmentSafe(newPc, seg);
                                    }
                                    else
                                    {
                                        if (batch.Count > 0 && ShouldBreakPolyCurveBatch(batch[batch.Count - 1], seg, batchSplitGuardMode, docAbsTol, minKinkAngleDeg))
                                        {
                                            FlushBatch();
                                        }
                                        batch.Add(seg);
                                        batchCachedSingle.Add(cachedConv);
                                        batchCachedDev.Add(cachedDev);
                                        seg = null;
                                        cachedConv = null;
                                    }
                                }
                                finally
                                {
                                    cachedConv?.Dispose();
                                    seg?.Dispose();
                                }
                                CurveProgressScope.Report(1.0);
                            }
                        }
                        FlushBatch();
                    }
                    catch (OperationCanceledException)
                    {
                        ClearBatchResources();
                        newPc.Dispose();
                        throw;
                    }

                    if (!modified)
                    {
                        newPc.Dispose();
                        return (curve, 0.0);
                    }

                    if (newPc.SegmentCount == 1)
                    {
                        Curve single = newPc.SegmentCurve(0)?.DuplicateCurve();
                        newPc.Dispose();
                        return (single ?? curve, localDev);
                    }

                    if (pc.IsClosed && !newPc.IsClosed)
                        newPc.MakeClosed(Math.Max(docAbsTol * 2.1, 1e-5));

                    return (newPc, localDev);
                }
                else
                {
                    if (skipCheck(curve)) return (curve, 0.0);

                    var nc = curve.ToNurbsCurve();
                    if (nc == null) return (curve, 0.0);

                    CurveProgressScope.ThrowIfAborted();
                    int singleEvalCount = 0;
                    double singleEstEvals = Math.Max(4.0, nc.SpanCount * 3.0);
                    SpanConversionUtils.CurveEvaluator trackedEval = CurveProgressScope.IsActive
                        ? (SpanConversionUtils.CurveEvaluator)(sp =>
                        {
                            CurveProgressScope.ThrowIfAborted();
                            singleEvalCount++;
                            CurveProgressScope.Report(singleEvalCount / (singleEvalCount + singleEstEvals));
                            return evaluator(sp);
                        })
                        : evaluator;

                    (Curve[] Segments, double MaxDev)? result;
                    try
                    {
                        result = SpanConversionUtils.ConvertBetweenKnots(
                            nc, trackedEval, tolByRatio, tolRatio, devTol, minLen, bulgeTol, onlySplitAtFullyMultipleKnots, minKinkAngleDeg);
                    }
                    catch (OperationCanceledException)
                    {
                        nc.Dispose();
                        throw;
                    }

                    if (result.HasValue)
                    {
                        localDev = result.Value.MaxDev;
                        if (result.Value.Segments.Length == 1)
                        {
                            Curve single = ReferenceEquals(result.Value.Segments[0], nc)
                                ? nc.DuplicateCurve()
                                : result.Value.Segments[0];
                            nc.Dispose();
                            return (single, localDev);
                        }

                        PolyCurve newPc = new PolyCurve();
                        foreach (var resSeg in result.Value.Segments)
                        {
                            AppendSegmentSafe(newPc, resSeg);
                            if (!ReferenceEquals(resSeg, nc))
                                resSeg?.Dispose();
                        }
                        if (curve.IsClosed && !newPc.IsClosed)
                            newPc.MakeClosed(Math.Max(docAbsTol * 2.1, 1e-5));

                        nc.Dispose();
                        return (newPc, localDev);
                    }

                    nc.Dispose();
                    return (curve, 0.0);
                }
            }

            Curve RunSmoothCandidate(Curve seed, IEnumerable<int> allowedBez, IEnumerable<int> allowedUni)
            {
                if (!doSmoothJoints) return seed.DuplicateCurve();

                Curve RunSingleSmoothPass(double passDevTol)
                {
                    CurveProgressScope.ThrowIfAborted();
                    Curve solved = ApplyAdjustContinuity(
                        seed, inputCurve, passDevTol, minKinkAngleDeg, smoothJointsMode,
                        smoothLineMode, smoothArcMode, smoothNurbsMode, smoothIncrAsNeeded,
                        smoothPreventExtraInflections, smoothPreserveInternalContinuity,
                        smoothMaxInternalContinuity, smoothPreserveOpenEnds,
                        globalDevTol: distTol);

                    if (solved == null || ReferenceEquals(solved, seed))
                        return seed.DuplicateCurve();

                    Curve standalone = solved.DuplicateCurve();
                    solved.Dispose();
                    if (standalone == null || !standalone.IsValid)
                    {
                        standalone?.Dispose();
                        return seed.DuplicateCurve();
                    }

                    if (CurveMatchMath.GetMaximumDeviation(inputCurve, standalone) <= distTol)
                        return standalone;

                    standalone.Dispose();
                    return seed.DuplicateCurve();
                }

                using (CurveMatchMath.PushAllowedDegreesScope(allowedBez, allowedUni))
                {
                    Curve softSolved = RunSingleSmoothPass(primarySoftTol);
                    if (primarySoftTol >= distTol || !(seed is PolyCurve))
                        return softSolved;

                    ContinuityTiers softTiers = EvaluateContinuityTiers(softSolved, docAbsTol);
                    bool hasUnmetTarget =
                        softTiers.Gap > 0 ||
                        (smoothJointsMode == 0 && softTiers.BelowG1 > 0) ||
                        ((smoothJointsMode == 1 || smoothJointsMode == 2) && softTiers.BelowG2 > 0) ||
                        ((smoothJointsMode == 3 || smoothJointsMode == 4) && softTiers.BelowG3 > 0);

                    if (!hasUnmetTarget && !CurvesIdentical(seed, softSolved))
                        return softSolved;

                    Curve fullSolved;
                    try
                    {
                        fullSolved = RunSingleSmoothPass(distTol);
                    }
                    catch
                    {
                        softSolved?.Dispose();
                        throw;
                    }
                    ContinuityTiers fullTiers = EvaluateContinuityTiers(fullSolved, docAbsTol);
                    bool noWorsening = fullTiers.Gap <= softTiers.Gap &&
                                       fullTiers.BelowG1 <= softTiers.BelowG1 &&
                                       fullTiers.BelowG2 <= softTiers.BelowG2 &&
                                       fullTiers.BelowG3 <= softTiers.BelowG3;
                    bool strictlyBetter = noWorsening &&
                                          (fullTiers.Gap < softTiers.Gap ||
                                           fullTiers.BelowG1 < softTiers.BelowG1 ||
                                           fullTiers.BelowG2 < softTiers.BelowG2 ||
                                           fullTiers.BelowG3 < softTiers.BelowG3);

                    if (strictlyBetter)
                    {
                        softSolved.Dispose();
                        return fullSolved;
                    }

                    fullSolved.Dispose();
                    return softSolved;
                }
            }

            void RunMicroSegmentAbsorptionIfEnabled()
            {
                if (!absorbMicroSegments || minSegLen <= RhinoMath.ZeroTolerance)
                    return;

                ApplyStepIfValid(c => MicroSegmentAbsorber.AbsorbMicroSegments(
                    c, inputCurve, minSegLen, distTol, lineTol, minKinkAngleDeg,
                    targetDegrees, convertToNonrational, docAbsTol));
            }

            bool hasUniTargetsGlobal = effUniformDegrees != null && effUniformDegrees.Count > 0;
            double stageCursor = 0.0;
            double totalStageWeight = 4.0 + (absorbMicroSegments && minSegLen > RhinoMath.ZeroTolerance ? 4.0 : 0.0);
            if (!prioritizeContinuity)
            {
                if (doSpansToLines) totalStageWeight += 12.0;
                if (doSpansToArcs) totalStageWeight += 20.0;
                if (knotSplitMode >= 1) totalStageWeight += 3.0;
                if (doSpansToBeziers && hasBezierTargetsGlobal) totalStageWeight += 30.0;
                if (doMakeUniform && hasUniTargetsGlobal) totalStageWeight += 20.0;
                if (doSmoothJoints) totalStageWeight += 25.0;
                if (knotSplitMode == 2) totalStageWeight += 3.0;
                if (doSmoothJoints && (smoothLineMode == 2 || smoothArcMode == 2)) totalStageWeight += 15.0;
            }
            else
            {
                if (knotSplitMode >= 1) totalStageWeight += 3.0;
                totalStageWeight += 25.0; // Baseline + Lines
                if (doSpansToArcs) totalStageWeight += 25.0;
                if (knotSplitMode == 2 || doSpansToLines) totalStageWeight += 8.0;
                if (doSpansToBeziers && hasBezierTargetsGlobal) totalStageWeight += 25.0;
                if (doMakeUniform && hasUniTargetsGlobal) totalStageWeight += 20.0;
            }

            IDisposable BeginStage(double weight)
            {
                CurveProgressScope.ThrowIfAborted();
                double s0 = stageCursor / totalStageWeight;
                stageCursor = Math.Min(totalStageWeight, stageCursor + weight);
                double s1 = stageCursor / totalStageWeight;
                return CurveProgressScope.PushSubRange(s0, s1);
            }

            try
            {
            using (BeginStage(absorbMicroSegments && minSegLen > RhinoMath.ZeroTolerance ? 4.0 : 0.0))
            {
                RunMicroSegmentAbsorptionIfEnabled();
                CurveProgressScope.Report(1.0);
            }

            if (!prioritizeContinuity)
            {
                // ==================================================================
                // MODE 0: PRIORITIZE SIMPLER CURVE TYPES
                // ==================================================================

                // 1. CONVERT SPANS TO LINES
                if (doSpansToLines)
                {
                    using (BeginStage(12.0))
                    {
                        ApplyStepIfValid(c => ProcessSpans(
                            c, lineEval, cv => cv is LineCurve || cv is PolylineCurve,
                            false, 0.0, lineTol, minSegLen, 0.0, false, 0).Curve);
                        CurveProgressScope.Report(1.0);
                    }
                }

                // 2. CONVERT SPANS TO ARCS
                if (doSpansToArcs)
                {
                    using (BeginStage(20.0))
                    {
                        ApplyStepIfValid(c => ProcessSpans(
                            c, arcEval, cv => cv is LineCurve || cv is PolylineCurve || cv is ArcCurve,
                            false, 0.0, distTol, minSegLen, arcBulgeTol, false, 0).Curve);
                        CurveProgressScope.Report(1.0);
                    }
                }

                // 3. SPLIT GEOMETRIC KINKS
                if (knotSplitMode >= 1)
                {
                    using (BeginStage(3.0))
                    {
                        ApplyExactSplitStep(1);
                        RunMicroSegmentAbsorptionIfEnabled();
                        CurveProgressScope.Report(1.0);
                    }
                }

                // 4. CONVERT SECTIONS TO BEZIERS (lowest enabled degree within distTol, or matching input degree)
                bool hasBezierTargets = bezierMatchInputDegree || (targetDegrees != null && targetDegrees.Count > 0);
                Func<Curve, bool> skipBezierCurve = cv =>
                    cv is LineCurve ||
                    cv is PolylineCurve ||
                    cv is ArcCurve ||
                    IsProtectedConicOrArcSpan(cv, preserveArcShapedCurves, preserveOtherRationalConics);

                int maxBezDegBefore = GetMaxBezierDegree(currentCurve, convertToNonrational);
                if (doSpansToBeziers && hasBezierTargets)
                {
                    using (BeginStage(30.0))
                    {
                        SpanConversionUtils.CurveEvaluator bezierEval = span =>
                        {
                            if (IsProtectedConicOrArcSpan(span, preserveArcShapedCurves, preserveOtherRationalConics))
                                return (null, 0.0, "Skipped protected arc or rational conic span.");

                            var evalRes = ConvertToBezierLogic.TryConvert(
                                span, targetDegrees, true, primarySoftTol,
                                KnotRemovalUtils.PreserveEndType.Tangency, convertToNonrational,
                                includeLines: true, includeArcs: !preserveArcShapedCurves, includeOtherConical: true,
                                includeRational: true, includeBeziers: true, debug: false,
                                matchInputDegree: bezierMatchInputDegree);

                            if (evalRes.Bezier == null && primarySoftTol < distTol)
                            {
                                evalRes = ConvertToBezierLogic.TryConvert(
                                    span, targetDegrees, true, distTol,
                                    KnotRemovalUtils.PreserveEndType.Tangency, convertToNonrational,
                                    includeLines: true, includeArcs: !preserveArcShapedCurves, includeOtherConical: true,
                                    includeRational: true, includeBeziers: true, debug: false,
                                    matchInputDegree: bezierMatchInputDegree);
                            }
                            return (evalRes.Bezier, evalRes.Deviation, evalRes.Log);
                        };

                        ApplyStepIfValid(c => ProcessSpans(
                            c, bezierEval, skipBezierCurve,
                            false, 0.0, distTol, minSegLen, 0.0, true, knotSplitMode).Curve);
                        CurveProgressScope.Report(1.0);
                    }
                }
                int maxBezDegAfter = GetMaxBezierDegree(currentCurve, convertToNonrational);
                bool bezierDegreeWasReduced = maxBezDegBefore > 0 && maxBezDegAfter > 0 && maxBezDegAfter < maxBezDegBefore;

                // 5. MAKE UNIFORM
                if (doMakeUniform && effUniformDegrees != null && effUniformDegrees.Count > 0)
                {
                    using (BeginStage(20.0))
                    {
                        Func<Curve, bool> skipUniformCurve = cv =>
                            cv is LineCurve ||
                            cv is PolylineCurve ||
                            cv is ArcCurve ||
                            IsProtectedConicOrArcSpan(cv, preserveArcShapedCurves, preserveOtherRationalConics) ||
                            (cv is NurbsCurve n && n.SpanCount == 1 && (!convertToNonrational || !n.IsRational));

                        SpanConversionUtils.CurveEvaluator uniformEval = span =>
                        {
                            if (skipUniformCurve(span))
                                return (null, 0.0, "Skipped primitive, protected conic, or single-span Bezier.");

                            var evalRes = ConvertToUniformCurveLogic.TryMakeUniform(
                                span, effUniformDegrees, true, primarySoftTol, true, false,
                                convertToNonrational, uniformIncreaseSpans, 48);

                            if (evalRes.UniformCurve == null && primarySoftTol < distTol)
                            {
                                evalRes = ConvertToUniformCurveLogic.TryMakeUniform(
                                    span, effUniformDegrees, true, distTol, true, false,
                                    convertToNonrational, uniformIncreaseSpans, 48);
                            }
                            if (evalRes.UniformCurve != null && span.IsClosed &&
                                HasClosedSeamHardKink(span, minKinkAngleDeg) &&
                                !HasClosedSeamHardKink(evalRes.UniformCurve, minKinkAngleDeg))
                            {
                                evalRes.UniformCurve.Dispose();
                                return (null, evalRes.Deviation, "Skipped periodic rebuild across intentional closed seam kink.");
                            }
                            return (evalRes.UniformCurve, evalRes.Deviation, evalRes.Log);
                        };

                        ApplyStepIfValid(c => ProcessSpans(
                            c, uniformEval, skipUniformCurve,
                            false, 0.0, distTol, minSegLen, 0.0, true, knotSplitMode).Curve);
                        CurveProgressScope.Report(1.0);
                    }
                }

                // 6. SMOOTH JOINTS (do not undo degree reductions just chosen in Step 4 when G1 fallback is permitted)
                int primCountBeforeSmooth = CountPrimitiveSegments(currentCurve);
                if (doSmoothJoints)
                {
                    using (BeginStage(25.0))
                    {
                        IEnumerable<int> allowedBez = null;
                        if (doSpansToBeziers && !bezierMatchInputDegree && targetDegrees != null && targetDegrees.Count > 0)
                        {
                            allowedBez = (bezierDegreeWasReduced && (smoothJointsMode <= 1 || smoothJointsMode == 3))
                                ? targetDegrees.Where(d => d <= maxBezDegAfter).ToList()
                                : targetDegrees;
                        }
                        IEnumerable<int> allowedUni = (doMakeUniform && effUniformDegrees != null) ? effUniformDegrees : null;

                        using (CurveMatchMath.PushAllowedDegreesScope(allowedBez, allowedUni))
                        {
                            ApplyStepIfValid(c => ApplyAdjustContinuity(
                                c, inputCurve, distTol, minKinkAngleDeg, smoothJointsMode,
                                smoothLineMode, smoothArcMode, smoothNurbsMode, smoothIncrAsNeeded,
                                smoothPreventExtraInflections, smoothPreserveInternalContinuity,
                                smoothMaxInternalContinuity, smoothPreserveOpenEnds));
                        }
                        CurveProgressScope.Report(1.0);
                    }
                }

                // 7. SPLIT CURVATURE BREAKS
                if (knotSplitMode == 2)
                {
                    using (BeginStage(3.0))
                    {
                        ApplyExactSplitStep(2);
                        CurveProgressScope.Report(1.0);
                    }
                }

                // 7b. SIMPLIFY PRIMITIVES NEWLY CONVERTED TO MULTI-SPAN NURBS BY SMOOTH JOINTS (ConvertToNURBS)
                if (doSmoothJoints && (smoothLineMode == 2 || smoothArcMode == 2))
                using (BeginStage(15.0))
                if (CountPrimitiveSegments(currentCurve) < primCountBeforeSmooth)
                {
                    Curve postSmoothRef = currentCurve.DuplicateCurve();
                    ContinuityTiers postSmoothTiers = EvaluateContinuityTiers(postSmoothRef, docAbsTol);
                    try
                    {
                        double jointLookupTol = Math.Max(1e-4, 2.0 * docAbsTol);
                        if (doSpansToBeziers && hasBezierTargets)
                        {
                            List<Point3d> g2Pts = CollectHighContinuityPoints(currentCurve, docAbsTol, 2);
                            List<Point3d> g3Pts = CollectHighContinuityPoints(currentCurve, docAbsTol, 3);
                            SpanConversionUtils.CurveEvaluator postBezEval = span =>
                            {
                                if (IsProtectedConicOrArcSpan(span, preserveArcShapedCurves, preserveOtherRationalConics))
                                    return (null, 0.0, "Skipped protected arc or rational conic span.");

                                bool needG3 = HasNearbyPoint(g3Pts, span.PointAtStart, jointLookupTol) ||
                                              HasNearbyPoint(g3Pts, span.PointAtEnd, jointLookupTol);
                                bool needCurv = needG3 ||
                                                HasNearbyPoint(g2Pts, span.PointAtStart, jointLookupTol) ||
                                                HasNearbyPoint(g2Pts, span.PointAtEnd, jointLookupTol);
                                var preserveType = needCurv
                                    ? KnotRemovalUtils.PreserveEndType.Curvature
                                    : KnotRemovalUtils.PreserveEndType.Tangency;

                                Curve shapeRef = (needCurv && span is NurbsCurve snc && snc.SpanCount > 1)
                                    ? TryExtractMatchingInputSubCurve(inputCurve, span, distTol)
                                    : null;
                                try
                                {
                                    var evalRes = ConvertToBezierLogic.TryConvert(
                                        span, targetDegrees, true, distTol,
                                        preserveType, convertToNonrational,
                                        includeLines: true, includeArcs: !preserveArcShapedCurves, includeOtherConical: true,
                                        includeRational: true, includeBeziers: true, debug: false,
                                        matchInputDegree: bezierMatchInputDegree,
                                        preserveEndG3: needG3,
                                        shapeReference: shapeRef);
                                    return (evalRes.Bezier, evalRes.Deviation, evalRes.Log);
                                }
                                finally
                                {
                                    shapeRef?.Dispose();
                                }
                            };

                            TryApplyContinuityGuardedSpanStep(
                                ref currentCurve, ref postSmoothRef, ref postSmoothTiers, ref anyGeometricChange,
                                inputCurve, distTol, docAbsTol,
                                c => ProcessSpans(
                                    c, postBezEval, skipBezierCurve,
                                    false, 0.0, distTol, minSegLen, 0.0, true, knotSplitMode).Curve,
                                postBezEval,
                                skipBezierCurve,
                                minSegLen);
                        }

                        if (doMakeUniform && effUniformDegrees != null && effUniformDegrees.Count > 0)
                        {
                            List<Point3d> g2Pts = CollectHighContinuityPoints(currentCurve, docAbsTol, 2);
                            Func<Curve, bool> skipPostUni = cv =>
                                cv is LineCurve ||
                                cv is PolylineCurve ||
                                cv is ArcCurve ||
                                IsProtectedConicOrArcSpan(cv, preserveArcShapedCurves, preserveOtherRationalConics) ||
                                (cv is NurbsCurve n && n.SpanCount == 1 && (!convertToNonrational || !n.IsRational));

                            SpanConversionUtils.CurveEvaluator postUniEval = span =>
                            {
                                if (skipPostUni(span))
                                    return (null, 0.0, "Skipped primitive, protected conic, or single-span Bezier.");

                                bool needCurv = HasNearbyPoint(g2Pts, span.PointAtStart, jointLookupTol) ||
                                                HasNearbyPoint(g2Pts, span.PointAtEnd, jointLookupTol);
                                var evalRes = ConvertToUniformCurveLogic.TryMakeUniform(
                                    span, effUniformDegrees, true, distTol, true, needCurv,
                                    convertToNonrational, uniformIncreaseSpans, 48);
                                return (evalRes.UniformCurve, evalRes.Deviation, evalRes.Log);
                            };

                            TryApplyContinuityGuardedSpanStep(
                                ref currentCurve, ref postSmoothRef, ref postSmoothTiers, ref anyGeometricChange,
                                inputCurve, distTol, docAbsTol,
                                c => ProcessSpans(
                                    c, postUniEval, skipPostUni,
                                    false, 0.0, distTol, minSegLen, 0.0, true, knotSplitMode).Curve,
                                postUniEval,
                                skipPostUni,
                                minSegLen);
                        }
                    }
                    finally
                    {
                        postSmoothRef?.Dispose();
                    }
                }
            }
            else
            {
                // ==================================================================
                // MODE 1: PRIORITIZE JOINT CONTINUITY
                // ==================================================================
                IEnumerable<int> allowedBez = (doSpansToBeziers && !bezierMatchInputDegree && targetDegrees != null && targetDegrees.Count > 0)
                    ? targetDegrees
                    : null;
                IEnumerable<int> allowedUni = (doMakeUniform && effUniformDegrees != null) ? effUniformDegrees : null;

                // 1. SPLIT GEOMETRIC KINKS FIRST
                if (knotSplitMode >= 1)
                {
                    using (BeginStage(3.0))
                    {
                        ApplyExactSplitStep(1);
                        RunMicroSegmentAbsorptionIfEnabled();
                        CurveProgressScope.Report(1.0);
                    }
                }

                Curve preAnalyticSeed = currentCurve.DuplicateCurve();
                Curve analyticSeed = currentCurve.DuplicateCurve();
                Curve baselineRef = null;

                try
                {
                    // 2. ESTABLISH CONTINUITY BASELINE (+ CONTINUITY-SAFE LINES)
                    using (BeginStage(25.0))
                    {
                    Curve pureSmoothed = RunSmoothCandidate(preAnalyticSeed, allowedBez, allowedUni);
                    try
                    {
                    CurveProgressScope.Report(0.35);
                    ContinuityTiers pureTiers = EvaluateContinuityTiers(pureSmoothed, docAbsTol);

                    bool adoptedLines = false;
                    if (doSpansToLines)
                    {
                        Curve lineRaw = ProcessSpans(
                            preAnalyticSeed, lineEval, cv => cv is LineCurve || cv is PolylineCurve,
                            false, 0.0, lineTol, minSegLen, 0.0, false, 0).Curve;

                        if (lineRaw != null && !ReferenceEquals(lineRaw, preAnalyticSeed))
                        {
                            Curve standaloneLineRaw = lineRaw.DuplicateCurve();
                            lineRaw.Dispose();
                            try
                            {
                                if (standaloneLineRaw != null && standaloneLineRaw.IsValid &&
                                    CurveMatchMath.GetMaximumDeviation(inputCurve, standaloneLineRaw) <= distTol)
                                {
                                    Curve lineSmoothed = RunSmoothCandidate(standaloneLineRaw, allowedBez, allowedUni);
                                    if (CurveMatchMath.GetMaximumDeviation(inputCurve, lineSmoothed) <= distTol &&
                                        MeetsContinuityBaseline(lineSmoothed, pureSmoothed, pureTiers, docAbsTol))
                                    {
                                        currentCurve.Dispose();
                                        currentCurve = lineSmoothed;
                                        analyticSeed.Dispose();
                                        analyticSeed = standaloneLineRaw;
                                        standaloneLineRaw = null;
                                        anyGeometricChange = true;
                                        adoptedLines = true;
                                    }
                                    else
                                    {
                                        lineSmoothed.Dispose();
                                    }
                                }
                            }
                            finally
                            {
                                standaloneLineRaw?.Dispose();
                            }
                        }

                        // Per-contiguous-run fallback on PolyCurves so one continuity-sensitive linear span does not block
                        // independent linear runs (e.g. collinear pairs elsewhere on the PolyCurve) from converting & merging
                        if (!adoptedLines && preAnalyticSeed is PolyCurve lineSeedPc && lineSeedPc.SegmentCount >= 2)
                        {
                            var runs = CollectConvertiblePolyCurveRuns(
                                lineSeedPc, lineEval, cv => cv is LineCurve || cv is PolylineCurve,
                                false, 0.0, lineTol,
                                false, 0, docAbsTol, minKinkAngleDeg);

                            if (runs.Count >= 2)
                            {
                                PolyCurve workingLineSeed = (PolyCurve)lineSeedPc.DuplicateCurve();
                                Curve bestSmoothed = pureSmoothed.DuplicateCurve();
                                ContinuityTiers bestTiers = pureTiers;
                                int indexShift = 0;

                                try
                                {
                                    int runIdx = 0;
                                    foreach (var run in runs)
                                    {
                                        CurveProgressScope.ThrowIfAborted();
                                        CurveProgressScope.Report(0.45 + 0.50 * (runIdx++ / (double)Math.Max(1, runs.Count)));
                                        int adjStart = run.StartIdx + indexShift;
                                        int adjCount = run.Count;
                                        if (adjStart < 0 || adjStart + adjCount > workingLineSeed.SegmentCount)
                                            continue;

                                        PolyCurve subPc = ExtractPolyCurveSubRange(workingLineSeed, adjStart, adjCount);
                                        if (subPc == null) continue;

                                        Curve standaloneConvSub = null;
                                        try
                                        {
                                            Curve convSub = ProcessSpans(
                                                subPc, lineEval, cv => cv is LineCurve || cv is PolylineCurve,
                                                false, 0.0, lineTol, minSegLen, 0.0, false, 0).Curve;

                                            if (convSub == null || ReferenceEquals(convSub, subPc))
                                                continue;

                                            standaloneConvSub = convSub.DuplicateCurve();
                                            convSub.Dispose();
                                        }
                                        finally
                                        {
                                            subPc.Dispose();
                                        }

                                        PolyCurve trialSeed = ReplacePolyCurveSubRange(
                                            workingLineSeed, adjStart, adjCount, standaloneConvSub, docAbsTol, out int insertedCount);
                                        standaloneConvSub?.Dispose();

                                        if (trialSeed == null) continue;

                                        try
                                        {
                                            if (CurveMatchMath.GetMaximumDeviation(inputCurve, trialSeed) <= distTol)
                                            {
                                                Curve trialSmoothed = RunSmoothCandidate(trialSeed, allowedBez, allowedUni);
                                                if (CurveMatchMath.GetMaximumDeviation(inputCurve, trialSmoothed) <= distTol &&
                                                    MeetsContinuityBaseline(trialSmoothed, bestSmoothed, bestTiers, docAbsTol))
                                                {
                                                    workingLineSeed.Dispose();
                                                    workingLineSeed = trialSeed;
                                                    trialSeed = null;
                                                    bestSmoothed.Dispose();
                                                    bestSmoothed = trialSmoothed;
                                                    bestTiers = EvaluateContinuityTiers(bestSmoothed, docAbsTol);
                                                    indexShift += (insertedCount - adjCount);
                                                    adoptedLines = true;
                                                }
                                                else
                                                {
                                                    trialSmoothed.Dispose();
                                                }
                                            }
                                        }
                                        finally
                                        {
                                            trialSeed?.Dispose();
                                        }
                                    }

                                    if (adoptedLines)
                                    {
                                        currentCurve.Dispose();
                                        currentCurve = bestSmoothed;
                                        bestSmoothed = null;
                                        analyticSeed.Dispose();
                                        analyticSeed = workingLineSeed;
                                        workingLineSeed = null;
                                        anyGeometricChange = true;
                                    }
                                }
                                finally
                                {
                                    workingLineSeed?.Dispose();
                                    bestSmoothed?.Dispose();
                                }
                            }
                        }
                    }

                    if (!adoptedLines)
                    {
                        if (!CurvesIdentical(currentCurve, pureSmoothed))
                            anyGeometricChange = true;
                        currentCurve.Dispose();
                        currentCurve = pureSmoothed;
                        pureSmoothed = null;
                    }

                    CurveProgressScope.Report(1.0);
                    }
                    finally
                    {
                        pureSmoothed?.Dispose();
                    }
                    } // end Stage 2 progress scope

                    baselineRef = currentCurve.DuplicateCurve();
                    ContinuityTiers baselineTiers = EvaluateContinuityTiers(baselineRef, docAbsTol);

                    // 3. CONTINUITY-PRESERVING ARCS (batch fast-path + per-segment PolyCurve fallback)
                    if (doSpansToArcs)
                    using (BeginStage(25.0))
                    {
                        bool batchAccepted = false;
                        var arcBatchRes = ProcessSpans(
                            analyticSeed, arcEval, cv => cv is LineCurve || cv is PolylineCurve || cv is ArcCurve,
                            false, 0.0, distTol, minSegLen, arcBulgeTol, false, 0);
                        Curve arcBatchRaw = arcBatchRes.Curve;

                        if (arcBatchRaw != null && !ReferenceEquals(arcBatchRaw, analyticSeed))
                        {
                            Curve standaloneArcRaw = arcBatchRaw.DuplicateCurve();
                            arcBatchRaw.Dispose();
                            try
                            {
                                if (standaloneArcRaw != null && standaloneArcRaw.IsValid &&
                                    CurveMatchMath.GetMaximumDeviation(inputCurve, standaloneArcRaw) <= distTol)
                                {
                                    // If arcEval only converted exact rational-NURBS arcs (Dev <= 1e-6) and currentCurve
                                    // already converted all of them into ArcCurves during SmoothJoints (e.g. D1, D3),
                                    // skip re-running the identical smoothing solve.
                                    if (doSmoothJoints &&
                                        arcBatchRes.Dev <= 1e-6 &&
                                        CountRationalNurbsArcs(currentCurve) == 0 &&
                                        CountArcCurves(currentCurve) >= CountArcCurves(standaloneArcRaw))
                                    {
                                        batchAccepted = true;
                                    }
                                    else
                                    {
                                        Curve arcSolved = RunSmoothCandidate(standaloneArcRaw, allowedBez, allowedUni);

                                        if (CurveMatchMath.GetMaximumDeviation(inputCurve, arcSolved) <= distTol &&
                                            MeetsContinuityBaseline(arcSolved, baselineRef, baselineTiers, docAbsTol))
                                        {
                                            currentCurve.Dispose();
                                            currentCurve = arcSolved;
                                            baselineRef.Dispose();
                                            baselineRef = currentCurve.DuplicateCurve();
                                            baselineTiers = EvaluateContinuityTiers(baselineRef, docAbsTol);
                                            anyGeometricChange = true;
                                            batchAccepted = true;
                                        }
                                        else
                                        {
                                            arcSolved.Dispose();
                                        }
                                    }
                                }
                            }
                            finally
                            {
                                standaloneArcRaw?.Dispose();
                            }
                        }

                        // Per-segment fallback on PolyCurves so one continuity-breaking span (e.g. C4 s1 or B3 seg1)
                        // does not block other spans on the same PolyCurve that CAN convert to arcs while preserving continuity
                        if (!batchAccepted && analyticSeed is PolyCurve seedPc && seedPc.SegmentCount >= 2)
                        {
                            PolyCurve workingSeed = (PolyCurve)seedPc.DuplicateCurve();
                            try
                            {
                                int segCount = workingSeed.SegmentCount;
                                for (int s = 0; s < segCount; s++)
                                {
                                    CurveProgressScope.ThrowIfAborted();
                                    CurveProgressScope.Report(0.35 + 0.65 * (s / (double)Math.Max(1, segCount)));
                                    Curve seg = workingSeed.SegmentCurve(s)?.DuplicateCurve();
                                    if (seg == null) continue;

                                    if (seg is LineCurve || seg is PolylineCurve || seg is ArcCurve)
                                    {
                                        seg.Dispose();
                                        continue;
                                    }

                                    var singleArcRes = arcEval(seg);
                                    seg.Dispose();

                                    Curve candArc = singleArcRes.Converted;
                                    if (candArc == null) continue;

                                    bool validArc = candArc.IsValid && candArc.GetLength() >= minSegLen;
                                    if (validArc && arcBulgeTol > 0.0 && candArc is ArcCurve acChk)
                                    {
                                        double sag = acChk.Radius * (1.0 - Math.Cos(acChk.AngleRadians * 0.5));
                                        if (sag < arcBulgeTol) validArc = false;
                                    }

                                    if (!validArc)
                                    {
                                        candArc.Dispose();
                                        continue;
                                    }

                                    PolyCurve trialPc = ReplacePolyCurveSegment(workingSeed, s, candArc, docAbsTol);
                                    candArc.Dispose();
                                    if (trialPc == null) continue;

                                    try
                                    {
                                        Curve trialSolved = RunSmoothCandidate(trialPc, allowedBez, allowedUni);
                                        if (CurveMatchMath.GetMaximumDeviation(inputCurve, trialSolved) <= distTol &&
                                            MeetsContinuityBaseline(trialSolved, baselineRef, baselineTiers, docAbsTol))
                                        {
                                            workingSeed.Dispose();
                                            workingSeed = trialPc;
                                            trialPc = null;
                                            currentCurve.Dispose();
                                            currentCurve = trialSolved;
                                            baselineRef.Dispose();
                                            baselineRef = currentCurve.DuplicateCurve();
                                            baselineTiers = EvaluateContinuityTiers(baselineRef, docAbsTol);
                                            anyGeometricChange = true;
                                        }
                                        else
                                        {
                                            trialSolved.Dispose();
                                        }
                                    }
                                    finally
                                    {
                                        trialPc?.Dispose();
                                    }
                                }
                            }
                            finally
                            {
                                workingSeed.Dispose();
                            }
                        }
                    }

                    // 4 & 4b. SPLIT CURVATURE BREAKS + LINE CLEANUP
                    using (BeginStage((knotSplitMode == 2 || doSpansToLines) ? 8.0 : 0.0))
                    {
                    if (knotSplitMode == 2)
                    {
                        ApplyExactSplitStep(2);
                        baselineRef.Dispose();
                        baselineRef = currentCurve.DuplicateCurve();
                        baselineTiers = EvaluateContinuityTiers(baselineRef, docAbsTol);
                        CurveProgressScope.Report(0.35);
                    }

                    if (doSpansToLines)
                    {
                        Func<Curve, bool> skipLineCurve = cv => cv is LineCurve || cv is PolylineCurve;
                        SpanConversionUtils.CurveEvaluator guardedLineEval = span =>
                        {
                            var res = lineEval(span);
                            if (res.Converted != null && res.Deviation > lineTol)
                            {
                                if (!ReferenceEquals(res.Converted, span))
                                    res.Converted.Dispose();
                                return (null, res.Deviation, res.Log);
                            }
                            return res;
                        };

                        TryApplyContinuityGuardedSpanStep(
                            ref currentCurve, ref baselineRef, ref baselineTiers, ref anyGeometricChange,
                            inputCurve, distTol, docAbsTol,
                            c => ProcessSpans(
                                c, guardedLineEval, skipLineCurve,
                                false, 0.0, lineTol, minSegLen, 0.0, false, knotSplitMode).Curve,
                            guardedLineEval,
                            skipLineCurve,
                            minSegLen);
                    }
                    CurveProgressScope.Report(1.0);
                    } // end Stage 4/4b progress scope

                    // 5. CONTINUITY-PRESERVING BEZIERS
                    bool hasBezierTargets = bezierMatchInputDegree || (targetDegrees != null && targetDegrees.Count > 0);
                    if (doSpansToBeziers && hasBezierTargets)
                    using (BeginStage(25.0))
                    {
                        double jointLookupTol = Math.Max(1e-4, 2.0 * docAbsTol);
                        List<Point3d> g2Pts = CollectHighContinuityPoints(currentCurve, docAbsTol, 2);
                        List<Point3d> g3Pts = CollectHighContinuityPoints(currentCurve, docAbsTol, 3);
                        Func<Curve, bool> skipBezierCurve = cv =>
                            cv is LineCurve ||
                            cv is PolylineCurve ||
                            cv is ArcCurve ||
                            IsProtectedConicOrArcSpan(cv, preserveArcShapedCurves, preserveOtherRationalConics);

                        SpanConversionUtils.CurveEvaluator bezierEval = span =>
                        {
                            if (IsProtectedConicOrArcSpan(span, preserveArcShapedCurves, preserveOtherRationalConics))
                                return (null, 0.0, "Skipped protected arc or rational conic span.");

                            bool needG3 = HasNearbyPoint(g3Pts, span.PointAtStart, jointLookupTol) ||
                                          HasNearbyPoint(g3Pts, span.PointAtEnd, jointLookupTol);
                            bool needCurv = needG3 ||
                                            HasNearbyPoint(g2Pts, span.PointAtStart, jointLookupTol) ||
                                            HasNearbyPoint(g2Pts, span.PointAtEnd, jointLookupTol);
                            var preserveType = needCurv
                                ? KnotRemovalUtils.PreserveEndType.Curvature
                                : KnotRemovalUtils.PreserveEndType.Tangency;

                            Curve shapeRef = (needCurv && span is NurbsCurve snc && snc.SpanCount > 1)
                                ? TryExtractMatchingInputSubCurve(inputCurve, span, distTol)
                                : null;
                            try
                            {
                                var evalRes = ConvertToBezierLogic.TryConvert(
                                    span, targetDegrees, true, distTol,
                                    preserveType, convertToNonrational,
                                    includeLines: true, includeArcs: !preserveArcShapedCurves, includeOtherConical: true,
                                    includeRational: true, includeBeziers: true, debug: false,
                                    matchInputDegree: bezierMatchInputDegree,
                                    preserveEndG3: needG3,
                                    shapeReference: shapeRef);
                                return (evalRes.Bezier, evalRes.Deviation, evalRes.Log);
                            }
                            finally
                            {
                                shapeRef?.Dispose();
                            }
                        };

                        TryApplyContinuityGuardedSpanStep(
                            ref currentCurve, ref baselineRef, ref baselineTiers, ref anyGeometricChange,
                            inputCurve, distTol, docAbsTol,
                            c => ProcessSpans(
                                c, bezierEval, skipBezierCurve,
                                false, 0.0, distTol, minSegLen, 0.0, true, knotSplitMode).Curve,
                            bezierEval,
                            skipBezierCurve,
                            minSegLen);
                    }

                    // 6. CONTINUITY-PRESERVING UNIFORM
                    if (doMakeUniform && effUniformDegrees != null && effUniformDegrees.Count > 0)
                    using (BeginStage(20.0))
                    {
                        double jointLookupTol = Math.Max(1e-4, 2.0 * docAbsTol);
                        List<Point3d> g2Pts = CollectHighContinuityPoints(currentCurve, docAbsTol);
                        Func<Curve, bool> skipUniformCurve = cv =>
                            cv is LineCurve ||
                            cv is PolylineCurve ||
                            cv is ArcCurve ||
                            IsProtectedConicOrArcSpan(cv, preserveArcShapedCurves, preserveOtherRationalConics) ||
                            (cv is NurbsCurve n && n.SpanCount == 1 && (!convertToNonrational || !n.IsRational));

                        SpanConversionUtils.CurveEvaluator uniformEval = span =>
                        {
                            if (skipUniformCurve(span))
                                return (null, 0.0, "Skipped primitive, protected conic, or single-span Bezier.");

                            bool needCurv = HasNearbyPoint(g2Pts, span.PointAtStart, jointLookupTol) ||
                                            HasNearbyPoint(g2Pts, span.PointAtEnd, jointLookupTol);
                            var evalRes = ConvertToUniformCurveLogic.TryMakeUniform(
                                span, effUniformDegrees, true, distTol, true, needCurv,
                                convertToNonrational, uniformIncreaseSpans, 48);
                            if (evalRes.UniformCurve != null && span.IsClosed &&
                                HasClosedSeamHardKink(span, minKinkAngleDeg) &&
                                !HasClosedSeamHardKink(evalRes.UniformCurve, minKinkAngleDeg))
                            {
                                evalRes.UniformCurve.Dispose();
                                return (null, evalRes.Deviation, "Skipped periodic rebuild across intentional closed seam kink.");
                            }
                            return (evalRes.UniformCurve, evalRes.Deviation, evalRes.Log);
                        };

                        TryApplyContinuityGuardedSpanStep(
                            ref currentCurve, ref baselineRef, ref baselineTiers, ref anyGeometricChange,
                            inputCurve, distTol, docAbsTol,
                            c => ProcessSpans(
                                c, uniformEval, skipUniformCurve,
                                false, 0.0, distTol, minSegLen, 0.0, true, knotSplitMode).Curve,
                            uniformEval,
                            skipUniformCurve,
                            minSegLen);
                    }
                }
                finally
                {
                    preAnalyticSeed.Dispose();
                    analyticSeed.Dispose();
                    baselineRef?.Dispose();
                }
            }

            // FINAL STAGE: POLYLINE OUTPUT (merge contiguous lines when checked; explode all PolylineCurves when unchecked)
            using (BeginStage(4.0))
            {
            Curve plStageOut = doPolylineOutput
                ? PolylineOutputLogic.Execute(currentCurve, true)
                : ExplodePolylinesToLineSegments(currentCurve, docAbsTol);

            if (plStageOut != null && !ReferenceEquals(plStageOut, currentCurve))
            {
                Curve standalonePlOut = plStageOut.DuplicateCurve();
                plStageOut.Dispose();
                if (standalonePlOut != null && standalonePlOut.IsValid)
                {
                    currentCurve.Dispose();
                    currentCurve = standalonePlOut;
                }
                else
                {
                    standalonePlOut?.Dispose();
                }
            }

            if (hasStrictInputPlane && anyGeometricChange)
            {
                Curve planarCandidate = PlanarityLockUtils.EnforceStrictPlanarity(currentCurve.DuplicateCurve(), inputStrictPlane);
                if (planarCandidate != null && planarCandidate.IsValid &&
                    CurveMatchMath.GetMaximumDeviation(inputCurve, planarCandidate) <= distTol)
                {
                    currentCurve.Dispose();
                    currentCurve = planarCandidate;
                }
                else
                {
                    planarCandidate?.Dispose();
                }
            }

            int newSegs = (currentCurve is PolyCurve pcNew) ? pcNew.SegmentCount : 1;
            if (currentCurve is PolylineCurve) newSegs = 1;

            if (anyGeometricChange)
            {
                globalMaxDev = CurveMatchMath.GetMaximumDeviation(inputCurve, currentCurve);
            }

            CurveProgressScope.Report(1.0);
            return (currentCurve, originalSegs, newSegs, globalMaxDev);
            } // end Final stage progress scope
            }
            catch (OperationCanceledException)
            {
                currentCurve?.Dispose();
                return (null, originalSegs, 0, 0.0);
            }
        }

        private static void TryApplyContinuityGuardedSpanStep(
            ref Curve currentCurve,
            ref Curve baselineRef,
            ref ContinuityTiers baselineTiers,
            ref bool anyGeometricChange,
            Curve inputCurve,
            double distTol,
            double docAbsTol,
            Func<Curve, Curve> batchAction,
            SpanConversionUtils.CurveEvaluator singleSegEval,
            Func<Curve, bool> skipCheck,
            double minSegLen)
        {
            CurveProgressScope.ThrowIfAborted();
            Curve batchOut;
            using (CurveProgressScope.PushSubRange(0.0, 0.45))
            {
                batchOut = batchAction(currentCurve);
            }
            CurveProgressScope.Report(0.45);
            if (batchOut != null && !ReferenceEquals(batchOut, currentCurve))
            {
                Curve standaloneBatch = batchOut.DuplicateCurve();
                batchOut.Dispose();
                if (standaloneBatch != null && standaloneBatch.IsValid &&
                    CurveMatchMath.GetMaximumDeviation(inputCurve, standaloneBatch) <= distTol &&
                    MeetsContinuityBaseline(standaloneBatch, baselineRef, baselineTiers, docAbsTol))
                {
                    currentCurve.Dispose();
                    currentCurve = standaloneBatch;
                    baselineRef.Dispose();
                    baselineRef = currentCurve.DuplicateCurve();
                    baselineTiers = EvaluateContinuityTiers(baselineRef, docAbsTol);
                    anyGeometricChange = true;
                    return;
                }
                standaloneBatch?.Dispose();
            }

            if (currentCurve is PolyCurve pc && pc.SegmentCount >= 2)
            {
                int count = pc.SegmentCount;
                for (int s = 0; s < count; s++)
                {
                    CurveProgressScope.ThrowIfAborted();
                    CurveProgressScope.Report(0.45 + 0.55 * (s / (double)Math.Max(1, count)));
                    if (!(currentCurve is PolyCurve curPc) || curPc.SegmentCount != count)
                        break;

                    Curve seg = curPc.SegmentCurve(s)?.DuplicateCurve();
                    if (seg == null) continue;
                    if (skipCheck(seg))
                    {
                        seg.Dispose();
                        continue;
                    }

                    var eval = singleSegEval(seg);
                    seg.Dispose();

                    if (eval.Converted == null || !eval.Converted.IsValid || eval.Converted.GetLength() < minSegLen)
                    {
                        eval.Converted?.Dispose();
                        continue;
                    }

                    PolyCurve trialPc = ReplacePolyCurveSegment(curPc, s, eval.Converted, docAbsTol);
                    eval.Converted.Dispose();
                    if (trialPc == null) continue;

                    if (CurveMatchMath.GetMaximumDeviation(inputCurve, trialPc) <= distTol &&
                        MeetsContinuityBaseline(trialPc, baselineRef, baselineTiers, docAbsTol))
                    {
                        currentCurve.Dispose();
                        currentCurve = trialPc;
                        baselineRef.Dispose();
                        baselineRef = currentCurve.DuplicateCurve();
                        baselineTiers = EvaluateContinuityTiers(baselineRef, docAbsTol);
                        anyGeometricChange = true;
                    }
                    else
                    {
                        trialPc.Dispose();
                    }
                }
            }
        }

        private static PolyCurve ReplacePolyCurveSegment(PolyCurve sourcePc, int replaceIdx, Curve replacement, double docAbsTol)
        {
            if (sourcePc == null || replacement == null || !replacement.IsValid)
                return null;

            var newPc = new PolyCurve();
            int count = sourcePc.SegmentCount;
            for (int i = 0; i < count; i++)
            {
                if (i == replaceIdx)
                {
                    if (!AppendSegmentSafe(newPc, replacement))
                    {
                        newPc.Dispose();
                        return null;
                    }
                }
                else
                {
                    Curve s = sourcePc.SegmentCurve(i)?.DuplicateCurve();
                    if (s == null || !AppendSegmentSafe(newPc, s))
                    {
                        s?.Dispose();
                        newPc.Dispose();
                        return null;
                    }
                    s.Dispose();
                }
            }

            newPc.RemoveNesting();
            if (sourcePc.IsClosed && !newPc.IsClosed)
                newPc.MakeClosed(Math.Max(docAbsTol * 2.1, 1e-5));

            if (!newPc.IsValid)
            {
                newPc.Dispose();
                return null;
            }
            return newPc;
        }

        private static bool AppendSegmentSafe(PolyCurve pc, Curve seg)
        {
            if (pc == null || seg == null || !seg.IsValid) return false;
            if (pc.AppendSegment(seg)) return true;
            return pc.Append(seg);
        }

        private static bool IsProtectedConicOrArcSpan(
            Curve span,
            bool preserveArcShapedCurves,
            bool preserveOtherRationalConics)
        {
            if (span == null || span is LineCurve || span is PolylineCurve)
                return false;

            if (span is ArcCurve)
                return true;

            if (preserveArcShapedCurves && span.IsArc(RhinoMath.ZeroTolerance))
                return true;

            if (preserveOtherRationalConics &&
                span is NurbsCurve nc &&
                nc.IsRational &&
                !span.IsArc(RhinoMath.ZeroTolerance) &&
                ConvertToBezierLogic.IsRationalConic(nc))
            {
                return true;
            }

            return false;
        }

        private static int GetMaxBezierDegree(Curve crv, bool requireNonRational = true)
        {
            if (crv == null) return 0;
            int maxDeg = 0;
            if (crv is PolyCurve pc)
            {
                for (int i = 0; i < pc.SegmentCount; i++)
                {
                    Curve s = pc.SegmentCurve(i);
                    if (s is NurbsCurve snc && snc.SpanCount == 1 && (!requireNonRational || !snc.IsRational) && snc.Degree > maxDeg)
                        maxDeg = snc.Degree;
                }
            }
            else if (crv is NurbsCurve nc && nc.SpanCount == 1 && (!requireNonRational || !nc.IsRational))
            {
                maxDeg = nc.Degree;
            }
            return maxDeg;
        }

        private static bool CurvesIdentical(Curve a, Curve b)
        {
            if (ReferenceEquals(a, b)) return true;
            if (a == null || b == null) return false;
            if (a.GetType() != b.GetType()) return false;
            return CurveMatchMath.GetMaximumDeviation(a, b) <= RhinoMath.ZeroTolerance;
        }

        private static ContinuityTiers EvaluateContinuityTiers(Curve crv, double docAbsTol)
        {
            var tiers = new ContinuityTiers();
            if (crv == null) return tiers;

            double posTol = Math.Max(0.1 * docAbsTol, 1e-6);
            double angTol = MatchCrvOptions.DefaultAngleTolDeg;
            double curvTol = MatchCrvOptions.DefaultCurvatureMagTolPct;

            void RecordPair(Curve cB, double tB, Curve cA, double tA)
            {
                int lvl = ClassifyCappedJointLevel(cB, tB, cA, tA, posTol, angTol, curvTol);
                if (lvl < 0) tiers.Gap++;
                else if (lvl == 0) tiers.G0++;
                else if (lvl == 1) tiers.G1++;
                else if (lvl == 2) tiers.G2++;
                else tiers.G3Plus++;
            }

            if (crv is PolylineCurve plc)
            {
                tiers.G0 += Math.Max(0, plc.PointCount - 2);
                if (plc.IsClosed && plc.PointCount >= 3)
                {
                    using (var lLast = new LineCurve(plc.Point(plc.PointCount - 2), plc.Point(plc.PointCount - 1)))
                    using (var lFirst = new LineCurve(plc.Point(0), plc.Point(1)))
                    {
                        RecordPair(lLast, lLast.Domain.T1, lFirst, lFirst.Domain.T0);
                    }
                }
                return tiers;
            }

            if (crv is PolyCurve pc)
            {
                int count = pc.SegmentCount;
                for (int i = 1; i < count; i++)
                {
                    Curve segB = pc.SegmentCurve(i - 1);
                    Curve segA = pc.SegmentCurve(i);
                    RecordPair(segB, segB.Domain.T1, segA, segA.Domain.T0);
                }

                if (pc.IsClosed && count >= 2)
                {
                    Curve lastSeg = pc.SegmentCurve(count - 1);
                    Curve firstSeg = pc.SegmentCurve(0);
                    RecordPair(lastSeg, lastSeg.Domain.T1, firstSeg, firstSeg.Domain.T0);
                }
                else if (pc.IsClosed && count == 1)
                {
                    Curve onlySeg = pc.SegmentCurve(0);
                    RecordPair(onlySeg, onlySeg.Domain.T1, onlySeg, onlySeg.Domain.T0);
                }

                for (int i = 0; i < count; i++)
                {
                    Curve seg = pc.SegmentCurve(i);
                    if (seg is PolylineCurve subPlc)
                    {
                        tiers.G0 += Math.Max(0, subPlc.PointCount - 2);
                    }
                    else if (seg != null && !(seg is LineCurve) && !(seg is ArcCurve))
                    {
                        NurbsCurve nc = seg as NurbsCurve ?? seg.ToNurbsCurve();
                        bool ownsNc = nc != null && !ReferenceEquals(nc, seg);
                        try
                        {
                            double[] spans = nc?.SpanVector();
                            if (spans != null && spans.Length > 2)
                            {
                                for (int k = 1; k < spans.Length - 1; k++)
                                    RecordPair(nc, spans[k], nc, spans[k]);
                            }
                        }
                        finally
                        {
                            if (ownsNc) nc.Dispose();
                        }
                    }
                }
                return tiers;
            }

            if (!(crv is LineCurve) && !(crv is ArcCurve))
            {
                NurbsCurve nc = crv as NurbsCurve ?? crv.ToNurbsCurve();
                bool ownsNc = nc != null && !ReferenceEquals(nc, crv);
                try
                {
                    double[] spans = nc?.SpanVector();
                    if (spans != null && spans.Length > 2)
                    {
                        for (int k = 1; k < spans.Length - 1; k++)
                            RecordPair(nc, spans[k], nc, spans[k]);
                    }
                }
                finally
                {
                    if (ownsNc) nc.Dispose();
                }
            }

            if (crv.IsClosed)
            {
                RecordPair(crv, crv.Domain.Max, crv, crv.Domain.Min);
            }

            return tiers;
        }

        private static int ClassifyCappedJointLevel(Curve cB, double tB, Curve cA, double tA, double posTol, double angTol, double curvTol)
        {
            if (cB == null || cA == null) return -1;

            NurbsCurve ncB = cB as NurbsCurve ?? cB.ToNurbsCurve();
            NurbsCurve ncA = cA as NurbsCurve ?? cA.ToNurbsCurve();
            bool ownsB = ncB != null && !ReferenceEquals(ncB, cB);
            bool ownsA = ncA != null && !ReferenceEquals(ncA, cA);

            try
            {
                if (ncB == null || ncA == null) return -1;

                if (ContinuityUtils.IsGInfinity(ncA, tA, CurveEvaluationSide.Above, ncB, tB, CurveEvaluationSide.Below, angTol))
                    return 3;

                var vB = ContinuityUtils.GetContinuityVectorsAt(ncB, tB, CurveEvaluationSide.Below);
                var vA = ContinuityUtils.GetContinuityVectorsAt(ncA, tA, CurveEvaluationSide.Above);
                int? level = ContinuityUtils.GetContinuityLevel(vB, vA, posTol, angTol, angTol, curvTol);

                int result = level.HasValue ? Math.Min(3, level.Value) : -1;
                if (ReferenceEquals(cB, cA) && !vB.Tangent.IsTiny() && !vA.Tangent.IsTiny() &&
                    Math.Abs(tB - tA) <= 1e-12 * Math.Max(1.0, Math.Abs(tB)))
                {
                    int floorLvl = GetInteriorKnotParametricFloor(ncB, tB);
                    if (floorLvl > result) result = floorLvl;
                }
                return result;
            }
            finally
            {
                if (ownsB) ncB.Dispose();
                if (ownsA) ncA.Dispose();
            }
        }

        private static int GetInteriorKnotParametricFloor(NurbsCurve nc, double t)
        {
            if (nc == null) return -1;
            double tTol = 1e-12 * Math.Max(1.0, Math.Abs(t));
            int mult = 0;
            for (int i = nc.Degree; i < nc.Knots.Count - nc.Degree; i++)
            {
                if (Math.Abs(nc.Knots[i] - t) <= tTol)
                    mult++;
            }
            return mult > 0 ? Math.Min(3, Math.Max(0, nc.Degree - mult)) : -1;
        }

        private static int CountPrimitiveSegments(Curve crv)
        {
            if (crv == null) return 0;
            if (crv is LineCurve || crv is PolylineCurve || crv is ArcCurve) return 1;
            if (crv is PolyCurve pc)
            {
                int count = 0;
                for (int i = 0; i < pc.SegmentCount; i++)
                {
                    Curve s = pc.SegmentCurve(i);
                    if (s is LineCurve || s is PolylineCurve || s is ArcCurve)
                        count++;
                }
                return count;
            }
            return 0;
        }

        private static int CountArcCurves(Curve crv)
        {
            if (crv == null) return 0;
            if (crv is ArcCurve) return 1;
            if (crv is PolyCurve pc)
            {
                int count = 0;
                for (int i = 0; i < pc.SegmentCount; i++)
                {
                    if (pc.SegmentCurve(i) is ArcCurve)
                        count++;
                }
                return count;
            }
            return 0;
        }

        private static int CountRationalNurbsArcs(Curve crv)
        {
            if (crv == null) return 0;
            if (crv is PolyCurve pc)
            {
                int count = 0;
                for (int i = 0; i < pc.SegmentCount; i++)
                {
                    Curve s = pc.SegmentCurve(i);
                    if (s is NurbsCurve snc && snc.IsRational && snc.IsArc(RhinoMath.ZeroTolerance))
                        count++;
                }
                return count;
            }
            if (crv is NurbsCurve nc && nc.IsRational && nc.IsArc(RhinoMath.ZeroTolerance))
                return 1;
            return 0;
        }

        private static bool ProbeHasConvertibleAtomicSpan(
            Curve seg,
            SpanConversionUtils.CurveEvaluator evaluator,
            bool tolByRatio,
            double tolRatio,
            double devTol,
            bool onlySplitAtFullyMultipleKnots,
            double minKinkAngleDeg)
        {
            bool ok = TryProbePolySegment(
                seg, evaluator, tolByRatio, tolRatio, devTol,
                onlySplitAtFullyMultipleKnots, minKinkAngleDeg,
                out Curve cached, out _);
            cached?.Dispose();
            return ok;
        }

        private static bool TryProbePolySegment(
            Curve seg,
            SpanConversionUtils.CurveEvaluator evaluator,
            bool tolByRatio,
            double tolRatio,
            double devTol,
            bool onlySplitAtFullyMultipleKnots,
            double minKinkAngleDeg,
            out Curve cachedSingleConverted,
            out double cachedSingleDev)
        {
            cachedSingleConverted = null;
            cachedSingleDev = 0.0;
            if (seg == null) return false;

            bool enforceMinKink = minKinkAngleDeg >= 0.0;
            NurbsCurve nc = seg as NurbsCurve ?? seg.ToNurbsCurve();
            if (nc == null) return false;
            bool ownsNc = !ReferenceEquals(nc, seg);

            try
            {
                if (nc.SpanCount <= 1)
                {
                    var singleEval = evaluator(seg);
                    if (singleEval.Converted != null &&
                        SpanConversionUtils.IsWithinDeviationTolerance(seg, singleEval.Converted, singleEval.Deviation, tolByRatio, tolRatio, devTol))
                    {
                        cachedSingleConverted = ReferenceEquals(singleEval.Converted, seg)
                            ? singleEval.Converted.DuplicateCurve()
                            : singleEval.Converted;
                        cachedSingleDev = singleEval.Deviation;
                        return true;
                    }
                    if (singleEval.Converted != null && !ReferenceEquals(singleEval.Converted, seg))
                        singleEval.Converted.Dispose();
                    return false;
                }

                List<double> tNodes = new List<double> { nc.Domain.Min };
                for (int k = nc.Degree; k < nc.Knots.Count - nc.Degree; k++)
                {
                    double t = nc.Knots[k];
                    if (tNodes.Contains(t)) continue;

                    if (onlySplitAtFullyMultipleKnots && nc.Knots.KnotMultiplicity(k) < nc.Degree)
                    {
                        if (!enforceMinKink || !SpanConversionUtils.IsHardKinkAtParameter(nc, t, minKinkAngleDeg))
                            continue;
                    }
                    tNodes.Add(t);
                }
                if (!tNodes.Contains(nc.Domain.Max))
                    tNodes.Add(nc.Domain.Max);

                if (tNodes.Count <= 2)
                {
                    var wholeEval = evaluator(seg);
                    if (wholeEval.Converted != null &&
                        SpanConversionUtils.IsWithinDeviationTolerance(seg, wholeEval.Converted, wholeEval.Deviation, tolByRatio, tolRatio, devTol))
                    {
                        cachedSingleConverted = ReferenceEquals(wholeEval.Converted, seg)
                            ? wholeEval.Converted.DuplicateCurve()
                            : wholeEval.Converted;
                        cachedSingleDev = wholeEval.Deviation;
                        return true;
                    }
                    if (wholeEval.Converted != null && !ReferenceEquals(wholeEval.Converted, seg))
                        wholeEval.Converted.Dispose();
                    return false;
                }

                for (int i = 0; i < tNodes.Count - 1; i++)
                {
                    Curve sub = nc.Trim(new Interval(tNodes[i], tNodes[i + 1]));
                    if (sub == null) continue;

                    var subEval = evaluator(sub);
                    bool subOk = subEval.Converted != null &&
                                 SpanConversionUtils.IsWithinDeviationTolerance(sub, subEval.Converted, subEval.Deviation, tolByRatio, tolRatio, devTol);
                    if (subEval.Converted != null && !ReferenceEquals(subEval.Converted, sub) && !ReferenceEquals(subEval.Converted, nc))
                        subEval.Converted.Dispose();
                    sub.Dispose();

                    if (subOk) return true;
                }

                return false;
            }
            finally
            {
                if (ownsNc) nc.Dispose();
            }
        }

        private static List<(int StartIdx, int Count)> CollectConvertiblePolyCurveRuns(
            PolyCurve pc,
            SpanConversionUtils.CurveEvaluator evaluator,
            Func<Curve, bool> skipCheck,
            bool tolByRatio,
            double tolRatio,
            double devTol,
            bool onlySplitAtFullyMultipleKnots,
            int batchSplitGuardMode,
            double docAbsTol,
            double minKinkAngleDeg)
        {
            var runs = new List<(int StartIdx, int Count)>();
            if (pc == null) return runs;

            int runStart = -1;
            Curve prevSeg = null;

            try
            {
                for (int i = 0; i < pc.SegmentCount; i++)
                {
                    Curve seg = pc.SegmentCurve(i)?.DuplicateCurve();
                    if (seg == null) continue;

                    bool canUse = !skipCheck(seg) &&
                                  ProbeHasConvertibleAtomicSpan(seg, evaluator, tolByRatio, tolRatio, devTol, onlySplitAtFullyMultipleKnots, minKinkAngleDeg);

                    if (!canUse)
                    {
                        if (runStart >= 0)
                        {
                            runs.Add((runStart, i - runStart));
                            runStart = -1;
                        }
                        prevSeg?.Dispose();
                        prevSeg = null;
                        seg.Dispose();
                    }
                    else
                    {
                        if (runStart >= 0 && prevSeg != null &&
                            ShouldBreakPolyCurveBatch(prevSeg, seg, batchSplitGuardMode, docAbsTol, minKinkAngleDeg))
                        {
                            runs.Add((runStart, i - runStart));
                            runStart = i;
                        }
                        else if (runStart < 0)
                        {
                            runStart = i;
                        }

                        prevSeg?.Dispose();
                        prevSeg = seg;
                    }
                }

                if (runStart >= 0)
                    runs.Add((runStart, pc.SegmentCount - runStart));
            }
            finally
            {
                prevSeg?.Dispose();
            }

            return runs;
        }

        private static PolyCurve ExtractPolyCurveSubRange(PolyCurve sourcePc, int startIdx, int count)
        {
            if (sourcePc == null || count <= 0 || startIdx < 0 || startIdx + count > sourcePc.SegmentCount)
                return null;

            var subPc = new PolyCurve();
            for (int i = 0; i < count; i++)
            {
                Curve s = sourcePc.SegmentCurve(startIdx + i)?.DuplicateCurve();
                if (s == null || !AppendSegmentSafe(subPc, s))
                {
                    s?.Dispose();
                    subPc.Dispose();
                    return null;
                }
                s.Dispose();
            }
            return subPc.IsValid ? subPc : null;
        }

        private static PolyCurve ReplacePolyCurveSubRange(
            PolyCurve sourcePc, int startIdx, int removeCount, Curve replacement, double docAbsTol, out int insertedCount)
        {
            insertedCount = 0;
            if (sourcePc == null || replacement == null || !replacement.IsValid)
                return null;

            var newPc = new PolyCurve();
            int total = sourcePc.SegmentCount;

            for (int i = 0; i < startIdx; i++)
            {
                Curve s = sourcePc.SegmentCurve(i)?.DuplicateCurve();
                if (s == null || !AppendSegmentSafe(newPc, s))
                {
                    s?.Dispose();
                    newPc.Dispose();
                    return null;
                }
                s.Dispose();
            }

            if (replacement is PolyCurve repPc)
            {
                for (int k = 0; k < repPc.SegmentCount; k++)
                {
                    Curve rs = repPc.SegmentCurve(k)?.DuplicateCurve();
                    if (rs == null || !AppendSegmentSafe(newPc, rs))
                    {
                        rs?.Dispose();
                        newPc.Dispose();
                        return null;
                    }
                    rs.Dispose();
                    insertedCount++;
                }
            }
            else
            {
                if (!AppendSegmentSafe(newPc, replacement))
                {
                    newPc.Dispose();
                    return null;
                }
                insertedCount = 1;
            }

            for (int i = startIdx + removeCount; i < total; i++)
            {
                Curve s = sourcePc.SegmentCurve(i)?.DuplicateCurve();
                if (s == null || !AppendSegmentSafe(newPc, s))
                {
                    s?.Dispose();
                    newPc.Dispose();
                    return null;
                }
                s.Dispose();
            }

            newPc.RemoveNesting();
            if (sourcePc.IsClosed && !newPc.IsClosed)
                newPc.MakeClosed(Math.Max(docAbsTol * 2.1, 1e-5));

            if (!newPc.IsValid)
            {
                newPc.Dispose();
                return null;
            }
            return newPc;
        }

        private static List<(Point3d Pt, int Level)> CollectJointLocationsAndLevels(Curve crv, double docAbsTol)
        {
            var list = new List<(Point3d Pt, int Level)>();
            if (crv == null) return list;

            double posTol = Math.Max(0.1 * docAbsTol, 1e-6);
            double angTol = MatchCrvOptions.DefaultAngleTolDeg;
            double curvTol = MatchCrvOptions.DefaultCurvatureMagTolPct;

            void AddJoin(Curve cB, double tB, Curve cA, double tA)
            {
                int lvl = ClassifyCappedJointLevel(cB, tB, cA, tA, posTol, angTol, curvTol);
                Point3d pt = 0.5 * (cB.PointAt(tB) + cA.PointAt(tA));
                list.Add((pt, lvl));
            }

            if (crv is PolylineCurve plc)
            {
                for (int k = 1; k < plc.PointCount - 1; k++)
                    list.Add((plc.Point(k), 0));

                if (plc.IsClosed && plc.PointCount >= 3)
                {
                    using (var lLast = new LineCurve(plc.Point(plc.PointCount - 2), plc.Point(plc.PointCount - 1)))
                    using (var lFirst = new LineCurve(plc.Point(0), plc.Point(1)))
                    {
                        AddJoin(lLast, lLast.Domain.T1, lFirst, lFirst.Domain.T0);
                    }
                }
                return list;
            }

            if (crv is PolyCurve pc)
            {
                int count = pc.SegmentCount;
                for (int i = 1; i < count; i++)
                {
                    Curve sB = pc.SegmentCurve(i - 1);
                    Curve sA = pc.SegmentCurve(i);
                    AddJoin(sB, sB.Domain.T1, sA, sA.Domain.T0);
                }

                if (pc.IsClosed && count >= 2)
                {
                    Curve sLast = pc.SegmentCurve(count - 1);
                    Curve sFirst = pc.SegmentCurve(0);
                    AddJoin(sLast, sLast.Domain.T1, sFirst, sFirst.Domain.T0);
                }
                else if (pc.IsClosed && count == 1)
                {
                    Curve sOnly = pc.SegmentCurve(0);
                    AddJoin(sOnly, sOnly.Domain.T1, sOnly, sOnly.Domain.T0);
                }

                for (int i = 0; i < count; i++)
                {
                    Curve seg = pc.SegmentCurve(i);
                    if (seg is PolylineCurve subPlc)
                    {
                        for (int k = 1; k < subPlc.PointCount - 1; k++)
                            list.Add((subPlc.Point(k), 0));
                    }
                    else if (seg != null && !(seg is LineCurve) && !(seg is ArcCurve))
                    {
                        NurbsCurve nc = seg as NurbsCurve ?? seg.ToNurbsCurve();
                        bool ownsNc = nc != null && !ReferenceEquals(nc, seg);
                        try
                        {
                            double[] spans = nc?.SpanVector();
                            if (spans != null && spans.Length > 2)
                            {
                                for (int k = 1; k < spans.Length - 1; k++)
                                    AddJoin(nc, spans[k], nc, spans[k]);
                            }
                        }
                        finally
                        {
                            if (ownsNc) nc.Dispose();
                        }
                    }
                }
                return list;
            }

            if (!(crv is LineCurve) && !(crv is ArcCurve))
            {
                NurbsCurve nc = crv as NurbsCurve ?? crv.ToNurbsCurve();
                bool ownsNc = nc != null && !ReferenceEquals(nc, crv);
                try
                {
                    double[] spans = nc?.SpanVector();
                    if (spans != null && spans.Length > 2)
                    {
                        for (int k = 1; k < spans.Length - 1; k++)
                            AddJoin(nc, spans[k], nc, spans[k]);
                    }
                }
                finally
                {
                    if (ownsNc) nc.Dispose();
                }
            }

            if (crv.IsClosed)
                AddJoin(crv, crv.Domain.Max, crv, crv.Domain.Min);

            return list;
        }

        private static bool MeetsContinuityBaseline(Curve candidate, Curve baselineRef, ContinuityTiers baselineTiers, double docAbsTol)
        {
            if (candidate == null || !candidate.IsValid) return false;

            ContinuityTiers candTiers = EvaluateContinuityTiers(candidate, docAbsTol);
            if (candTiers.Gap > baselineTiers.Gap) return false;
            if (candTiers.BelowG1 > baselineTiers.BelowG1) return false;
            if (candTiers.BelowG2 > baselineTiers.BelowG2) return false;
            if (candTiers.BelowG3 > baselineTiers.BelowG3) return false;

            if (baselineRef != null)
            {
                var candJoints = CollectJointLocationsAndLevels(candidate, docAbsTol);
                var baseJoints = CollectJointLocationsAndLevels(baselineRef, docAbsTol);
                double matchTol = Math.Max(10.0 * docAbsTol, 1e-3);

                for (int i = 0; i < candJoints.Count; i++)
                {
                    var cj = candJoints[i];
                    if (cj.Level >= 3) continue;

                    bool foundNearbyBase = false;
                    int minNearbyBaseLvl = int.MaxValue;
                    for (int j = 0; j < baseJoints.Count; j++)
                    {
                        if (cj.Pt.DistanceTo(baseJoints[j].Pt) <= matchTol)
                        {
                            foundNearbyBase = true;
                            if (baseJoints[j].Level < minNearbyBaseLvl)
                                minNearbyBaseLvl = baseJoints[j].Level;
                        }
                    }

                    // Reject if every baseline joint at this spatial location had strictly higher continuity
                    if (foundNearbyBase && cj.Level < minNearbyBaseLvl)
                        return false;
                }
            }

            return true;
        }

        private static Curve ExplodePolylinesToLineSegments(Curve curve, double docAbsTol)
        {
            if (curve == null) return null;

            if (curve is PolylineCurve topPlc)
            {
                if (topPlc.PointCount < 2) return curve;

                var lineSegs = new List<LineCurve>(topPlc.PointCount - 1);
                for (int i = 0; i < topPlc.PointCount - 1; i++)
                {
                    Point3d p0 = topPlc.Point(i);
                    Point3d p1 = topPlc.Point(i + 1);
                    if (p0.DistanceTo(p1) > RhinoMath.ZeroTolerance)
                        lineSegs.Add(new LineCurve(p0, p1));
                }

                if (lineSegs.Count == 0) return curve;
                if (lineSegs.Count == 1) return lineSegs[0];

                var outPc = new PolyCurve();
                foreach (var lc in lineSegs)
                {
                    AppendSegmentSafe(outPc, lc);
                    lc.Dispose();
                }

                outPc.RemoveNesting();
                if (topPlc.IsClosed && !outPc.IsClosed)
                    outPc.MakeClosed(Math.Max(docAbsTol * 2.1, 1e-5));

                return outPc.IsValid ? (Curve)outPc : curve;
            }

            if (curve is PolyCurve pc)
            {
                var flat = (PolyCurve)pc.DuplicateCurve();
                flat.RemoveNesting();

                var newPc = new PolyCurve();
                bool modified = false;

                try
                {
                    for (int i = 0; i < flat.SegmentCount; i++)
                    {
                        Curve seg = flat.SegmentCurve(i)?.DuplicateCurve();
                        if (seg == null) continue;

                        if (seg is PolylineCurve subPlc && subPlc.PointCount >= 2)
                        {
                            modified = true;
                            for (int j = 0; j < subPlc.PointCount - 1; j++)
                            {
                                Point3d p0 = subPlc.Point(j);
                                Point3d p1 = subPlc.Point(j + 1);
                                if (p0.DistanceTo(p1) > RhinoMath.ZeroTolerance)
                                {
                                    using (var lc = new LineCurve(p0, p1))
                                    {
                                        AppendSegmentSafe(newPc, lc);
                                    }
                                }
                            }
                            seg.Dispose();
                        }
                        else if (seg is PolyCurve)
                        {
                            Curve explodedSub = ExplodePolylinesToLineSegments(seg, docAbsTol);
                            if (!ReferenceEquals(explodedSub, seg))
                            {
                                modified = true;
                                seg.Dispose();
                            }

                            if (explodedSub is PolyCurve expPc)
                            {
                                for (int k = 0; k < expPc.SegmentCount; k++)
                                {
                                    Curve child = expPc.SegmentCurve(k)?.DuplicateCurve();
                                    if (child != null)
                                    {
                                        AppendSegmentSafe(newPc, child);
                                        child.Dispose();
                                    }
                                }
                            }
                            else if (explodedSub != null)
                            {
                                AppendSegmentSafe(newPc, explodedSub);
                            }
                            explodedSub?.Dispose();
                        }
                        else
                        {
                            AppendSegmentSafe(newPc, seg);
                            seg.Dispose();
                        }
                    }
                }
                finally
                {
                    flat.Dispose();
                }

                if (!modified)
                {
                    newPc.Dispose();
                    return curve;
                }

                newPc.RemoveNesting();

                if (newPc.SegmentCount == 1)
                {
                    Curve single = newPc.SegmentCurve(0)?.DuplicateCurve();
                    newPc.Dispose();
                    return single ?? curve;
                }

                if (pc.IsClosed && !newPc.IsClosed)
                    newPc.MakeClosed(Math.Max(docAbsTol * 2.1, 1e-5));

                return newPc.IsValid ? (Curve)newPc : curve;
            }

            return curve;
        }

        private static bool ShouldBreakPolyCurveBatch(Curve prevSeg, Curve nextSeg, int splitGuardMode, double docAbsTol, double minKinkAngleDeg)
        {
            if (prevSeg == null || nextSeg == null) return true;

            var vPrev = ContinuityUtils.GetContinuityVectorsAt(prevSeg, prevSeg.Domain.T1, CurveEvaluationSide.Below);
            var vNext = ContinuityUtils.GetContinuityVectorsAt(nextSeg, nextSeg.Domain.T0, CurveEvaluationSide.Above);
            if (vPrev.Tangent.IsTiny() || vNext.Tangent.IsTiny()) return true;

            double angDeg = RhinoMath.ToDegrees(Vector3d.VectorAngle(vPrev.Tangent, vNext.Tangent));
            if (angDeg >= minKinkAngleDeg) return true;

            if (splitGuardMode <= 0) return false;

            int? level = ContinuityUtils.GetContinuityLevel(
                vNext, vPrev, 0.1 * docAbsTol,
                MatchCrvOptions.DefaultAngleTolDeg,
                MatchCrvOptions.DefaultAngleTolDeg,
                MatchCrvOptions.DefaultCurvatureMagTolPct);
            int curLevel = level ?? 0;

            if (splitGuardMode == 1 && curLevel < 1) return true;
            if (splitGuardMode == 2 && curLevel < 2) return true;
            return false;
        }

        private static Curve TryExtractMatchingInputSubCurve(Curve inputCurve, Curve span, double distTol)
        {
            if (inputCurve == null || span == null || span.IsClosed)
                return null;

            Point3d pS = span.PointAtStart;
            Point3d pE = span.PointAtEnd;
            Point3d pMid = span.PointAt(span.Domain.Mid);
            double spanLen = span.GetLength();
            if (spanLen <= RhinoMath.ZeroTolerance)
                return null;

            double endTol = Math.Max(distTol * 1.25, 1e-4);

            if (!inputCurve.IsClosed)
            {
                if (!inputCurve.ClosestPoint(pS, out double tS) ||
                    !inputCurve.ClosestPoint(pE, out double tE) ||
                    inputCurve.PointAt(tS).DistanceTo(pS) > endTol ||
                    inputCurve.PointAt(tE).DistanceTo(pE) > endTol ||
                    Math.Abs(tS - tE) <= RhinoMath.ZeroTolerance)
                {
                    return null;
                }

                Curve sub = tS < tE ? inputCurve.Trim(tS, tE) : inputCurve.Trim(tE, tS);
                if (sub == null || !sub.IsValid)
                {
                    sub?.Dispose();
                    return null;
                }
                if (tS > tE) sub.Reverse();

                if (Math.Abs(sub.GetLength() - spanLen) <= 0.20 * spanLen &&
                    CurveMatchMath.GetMaximumDeviation(sub, span) <= Math.Max(distTol * 1.5, 1e-3))
                {
                    return sub;
                }
                sub.Dispose();
                return null;
            }
            else
            {
                Curve shifted = inputCurve.DuplicateCurve();
                if (shifted == null) return null;

                try
                {
                    if (!shifted.ClosestPoint(pS, out double tS) ||
                        shifted.PointAt(tS).DistanceTo(pS) > endTol)
                    {
                        return null;
                    }

                    if (Math.Abs(tS - shifted.Domain.T0) > RhinoMath.ZeroTolerance &&
                        Math.Abs(tS - shifted.Domain.T1) > RhinoMath.ZeroTolerance)
                    {
                        if (!shifted.ChangeClosedCurveSeam(tS))
                            return null;
                    }

                    if (!shifted.ClosestPoint(pE, out double tE) ||
                        shifted.PointAt(tE).DistanceTo(pE) > endTol)
                    {
                        return null;
                    }

                    Interval dom = shifted.Domain;
                    Curve cFwd = (tE > dom.T0 + RhinoMath.ZeroTolerance && tE < dom.T1 - RhinoMath.ZeroTolerance)
                        ? shifted.Trim(dom.T0, tE)
                        : null;
                    Curve cBwd = (tE > dom.T0 + RhinoMath.ZeroTolerance && tE < dom.T1 - RhinoMath.ZeroTolerance)
                        ? shifted.Trim(tE, dom.T1)
                        : null;
                    cBwd?.Reverse();

                    Curve best = null;
                    double dFwd = (cFwd != null && cFwd.IsValid) ? cFwd.PointAt(cFwd.Domain.Mid).DistanceTo(pMid) : double.MaxValue;
                    double dBwd = (cBwd != null && cBwd.IsValid) ? cBwd.PointAt(cBwd.Domain.Mid).DistanceTo(pMid) : double.MaxValue;

                    if (dFwd <= dBwd && cFwd != null)
                    {
                        best = cFwd;
                        cFwd = null;
                    }
                    else if (cBwd != null)
                    {
                        best = cBwd;
                        cBwd = null;
                    }

                    cFwd?.Dispose();
                    cBwd?.Dispose();

                    if (best != null &&
                        Math.Abs(best.GetLength() - spanLen) <= 0.20 * spanLen &&
                        CurveMatchMath.GetMaximumDeviation(best, span) <= Math.Max(distTol * 1.5, 1e-3))
                    {
                        return best;
                    }

                    best?.Dispose();
                    return null;
                }
                finally
                {
                    shifted.Dispose();
                }
            }
        }

        private static List<Point3d> CollectHighContinuityPoints(Curve curve, double docAbsTol, int minLevel = 2)
        {
            var pts = new List<Point3d>();
            if (curve == null) return pts;

            double posTol = Math.Max(0.1 * docAbsTol, 1e-6);
            double angTol = MatchCrvOptions.DefaultAngleTolDeg;
            double curvTol = MatchCrvOptions.DefaultCurvatureMagTolPct;

            void CheckPair(Curve cB, double tB, Curve cA, double tA)
            {
                NurbsCurve ncB = cB as NurbsCurve ?? cB.ToNurbsCurve();
                NurbsCurve ncA = cA as NurbsCurve ?? cA.ToNurbsCurve();
                bool ownsB = ncB != null && !ReferenceEquals(ncB, cB);
                bool ownsA = ncA != null && !ReferenceEquals(ncA, cA);
                try
                {
                    if (ncB == null || ncA == null) return;
                    if (ContinuityUtils.IsGInfinity(ncA, tA, CurveEvaluationSide.Above, ncB, tB, CurveEvaluationSide.Below, angTol))
                    {
                        pts.Add(ncA.PointAt(tA));
                        return;
                    }
                    var vB = ContinuityUtils.GetContinuityVectorsAt(ncB, tB, CurveEvaluationSide.Below);
                    var vA = ContinuityUtils.GetContinuityVectorsAt(ncA, tA, CurveEvaluationSide.Above);
                    int? lvl = ContinuityUtils.GetContinuityLevel(vB, vA, posTol, angTol, angTol, curvTol);
                    if (lvl.HasValue && lvl.Value >= minLevel)
                        pts.Add(0.5 * (vB.Pt + vA.Pt));
                }
                finally
                {
                    if (ownsB) ncB.Dispose();
                    if (ownsA) ncA.Dispose();
                }
            }

            if (curve is PolyCurve pc)
            {
                int count = pc.SegmentCount;
                for (int i = 1; i < count; i++)
                {
                    Curve sB = pc.SegmentCurve(i - 1);
                    Curve sA = pc.SegmentCurve(i);
                    CheckPair(sB, sB.Domain.T1, sA, sA.Domain.T0);
                }
                if (pc.IsClosed && count >= 2)
                {
                    Curve sLast = pc.SegmentCurve(count - 1);
                    Curve sFirst = pc.SegmentCurve(0);
                    CheckPair(sLast, sLast.Domain.T1, sFirst, sFirst.Domain.T0);
                }
                else if (pc.IsClosed && count == 1)
                {
                    Curve sOnly = pc.SegmentCurve(0);
                    CheckPair(sOnly, sOnly.Domain.T1, sOnly, sOnly.Domain.T0);
                }
            }
            else if (curve.IsClosed)
            {
                CheckPair(curve, curve.Domain.Max, curve, curve.Domain.Min);
            }

            return pts;
        }

        private static bool HasNearbyPoint(List<Point3d> pts, Point3d target, double tol)
        {
            for (int i = 0; i < pts.Count; i++)
            {
                if (pts[i].DistanceTo(target) <= tol)
                    return true;
            }
            return false;
        }

        private static bool HasClosedSeamHardKink(Curve crv, double minKinkAngleDeg)
        {
            if (crv == null || !crv.IsClosed || minKinkAngleDeg < 0.0) return false;

            var vBelow = ContinuityUtils.GetContinuityVectorsAt(crv, crv.Domain.Max, CurveEvaluationSide.Below);
            var vAbove = ContinuityUtils.GetContinuityVectorsAt(crv, crv.Domain.Min, CurveEvaluationSide.Above);
            if (vBelow.Tangent.IsTiny() || vAbove.Tangent.IsTiny())
                return true;

            double angDeg = RhinoMath.ToDegrees(Vector3d.VectorAngle(vBelow.Tangent, vAbove.Tangent));
            return angDeg >= minKinkAngleDeg;
        }

        private static Curve SplitKnots(Curve curve, int splitMode, double distTol, double minKinkAngleDeg)
        {
            if (splitMode == 0) return curve;
            if (curve is LineCurve || curve is ArcCurve || curve is PolylineCurve) return curve;
            if (curve is NurbsCurve bnc && bnc.SpanCount == 1 && !bnc.IsRational) return curve;

            double docAbsTol = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelAbsoluteTolerance : 1e-3;

            if (curve is PolyCurve pc)
            {
                PolyCurve newPc = new PolyCurve();
                bool modified = false;
                for (int i = 0; i < pc.SegmentCount; i++)
                {
                    Curve seg = pc.SegmentCurve(i)?.DuplicateCurve();
                    if (seg == null) continue;

                    Curve splitSeg = SplitKnots(seg, splitMode, distTol, minKinkAngleDeg);
                    if (!ReferenceEquals(splitSeg, seg))
                    {
                        modified = true;
                        seg.Dispose();
                    }

                    if (splitSeg is PolyCurve subPc)
                    {
                        for (int j = 0; j < subPc.SegmentCount; j++)
                        {
                            Curve subSeg = subPc.SegmentCurve(j)?.DuplicateCurve();
                            if (subSeg != null)
                            {
                                AppendSegmentSafe(newPc, subSeg);
                                subSeg.Dispose();
                            }
                        }
                    }
                    else if (splitSeg != null)
                    {
                        AppendSegmentSafe(newPc, splitSeg);
                    }
                    splitSeg?.Dispose();
                }

                if (!modified)
                {
                    newPc.Dispose();
                    return curve;
                }

                if (pc.IsClosed && !newPc.IsClosed)
                    newPc.MakeClosed(Math.Max(docAbsTol * 2.1, 1e-5));

                return newPc;
            }

            var nc = curve.ToNurbsCurve();
            if (nc == null) return curve;

            try
            {
                double strictPosTol = 0.1 * docAbsTol;
                double strictAngleTol = MatchCrvOptions.DefaultAngleTolDeg;
                double strictCurvTol = MatchCrvOptions.DefaultCurvatureMagTolPct;

                bool NeedsSplitAt(NurbsCurve targetNc, double tBelow, double tAbove)
                {
                    bool isGInf = ContinuityUtils.IsGInfinity(
                        targetNc, tAbove, CurveEvaluationSide.Above,
                        targetNc, tBelow, CurveEvaluationSide.Below, strictAngleTol);
                    if (isGInf) return false;

                    var vB = ContinuityUtils.GetContinuityVectorsAt(targetNc, tBelow, CurveEvaluationSide.Below);
                    var vA = ContinuityUtils.GetContinuityVectorsAt(targetNc, tAbove, CurveEvaluationSide.Above);

                    int? gLevel = ContinuityUtils.GetContinuityLevel(
                        vB, vA, strictPosTol, strictAngleTol, strictAngleTol, strictCurvTol);
                    int currentLevel = gLevel ?? 0;

                    if (!vB.Tangent.IsTiny() && !vA.Tangent.IsTiny() &&
                        Math.Abs(tBelow - tAbove) <= 1e-12 * Math.Max(1.0, Math.Abs(tBelow)))
                    {
                        int floorLvl = GetInteriorKnotParametricFloor(targetNc, tBelow);
                        if (floorLvl > currentLevel) currentLevel = floorLvl;
                    }

                    if (splitMode == 1 && currentLevel < 1) return true;
                    if (splitMode == 2 && currentLevel < 2) return true;
                    return false;
                }

                List<double> CollectInteriorSplits(NurbsCurve targetNc)
                {
                    var found = new HashSet<double>();
                    double[] spans = targetNc.SpanVector();
                    if (spans != null && spans.Length > 2)
                    {
                        for (int i = 1; i < spans.Length - 1; i++)
                        {
                            double t = spans[i];
                            if (NeedsSplitAt(targetNc, t, t))
                                found.Add(t);
                        }
                    }
                    var sorted = new List<double>(found);
                    sorted.Sort();
                    return sorted;
                }

                List<double> sortedSplits = CollectInteriorSplits(nc);
                if (sortedSplits.Count == 0) return curve;

                NurbsCurve trimSource = nc;
                NurbsCurve shiftedClosed = null;

                try
                {
                    // If closed and the current seam is smooth, shift the seam onto the first split knot
                    // so trimming does not introduce an artificial segment break at the smooth seam.
                    if (nc.IsClosed && !NeedsSplitAt(nc, nc.Domain.Max, nc.Domain.Min))
                    {
                        shiftedClosed = (NurbsCurve)nc.Duplicate();
                        if (shiftedClosed != null && shiftedClosed.ChangeClosedCurveSeam(sortedSplits[0]))
                        {
                            if (sortedSplits.Count == 1)
                            {
                                NurbsCurve singleOut = shiftedClosed;
                                shiftedClosed = null;
                                return singleOut;
                            }

                            trimSource = shiftedClosed;
                            sortedSplits = CollectInteriorSplits(trimSource);
                            if (sortedSplits.Count == 0)
                            {
                                NurbsCurve singleOut = shiftedClosed;
                                shiftedClosed = null;
                                return singleOut;
                            }
                        }
                    }

                    List<double> tNodes = new List<double> { trimSource.Domain.Min };
                    tNodes.AddRange(sortedSplits);
                    tNodes.Add(trimSource.Domain.Max);

                    PolyCurve resultPc = new PolyCurve();
                    for (int i = 0; i < tNodes.Count - 1; i++)
                    {
                        Curve seg = trimSource.Trim(new Interval(tNodes[i], tNodes[i + 1]));
                        if (seg != null)
                        {
                            AppendSegmentSafe(resultPc, seg);
                            seg.Dispose();
                        }
                    }

                    if (curve.IsClosed && !resultPc.IsClosed)
                        resultPc.MakeClosed(Math.Max(docAbsTol * 2.1, 1e-5));

                    return resultPc;
                }
                finally
                {
                    shiftedClosed?.Dispose();
                }
            }
            finally
            {
                nc.Dispose();
            }
        }

        private static Curve ApplyAdjustContinuity(
            Curve curve,
            Curve inputRefCurve,
            double distTol,
            double minKinkAngleDeg,
            int mode,
            int lineMode,
            int arcMode,
            int nurbsMode,
            int incrAsNeeded,
            bool preventExtraInflections,
            bool preserveInternalContinuity,
            int maxInternalContinuity,
            int preserveOpenEnds,
            double globalDevTol = -1.0)
        {
            if (curve is PolyCurve pc)
            {
                double effGlobalTol = globalDevTol > 0.0 ? globalDevTol : distTol;
                return PolyCurveSmoothingSolver.Solve(
                    pc,
                    continuityMode: mode,
                    minKinkAngle: minKinkAngleDeg,
                    skipAngleTolDeg: MatchCrvOptions.DefaultAngleTolDeg,
                    skipCurvTolPct: MatchCrvOptions.DefaultCurvatureMagTolPct,
                    devTol: distTol,
                    skipIfAlreadyAtContinuity: true,
                    limitCrvDev: true,
                    lineMode: lineMode,
                    arcMode: arcMode,
                    nurbsMode: nurbsMode,
                    incrAsNeeded: incrAsNeeded,
                    preventExtraInflections: preventExtraInflections,
                    preserveInternalContinuity: preserveInternalContinuity,
                    maxInternalContinuity: maxInternalContinuity,
                    preserveOpenEnds: preserveOpenEnds,
                    posTol: RhinoMath.ZeroTolerance,
                    globalRefCurve: inputRefCurve,
                    globalDevTol: effGlobalTol,
                    debug: false);
            }

            return curve;
        }
    }
}