using System;
using System.Collections.Generic;
using Rhino;
using Rhino.Geometry;

namespace CADacombs.Core.Curves
{
    public static class SimplifyCrvLogic
    {
        // Backward-compatible 15-parameter overload forwarding to SimplifyCrvOptions smoothing settings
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
                SimplifyCrvOptions.SmoothPreserveOpenEnds);
        }

        // Full 0.2.12-alpha pipeline entry point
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
            int smoothPreserveOpenEnds = 2)
        {
            if (inputCurve == null) return (null, 0, 0, 0.0);

            int originalSegs = (inputCurve is PolyCurve pcOriginal) ? pcOriginal.SegmentCount : 1;
            Curve currentCurve = inputCurve.DuplicateCurve();
            double globalMaxDev = 0.0;
            bool anyGeometricChange = false;

            void ApplyStepIfValid(Func<Curve, Curve> stepAction)
            {
                Curve proposedCurve = stepAction(currentCurve);
                if (proposedCurve == null || ReferenceEquals(proposedCurve, currentCurve))
                    return;

                // Ensure standalone ownership (m__parent == null) before disposing intermediate or prior curves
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

            (Curve Curve, double Dev) ProcessSpans(
                Curve curve,
                SpanConversionUtils.CurveEvaluator evaluator,
                Func<Curve, bool> skipCheck,
                bool tolByRatio,
                double tolRatio,
                double devTol,
                double minLen,
                double bulgeTol,
                bool onlySplitAtFullyMultipleKnots)
            {
                double localDev = 0.0;
                if (curve is PolyCurve pc)
                {
                    PolyCurve newPc = new PolyCurve();
                    bool modified = false;
                    List<Curve> batch = new List<Curve>();

                    void FlushBatch()
                    {
                        if (batch.Count == 0) return;

                        Curve crvToEval = batch[0];
                        PolyCurve tempPc = null;
                        if (batch.Count > 1)
                        {
                            tempPc = new PolyCurve();
                            foreach (var c in batch) tempPc.Append(c);
                            crvToEval = (Curve)tempPc.ToNurbsCurve() ?? tempPc;
                        }

                        var nc = crvToEval.ToNurbsCurve();
                        if (nc != null)
                        {
                            var result = SpanConversionUtils.ConvertBetweenKnots(
                                nc, evaluator, tolByRatio, tolRatio, devTol, minLen, bulgeTol, onlySplitAtFullyMultipleKnots);
                            nc.Dispose();

                            if (result.HasValue)
                            {
                                modified = true;
                                localDev = Math.Max(localDev, result.Value.MaxDev);
                                foreach (var resSeg in result.Value.Segments)
                                {
                                    newPc.Append(resSeg);
                                    resSeg?.Dispose();
                                }
                                if (!ReferenceEquals(crvToEval, batch[0]) && !ReferenceEquals(crvToEval, tempPc))
                                    crvToEval.Dispose();
                                tempPc?.Dispose();
                                foreach (var c in batch) c.Dispose();
                                batch.Clear();
                                return;
                            }
                        }

                        if (!ReferenceEquals(crvToEval, batch[0]) && !ReferenceEquals(crvToEval, tempPc))
                            crvToEval.Dispose();
                        tempPc?.Dispose();

                        foreach (var c in batch)
                        {
                            newPc.Append(c);
                            c.Dispose();
                        }
                        batch.Clear();
                    }

                    for (int i = 0; i < pc.SegmentCount; i++)
                    {
                        // Duplicate to a standalone Curve so disposing never depends on parent PolyCurve lifetime
                        Curve rawSeg = pc.SegmentCurve(i);
                        Curve seg = rawSeg?.DuplicateCurve();
                        if (seg == null) continue;

                        if (skipCheck(seg))
                        {
                            FlushBatch();
                            newPc.Append(seg);
                            seg.Dispose();
                        }
                        else
                        {
                            batch.Add(seg);
                        }
                    }
                    FlushBatch();

                    if (!modified)
                    {
                        newPc.Dispose();
                        return (curve, 0.0);
                    }

                    if (newPc.SegmentCount == 1)
                    {
                        // Duplicate before newPc.Dispose() because SegmentCurve(0) is a child wrapper of newPc
                        Curve single = newPc.SegmentCurve(0)?.DuplicateCurve();
                        newPc.Dispose();
                        return (single ?? curve, localDev);
                    }

                    return (newPc, localDev);
                }
                else
                {
                    if (skipCheck(curve)) return (curve, 0.0);

                    var nc = curve.ToNurbsCurve();
                    if (nc == null) return (curve, 0.0);

                    var result = SpanConversionUtils.ConvertBetweenKnots(
                        nc, evaluator, tolByRatio, tolRatio, devTol, minLen, bulgeTol, onlySplitAtFullyMultipleKnots);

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
                            newPc.Append(resSeg);
                            if (!ReferenceEquals(resSeg, nc))
                                resSeg?.Dispose();
                        }
                        nc.Dispose();
                        return (newPc, localDev);
                    }

                    nc.Dispose();
                    return (curve, 0.0);
                }
            }

            // 1. CONVERT SPANS TO LINES
            if (doSpansToLines)
            {
                SpanConversionUtils.CurveEvaluator lineEval = c =>
                {
                    var evalRes = ConvertToLineLogic.GetLineCurve(c, lineTol, lineTol, 0.0);
                    return (evalRes.lineCurve, evalRes.deviation, evalRes.log);
                };
                ApplyStepIfValid(c => ProcessSpans(
                    c, lineEval, cv => cv is LineCurve || cv is PolylineCurve,
                    ConvertToLineOptions.TolByRatio, ConvertToLineOptions.TolRatio, lineTol, minSegLen, 0.0, false).Curve);
            }

            // 2. CONVERT SPANS TO ARCS
            if (doSpansToArcs)
            {
                SpanConversionUtils.CurveEvaluator arcEval = c =>
                {
                    var evalRes = ConvertToArcLogic.GetArcCurve(c, distTol, distTol, 0.0, true);
                    return (evalRes.arcCurve, evalRes.deviation, evalRes.log);
                };
                ApplyStepIfValid(c => ProcessSpans(
                    c, arcEval, cv => cv is LineCurve || cv is PolylineCurve || cv is ArcCurve,
                    ConvertToArcOptions.TolByRatio, ConvertToArcOptions.TolRatio, distTol, minSegLen, arcBulgeTol, false).Curve);
            }

            // 3. CONVERT SECTIONS TO BEZIERS
            if (doSpansToBeziers && targetDegrees != null && targetDegrees.Count > 0)
            {
                SpanConversionUtils.CurveEvaluator bezierEval = c =>
                {
                    var evalRes = ConvertToBezierLogic.TryConvert(
                        c, targetDegrees, true, distTol,
                        KnotRemovalUtils.PreserveEndType.Tangency, true,
                        true, true, true, true, true, false);
                    return (evalRes.Bezier, evalRes.Deviation, evalRes.Log);
                };
                ApplyStepIfValid(c => ProcessSpans(
                    c, bezierEval, cv => cv is LineCurve || cv is PolylineCurve || cv is ArcCurve,
                    false, 0.0, distTol, minSegLen, 0.0, true).Curve);
            }

            // 4. MAKE UNIFORM
            if (doMakeUniform)
            {
                SpanConversionUtils.CurveEvaluator uniformEval = c =>
                {
                    var evalRes = ConvertToUniformCurveLogic.TryMakeUniform(c, true, distTol, true, false);
                    return (evalRes.UniformCurve, evalRes.Deviation, evalRes.Log);
                };
                ApplyStepIfValid(c => ProcessSpans(
                    c, uniformEval,
                    cv => cv is LineCurve || cv is PolylineCurve || cv is ArcCurve || (cv is NurbsCurve n && n.SpanCount == 1),
                    false, 0.0, distTol, minSegLen, 0.0, true).Curve);
            }

            // 5. SPLIT KNOTS
            if (knotSplitMode > 0)
            {
                Curve splitCurve = SplitKnots(currentCurve, knotSplitMode, distTol, minKinkAngleDeg);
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

            // 6. SMOOTH JOINTS (PER-JOINT INPUT-CURVE BUDGETING + FINAL SAFETY GATE)
            if (doSmoothJoints)
            {
                ApplyStepIfValid(c => ApplyAdjustContinuity(
                    c, inputCurve, distTol, minKinkAngleDeg, smoothJointsMode,
                    smoothLineMode, smoothArcMode, smoothNurbsMode, smoothIncrAsNeeded,
                    smoothPreventExtraInflections, smoothPreserveInternalContinuity,
                    smoothMaxInternalContinuity, smoothPreserveOpenEnds));
            }

            // 7. POLYLINE OUTPUT
            if (doPolylineOutput)
            {
                Curve plOut = PolylineOutputLogic.Execute(currentCurve, true);
                if (plOut != null && !ReferenceEquals(plOut, currentCurve))
                {
                    // Duplicate before disposing currentCurve in case PolylineOutputLogic returned a SegmentCurve child reference
                    Curve standalonePlOut = plOut.DuplicateCurve();
                    plOut.Dispose();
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
            }

            int newSegs = (currentCurve is PolyCurve pcNew) ? pcNew.SegmentCount : 1;
            if (currentCurve is PolylineCurve) newSegs = 1;

            if (anyGeometricChange)
            {
                globalMaxDev = CurveMatchMath.GetMaximumDeviation(inputCurve, currentCurve);
            }

            return (currentCurve, originalSegs, newSegs, globalMaxDev);
        }

        private static Curve SplitKnots(Curve curve, int splitMode, double distTol, double minKinkAngleDeg)
        {
            if (splitMode == 0) return curve;
            if (curve is LineCurve || curve is ArcCurve || curve is PolylineCurve) return curve;
            if (curve is NurbsCurve bnc && bnc.SpanCount == 1 && !bnc.IsRational) return curve;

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
                            Curve subSeg = subPc.SegmentCurve(j);
                            if (subSeg != null)
                                newPc.Append(subSeg);
                        }
                    }
                    else if (splitSeg != null)
                    {
                        newPc.Append(splitSeg);
                    }
                    splitSeg?.Dispose();
                }

                if (!modified)
                {
                    newPc.Dispose();
                    return curve;
                }
                return newPc;
            }

            var nc = curve.ToNurbsCurve();
            if (nc == null) return curve;

            try
            {
                HashSet<double> splitParams = new HashSet<double>();
                double[] spans = nc.SpanVector();

                if (spans != null && spans.Length > 2)
                {
                    double docAbsTol = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelAbsoluteTolerance : 1e-3;
                    double strictPosTol = 0.1 * docAbsTol;
                    double strictAngleTol = MatchCrvOptions.DefaultAngleTolDeg;
                    double strictCurvTol = MatchCrvOptions.DefaultCurvatureMagTolPct;

                    for (int i = 1; i < spans.Length - 1; i++)
                    {
                        double t = spans[i];

                        bool isGInf = ContinuityUtils.IsGInfinity(
                            nc, t, CurveEvaluationSide.Above, nc, t, CurveEvaluationSide.Below, minKinkAngleDeg);
                        if (isGInf) continue;

                        var vB = ContinuityUtils.GetContinuityVectorsAt(nc, t, CurveEvaluationSide.Below);
                        var vA = ContinuityUtils.GetContinuityVectorsAt(nc, t, CurveEvaluationSide.Above);

                        int? gLevel = ContinuityUtils.GetContinuityLevel(
                            vB, vA, strictPosTol, strictAngleTol, strictAngleTol, strictCurvTol);
                        int currentLevel = gLevel ?? 0;

                        if (splitMode == 1 && currentLevel < 1) splitParams.Add(t);
                        else if (splitMode == 2 && currentLevel < 2) splitParams.Add(t);
                    }
                }

                if (splitParams.Count == 0) return curve;

                List<double> tNodes = new List<double> { nc.Domain.Min };
                var sortedSplits = new List<double>(splitParams);
                sortedSplits.Sort();
                tNodes.AddRange(sortedSplits);
                tNodes.Add(nc.Domain.Max);

                PolyCurve resultPc = new PolyCurve();
                for (int i = 0; i < tNodes.Count - 1; i++)
                {
                    Curve seg = nc.Trim(new Interval(tNodes[i], tNodes[i + 1]));
                    if (seg != null)
                    {
                        resultPc.Append(seg);
                        seg.Dispose();
                    }
                }

                return resultPc;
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
            int preserveOpenEnds)
        {
            if (curve is PolyCurve pc)
            {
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
                    globalDevTol: distTol,
                    debug: false);
            }

            return curve;
        }
    }
}
