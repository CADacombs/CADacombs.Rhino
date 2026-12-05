using System;
using System.Collections.Generic;
using System.Linq;
using Rhino;
using Rhino.Geometry;

namespace CADacombs.Core.Curves
{
    public static class SimplifyCrvLogic
    {
        private struct ContinuityTiers
        {
            public int Gap;
            public int G0;
            public int G1;
            public int G2Plus;

            public int BelowG1 => Gap + G0;
            public int BelowG2 => Gap + G0 + G1;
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
                SimplifyCrvOptions.PriorityMode);
        }

        // Full pipeline entry point (priorityMode: 0 = Simpler curve types, 1 = Joint continuity; -1 = use SimplifyCrvOptions.PriorityMode)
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
            if (inputCurve == null) return (null, 0, 0, 0.0);

            int effPriority = priorityMode >= 0 ? priorityMode : SimplifyCrvOptions.PriorityMode;
            bool prioritizeContinuity = effPriority == 1;

            List<int> effUniformDegrees = uniformTargetDegrees ?? SimplifyCrvOptions.UniformTargetDegrees;
            double docAbsTol = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelAbsoluteTolerance : 1e-3;
            double arcSampleTol = Math.Min(Math.Max(1e-6, 0.1 * docAbsTol), Math.Max(1e-6, distTol));
            int originalSegs = (inputCurve is PolyCurve pcOriginal) ? pcOriginal.SegmentCount : 1;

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
                var evalRes = ConvertToLineLogic.GetLineCurve(c, lineTol, lineTol, 0.0);
                return (evalRes.lineCurve, evalRes.deviation, evalRes.log);
            };

            SpanConversionUtils.CurveEvaluator arcEval = c =>
            {
                if (c != null && c.IsClosed && HasClosedSeamHardKink(c, minKinkAngleDeg))
                {
                    return (null, 0.0, "Skipped closed curve with intentional seam kink.");
                }

                var evalRes = ConvertToArcLogic.GetArcCurve(
                    c,
                    docTol: arcSampleTol,
                    overrideDevTol: distTol,
                    overrideMinLen: 0.0,
                    bypassMaxRadius: true,
                    overrideTanTol: 30.0,
                    overrideTolByRatio: false);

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
                                nc, evaluator, tolByRatio, tolRatio, devTol, minLen, bulgeTol, onlySplitAtFullyMultipleKnots, minKinkAngleDeg);
                            nc.Dispose();

                            if (result.HasValue)
                            {
                                modified = true;
                                localDev = Math.Max(localDev, result.Value.MaxDev);
                                foreach (var resSeg in result.Value.Segments)
                                {
                                    AppendSegmentSafe(newPc, resSeg);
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
                            AppendSegmentSafe(newPc, c);
                            c.Dispose();
                        }
                        batch.Clear();
                    }

                    for (int i = 0; i < pc.SegmentCount; i++)
                    {
                        Curve rawSeg = pc.SegmentCurve(i);
                        Curve seg = rawSeg?.DuplicateCurve();
                        if (seg == null) continue;

                        if (skipCheck(seg))
                        {
                            FlushBatch();
                            AppendSegmentSafe(newPc, seg);
                            seg.Dispose();
                        }
                        else
                        {
                            if (batch.Count > 0 && ShouldBreakPolyCurveBatch(batch[batch.Count - 1], seg, batchSplitGuardMode, docAbsTol, minKinkAngleDeg))
                            {
                                FlushBatch();
                            }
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

                    var result = SpanConversionUtils.ConvertBetweenKnots(
                        nc, evaluator, tolByRatio, tolRatio, devTol, minLen, bulgeTol, onlySplitAtFullyMultipleKnots, minKinkAngleDeg);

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

                using (CurveMatchMath.PushAllowedDegreesScope(allowedBez, allowedUni))
                {
                    Curve solved = ApplyAdjustContinuity(
                        seed, inputCurve, distTol, minKinkAngleDeg, smoothJointsMode,
                        smoothLineMode, smoothArcMode, smoothNurbsMode, smoothIncrAsNeeded,
                        smoothPreventExtraInflections, smoothPreserveInternalContinuity,
                        smoothMaxInternalContinuity, smoothPreserveOpenEnds);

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
            }

            if (!prioritizeContinuity)
            {
                // ==================================================================
                // MODE 0: PRIORITIZE SIMPLER CURVE TYPES
                // ==================================================================

                // 1. CONVERT SPANS TO LINES
                if (doSpansToLines)
                {
                    ApplyStepIfValid(c => ProcessSpans(
                        c, lineEval, cv => cv is LineCurve || cv is PolylineCurve,
                        ConvertToLineOptions.TolByRatio, ConvertToLineOptions.TolRatio, lineTol, minSegLen, 0.0, false, 0).Curve);
                }

                // 2. CONVERT SPANS TO ARCS
                if (doSpansToArcs)
                {
                    ApplyStepIfValid(c => ProcessSpans(
                        c, arcEval, cv => cv is LineCurve || cv is PolylineCurve || cv is ArcCurve,
                        false, 0.0, distTol, minSegLen, arcBulgeTol, false, 0).Curve);
                }

                // 3. SPLIT GEOMETRIC KINKS
                if (knotSplitMode >= 1)
                {
                    ApplyExactSplitStep(1);
                }

                // 4. CONVERT SECTIONS TO BEZIERS (lowest enabled degree within distTol)
                int maxBezDegBefore = GetMaxBezierDegree(currentCurve);
                if (doSpansToBeziers && targetDegrees != null && targetDegrees.Count > 0)
                {
                    SpanConversionUtils.CurveEvaluator bezierEval = span =>
                    {
                        var evalRes = ConvertToBezierLogic.TryConvert(
                            span, targetDegrees, true, distTol,
                            KnotRemovalUtils.PreserveEndType.Tangency, true,
                            true, true, true, true, true, false);
                        return (evalRes.Bezier, evalRes.Deviation, evalRes.Log);
                    };

                    ApplyStepIfValid(c => ProcessSpans(
                        c, bezierEval, cv => cv is LineCurve || cv is PolylineCurve || cv is ArcCurve,
                        false, 0.0, distTol, minSegLen, 0.0, true, knotSplitMode).Curve);
                }
                int maxBezDegAfter = GetMaxBezierDegree(currentCurve);
                bool bezierDegreeWasReduced = maxBezDegBefore > 0 && maxBezDegAfter > 0 && maxBezDegAfter < maxBezDegBefore;

                // 5. MAKE UNIFORM
                if (doMakeUniform && effUniformDegrees != null && effUniformDegrees.Count > 0)
                {
                    SpanConversionUtils.CurveEvaluator uniformEval = span =>
                    {
                        var evalRes = ConvertToUniformCurveLogic.TryMakeUniform(
                            span, effUniformDegrees, true, distTol, true, false);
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
                        c, uniformEval,
                        cv => cv is LineCurve || cv is PolylineCurve || cv is ArcCurve ||
                              (cv is NurbsCurve n && n.SpanCount == 1 && !n.IsRational),
                        false, 0.0, distTol, minSegLen, 0.0, true, knotSplitMode).Curve);
                }

                // 6. SMOOTH JOINTS (do not undo degree reductions just chosen in Step 4 when G1 fallback is permitted)
                if (doSmoothJoints)
                {
                    IEnumerable<int> allowedBez = null;
                    if (doSpansToBeziers && targetDegrees != null)
                    {
                        allowedBez = (bezierDegreeWasReduced && smoothJointsMode <= 1)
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
                }

                // 7. SPLIT CURVATURE BREAKS
                if (knotSplitMode == 2)
                {
                    ApplyExactSplitStep(2);
                }
            }
            else
            {
                // ==================================================================
                // MODE 1: PRIORITIZE JOINT CONTINUITY
                // ==================================================================
                IEnumerable<int> allowedBez = (doSpansToBeziers && targetDegrees != null) ? targetDegrees : null;
                IEnumerable<int> allowedUni = (doMakeUniform && effUniformDegrees != null) ? effUniformDegrees : null;

                // 1. SPLIT GEOMETRIC KINKS FIRST
                if (knotSplitMode >= 1)
                {
                    ApplyExactSplitStep(1);
                }

                Curve preAnalyticSeed = currentCurve.DuplicateCurve();
                Curve analyticSeed = currentCurve.DuplicateCurve();
                Curve baselineRef = null;

                try
                {
                    // 2. ESTABLISH CONTINUITY BASELINE (+ CONTINUITY-SAFE LINES)
                    Curve pureSmoothed = RunSmoothCandidate(preAnalyticSeed, allowedBez, allowedUni);
                    ContinuityTiers pureTiers = EvaluateContinuityTiers(pureSmoothed, docAbsTol);

                    bool adoptedLines = false;
                    if (doSpansToLines)
                    {
                        Curve lineRaw = ProcessSpans(
                            preAnalyticSeed, lineEval, cv => cv is LineCurve || cv is PolylineCurve,
                            ConvertToLineOptions.TolByRatio, ConvertToLineOptions.TolRatio, lineTol, minSegLen, 0.0, false, 0).Curve;

                        if (lineRaw != null && !ReferenceEquals(lineRaw, preAnalyticSeed))
                        {
                            Curve standaloneLineRaw = lineRaw.DuplicateCurve();
                            lineRaw.Dispose();
                            if (standaloneLineRaw != null && standaloneLineRaw.IsValid &&
                                CurveMatchMath.GetMaximumDeviation(inputCurve, standaloneLineRaw) <= distTol)
                            {
                                Curve lineSmoothed = RunSmoothCandidate(standaloneLineRaw, allowedBez, allowedUni);
                                if (MeetsContinuityBaseline(lineSmoothed, pureSmoothed, pureTiers, docAbsTol))
                                {
                                    currentCurve.Dispose();
                                    currentCurve = lineSmoothed;
                                    analyticSeed.Dispose();
                                    analyticSeed = standaloneLineRaw;
                                    anyGeometricChange = true;
                                    adoptedLines = true;
                                }
                                else
                                {
                                    lineSmoothed.Dispose();
                                    standaloneLineRaw.Dispose();
                                }
                            }
                            else
                            {
                                standaloneLineRaw?.Dispose();
                            }
                        }
                    }

                    if (!adoptedLines)
                    {
                        if (!CurvesIdentical(currentCurve, pureSmoothed))
                            anyGeometricChange = true;
                        currentCurve.Dispose();
                        currentCurve = pureSmoothed;
                    }
                    else
                    {
                        pureSmoothed.Dispose();
                    }

                    baselineRef = currentCurve.DuplicateCurve();
                    ContinuityTiers baselineTiers = EvaluateContinuityTiers(baselineRef, docAbsTol);

                    // 3. CONTINUITY-PRESERVING ARCS (batch fast-path + per-segment PolyCurve fallback)
                    if (doSpansToArcs)
                    {
                        bool batchAccepted = false;
                        Curve arcBatchRaw = ProcessSpans(
                            analyticSeed, arcEval, cv => cv is LineCurve || cv is PolylineCurve || cv is ArcCurve,
                            false, 0.0, distTol, minSegLen, arcBulgeTol, false, 0).Curve;

                        if (arcBatchRaw != null && !ReferenceEquals(arcBatchRaw, analyticSeed))
                        {
                            Curve standaloneArcRaw = arcBatchRaw.DuplicateCurve();
                            arcBatchRaw.Dispose();
                            if (standaloneArcRaw != null && standaloneArcRaw.IsValid &&
                                CurveMatchMath.GetMaximumDeviation(inputCurve, standaloneArcRaw) <= distTol)
                            {
                                Curve arcSolved = RunSmoothCandidate(standaloneArcRaw, allowedBez, allowedUni);
                                standaloneArcRaw.Dispose();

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
                            else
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

                                    Curve trialSolved = RunSmoothCandidate(trialPc, allowedBez, allowedUni);
                                    if (CurveMatchMath.GetMaximumDeviation(inputCurve, trialSolved) <= distTol &&
                                        MeetsContinuityBaseline(trialSolved, baselineRef, baselineTiers, docAbsTol))
                                    {
                                        workingSeed.Dispose();
                                        workingSeed = trialPc;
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
                                        trialPc.Dispose();
                                    }
                                }
                            }
                            finally
                            {
                                workingSeed.Dispose();
                            }
                        }
                    }

                    // 4. SPLIT CURVATURE BREAKS AFTER SMOOTHING
                    if (knotSplitMode == 2)
                    {
                        ApplyExactSplitStep(2);
                        baselineRef.Dispose();
                        baselineRef = currentCurve.DuplicateCurve();
                        baselineTiers = EvaluateContinuityTiers(baselineRef, docAbsTol);
                    }

                    // 5. CONTINUITY-PRESERVING BEZIERS
                    if (doSpansToBeziers && targetDegrees != null && targetDegrees.Count > 0)
                    {
                        double jointLookupTol = Math.Max(1e-4, 2.0 * docAbsTol);
                        List<Point3d> g2Pts = CollectHighContinuityPoints(currentCurve, docAbsTol);

                        SpanConversionUtils.CurveEvaluator bezierEval = span =>
                        {
                            bool needCurv = HasNearbyPoint(g2Pts, span.PointAtStart, jointLookupTol) ||
                                            HasNearbyPoint(g2Pts, span.PointAtEnd, jointLookupTol);
                            var preserveType = needCurv
                                ? KnotRemovalUtils.PreserveEndType.Curvature
                                : KnotRemovalUtils.PreserveEndType.Tangency;

                            var evalRes = ConvertToBezierLogic.TryConvert(
                                span, targetDegrees, true, distTol,
                                preserveType, true,
                                true, true, true, true, true, false);
                            return (evalRes.Bezier, evalRes.Deviation, evalRes.Log);
                        };

                        TryApplyContinuityGuardedSpanStep(
                            ref currentCurve, ref baselineRef, ref baselineTiers, ref anyGeometricChange,
                            inputCurve, distTol, docAbsTol,
                            c => ProcessSpans(
                                c, bezierEval, cv => cv is LineCurve || cv is PolylineCurve || cv is ArcCurve,
                                false, 0.0, distTol, minSegLen, 0.0, true, knotSplitMode).Curve,
                            bezierEval,
                            cv => cv is LineCurve || cv is PolylineCurve || cv is ArcCurve,
                            minSegLen);
                    }

                    // 6. CONTINUITY-PRESERVING UNIFORM
                    if (doMakeUniform && effUniformDegrees != null && effUniformDegrees.Count > 0)
                    {
                        double jointLookupTol = Math.Max(1e-4, 2.0 * docAbsTol);
                        List<Point3d> g2Pts = CollectHighContinuityPoints(currentCurve, docAbsTol);

                        SpanConversionUtils.CurveEvaluator uniformEval = span =>
                        {
                            bool needCurv = HasNearbyPoint(g2Pts, span.PointAtStart, jointLookupTol) ||
                                            HasNearbyPoint(g2Pts, span.PointAtEnd, jointLookupTol);
                            var evalRes = ConvertToUniformCurveLogic.TryMakeUniform(
                                span, effUniformDegrees, true, distTol, true, needCurv);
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
                                c, uniformEval,
                                cv => cv is LineCurve || cv is PolylineCurve || cv is ArcCurve ||
                                      (cv is NurbsCurve n && n.SpanCount == 1 && !n.IsRational),
                                false, 0.0, distTol, minSegLen, 0.0, true, knotSplitMode).Curve,
                            uniformEval,
                            cv => cv is LineCurve || cv is PolylineCurve || cv is ArcCurve ||
                                  (cv is NurbsCurve n && n.SpanCount == 1 && !n.IsRational),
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

            int newSegs = (currentCurve is PolyCurve pcNew) ? pcNew.SegmentCount : 1;
            if (currentCurve is PolylineCurve) newSegs = 1;

            if (anyGeometricChange)
            {
                globalMaxDev = CurveMatchMath.GetMaximumDeviation(inputCurve, currentCurve);
            }

            return (currentCurve, originalSegs, newSegs, globalMaxDev);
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
            Curve batchOut = batchAction(currentCurve);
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

        private static int GetMaxBezierDegree(Curve crv)
        {
            if (crv == null) return 0;
            int maxDeg = 0;
            if (crv is PolyCurve pc)
            {
                for (int i = 0; i < pc.SegmentCount; i++)
                {
                    Curve s = pc.SegmentCurve(i);
                    if (s is NurbsCurve snc && snc.SpanCount == 1 && !snc.IsRational && snc.Degree > maxDeg)
                        maxDeg = snc.Degree;
                }
            }
            else if (crv is NurbsCurve nc && nc.SpanCount == 1 && !nc.IsRational)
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
                else tiers.G2Plus++;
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
                    return 2;

                var vB = ContinuityUtils.GetContinuityVectorsAt(ncB, tB, CurveEvaluationSide.Below);
                var vA = ContinuityUtils.GetContinuityVectorsAt(ncA, tA, CurveEvaluationSide.Above);
                int? level = ContinuityUtils.GetContinuityLevel(vB, vA, posTol, angTol, angTol, curvTol);

                if (!level.HasValue) return -1;
                return Math.Min(2, level.Value);
            }
            finally
            {
                if (ownsB) ncB.Dispose();
                if (ownsA) ncA.Dispose();
            }
        }

        private static int[] GetPolyCurveJointLevels(PolyCurve pc, double docAbsTol)
        {
            int count = pc.SegmentCount;
            int jointCount = pc.IsClosed ? count : Math.Max(0, count - 1);
            var levels = new int[jointCount];
            if (jointCount == 0) return levels;

            double posTol = Math.Max(0.1 * docAbsTol, 1e-6);
            double angTol = MatchCrvOptions.DefaultAngleTolDeg;
            double curvTol = MatchCrvOptions.DefaultCurvatureMagTolPct;

            for (int i = 1; i < count; i++)
            {
                Curve sB = pc.SegmentCurve(i - 1);
                Curve sA = pc.SegmentCurve(i);
                levels[i - 1] = ClassifyCappedJointLevel(sB, sB.Domain.T1, sA, sA.Domain.T0, posTol, angTol, curvTol);
            }

            if (pc.IsClosed && count >= 1)
            {
                Curve sLast = pc.SegmentCurve(count - 1);
                Curve sFirst = pc.SegmentCurve(0);
                levels[jointCount - 1] = ClassifyCappedJointLevel(sLast, sLast.Domain.T1, sFirst, sFirst.Domain.T0, posTol, angTol, curvTol);
            }

            return levels;
        }

        private static bool MeetsContinuityBaseline(Curve candidate, Curve baselineRef, ContinuityTiers baselineTiers, double docAbsTol)
        {
            if (candidate == null || !candidate.IsValid) return false;

            ContinuityTiers candTiers = EvaluateContinuityTiers(candidate, docAbsTol);
            if (candTiers.Gap > baselineTiers.Gap) return false;
            if (candTiers.BelowG1 > baselineTiers.BelowG1) return false;
            if (candTiers.BelowG2 > baselineTiers.BelowG2) return false;

            // When topology matches 1-to-1 on a PolyCurve, also verify no individual joint dropped in level
            if (candidate is PolyCurve pcCand && baselineRef is PolyCurve pcBase &&
                pcCand.SegmentCount == pcBase.SegmentCount && pcCand.IsClosed == pcBase.IsClosed)
            {
                int[] candLvls = GetPolyCurveJointLevels(pcCand, docAbsTol);
                int[] baseLvls = GetPolyCurveJointLevels(pcBase, docAbsTol);
                if (candLvls.Length == baseLvls.Length)
                {
                    for (int j = 0; j < candLvls.Length; j++)
                    {
                        if (candLvls[j] < baseLvls[j]) return false;
                    }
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

        private static List<Point3d> CollectHighContinuityPoints(Curve curve, double docAbsTol)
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
                    if (lvl.HasValue && lvl.Value >= 2)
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