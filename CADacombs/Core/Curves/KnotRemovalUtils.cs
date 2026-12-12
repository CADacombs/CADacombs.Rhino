using System;
using System.Collections.Generic;
using System.Text;
using Rhino;
using Rhino.Geometry;

namespace CADacombs.Core.Curves
{
    public static class KnotRemovalUtils
    {
        public enum PreserveEndType { None = 0, Tangency = 1, Curvature = 2 }

        // Threshold from spb_Crv_convertToPiecewiseBeziers.py (2^-50 ~ 8.88e-16)
        private static readonly double DomainMatchEps = Math.Pow(2.0, -50);

        /// <summary>
        /// Master method: Evaluates direct knot-removal strategies and domain-matched
        /// piecewise-Bezier parameterizations (D(M) = D(R) * (L(M) / L(R))), returning
        /// the valid candidate with the fewest knots and lowest deviation.
        /// </summary>
        public static (NurbsCurve OptimizedCurve, double MaxDeviation, string Log) OptimizeKnots(
            NurbsCurve curveIn,
            double devTol,
            PreserveEndType preserveEnd = PreserveEndType.Tangency,
            bool debug = false)
        {
            if (curveIn == null) return (null, 0.0, "Invalid input");

            double docTol = RhinoDoc.ActiveDoc != null && RhinoDoc.ActiveDoc.ModelAbsoluteTolerance > 0.0
                ? RhinoDoc.ActiveDoc.ModelAbsoluteTolerance
                : 1e-3;
            double sampleTol = Math.Max(1e-7,
                Math.Min(0.1 * docTol, (devTol > 0.0 && devTol < double.MaxValue) ? 0.1 * devTol : 0.1 * docTol));

            StringBuilder log = new StringBuilder();
            if (debug) log.AppendLine($"--- Starting KnotRemovalUtils.OptimizeKnots (Target Dev: {devTol:E3}) ---");

            var candidates = new List<(NurbsCurve Curve, double Dev, int KnotCount, string Tag)>();

            void AddCandidateIfValid(NurbsCurve cand, string tag)
            {
                if (cand == null || ReferenceEquals(cand, curveIn))
                    return;

                if (!cand.IsValid || cand.Knots.Count >= curveIn.Knots.Count)
                {
                    cand.Dispose();
                    return;
                }

                double dev = GetMaxDeviation(curveIn, cand, sampleTol);
                if (dev <= devTol)
                {
                    candidates.Add((cand, dev, cand.Knots.Count, tag));
                }
                else
                {
                    cand.Dispose();
                }
            }

            // 1. Direct strategies on input knot vector (when no interior full-multiplicity splits are required,
            //    or as baseline comparison against domain-normalized assemblies)
            int degree = curveIn.Degree;
            List<double> splitParams = new List<double>();
            for (int i = degree; i < curveIn.Knots.Count - degree; i++)
            {
                int m = curveIn.Knots.KnotMultiplicity(i);
                if (m >= degree && !splitParams.Contains(curveIn.Knots[i]))
                    splitParams.Add(curveIn.Knots[i]);
                i += (m - 1);
            }

            if (splitParams.Count == 0)
            {
                if (debug) log.AppendLine("Running direct removal strategies on input curve.");
                var directRes = RunRemovalStrategies(curveIn, curveIn, devTol, sampleTol, preserveEnd, debug, log);
                AddCandidateIfValid(directRes.OptimizedCurve, $"Direct:{directRes.Strategy}");
            }
            else
            {
                // Incremental split -> normalize domain -> rejoin -> remove knots
                NurbsCurve incCrv = TryRunIncrementalSplitNormalize(curveIn, splitParams, devTol, docTol, sampleTol, preserveEnd, debug, log);
                AddCandidateIfValid(incCrv, "IncrementalDomainMatched");
            }

            // 2. Global Piecewise-Bezier C1 Domain-Matched Pass (spb_Crv_convertToPiecewiseBeziers.py)
            //    Run whenever input has multiple spans (up to 32) and either had full-multiplicity knots
            //    or direct removal did not already collapse to an exact (~0-dev) single-span Bezier.
            bool alreadyExactSingleSpan = candidates.Count > 0 &&
                                          candidates[0].Curve.SpanCount == 1 &&
                                          candidates[0].Dev <= Math.Max(1e-9, 0.01 * sampleTol);

            if (!alreadyExactSingleSpan && !curveIn.IsPeriodic && curveIn.SpanCount > 1 && curveIn.SpanCount <= 32)
            {
                NurbsCurve pwMatched = TryCreateDomainMatchedPiecewiseNurbs(curveIn, out bool anyDomainAdjusted, debug, log);
                if (pwMatched != null)
                {
                    try
                    {
                        if (anyDomainAdjusted || splitParams.Count > 0)
                        {
                            if (debug) log.AppendLine("Running removal strategies on piecewise domain-matched NURBS.");
                            var pwRes = RunRemovalStrategies(pwMatched, curveIn, devTol, sampleTol, preserveEnd, debug, log);
                            if (pwRes.OptimizedCurve != null && !ReferenceEquals(pwRes.OptimizedCurve, pwMatched))
                                AddCandidateIfValid(pwRes.OptimizedCurve, $"PiecewiseDomainMatched:{pwRes.Strategy}");
                        }
                    }
                    finally
                    {
                        pwMatched.Dispose();
                    }
                }
            }

            if (candidates.Count == 0)
                return (curveIn, 0.0, log.ToString());

            candidates.Sort((a, b) =>
            {
                int knotCmp = a.KnotCount.CompareTo(b.KnotCount);
                if (knotCmp != 0) return knotCmp;
                return a.Dev.CompareTo(b.Dev);
            });

            var winner = candidates[0];
            for (int i = 1; i < candidates.Count; i++)
            {
                if (candidates[i].Curve != null &&
                    !ReferenceEquals(candidates[i].Curve, winner.Curve) &&
                    !ReferenceEquals(candidates[i].Curve, curveIn))
                {
                    candidates[i].Curve.Dispose();
                }
            }

            if (debug) log.AppendLine($"Overall Winner: {winner.Tag} (KnotCt: {winner.KnotCount}, Dev: {winner.Dev:E3})");
            return (winner.Curve, winner.Dev, log.ToString());
        }

        private static NurbsCurve TryRunIncrementalSplitNormalize(
            NurbsCurve curveIn,
            List<double> splitParams,
            double devTol,
            double docTol,
            double sampleTol,
            PreserveEndType preserveEnd,
            bool debug,
            StringBuilder log)
        {
            Curve[] segments = curveIn.Split(splitParams);
            if (segments == null || segments.Length == 0)
                return null;

            NurbsCurve currentWip = null;
            try
            {
                currentWip = segments[0]?.ToNurbsCurve();
                if (currentWip == null)
                    return null;

                for (int i = 1; i < segments.Length; i++)
                {
                    using (NurbsCurve nextSeg = segments[i]?.ToNurbsCurve())
                    {
                        if (nextSeg == null)
                        {
                            currentWip.Dispose();
                            currentWip = null;
                            return null;
                        }

                        NormalizeDomain(currentWip, nextSeg, debug, log);

                        Curve[] joined = Curve.JoinCurves(new Curve[] { currentWip, nextSeg }, Math.Max(docTol, 1e-6), true);
                        if (joined == null || joined.Length != 1 || joined[0] == null)
                        {
                            if (joined != null)
                            {
                                foreach (var jc in joined) jc?.Dispose();
                            }
                            if (debug) log.AppendLine($"Failed to join segment {i}. Aborting incremental pass.");
                            currentWip.Dispose();
                            currentWip = null;
                            return null;
                        }

                        NurbsCurve joinedNc = joined[0].ToNurbsCurve();
                        foreach (var jc in joined) jc?.Dispose();

                        if (joinedNc == null)
                        {
                            currentWip.Dispose();
                            currentWip = null;
                            return null;
                        }

                        currentWip.Dispose();
                        currentWip = null;

                        var optimizedSub = RunRemovalStrategies(joinedNc, joinedNc, devTol, sampleTol, preserveEnd, debug, log);
                        if (!ReferenceEquals(optimizedSub.OptimizedCurve, joinedNc))
                            joinedNc.Dispose();

                        currentWip = optimizedSub.OptimizedCurve;
                    }
                }

                NurbsCurve result = currentWip;
                currentWip = null;
                return result;
            }
            finally
            {
                currentWip?.Dispose();
                for (int i = 0; i < segments.Length; i++)
                    segments[i]?.Dispose();
            }
        }

        /// <summary>
        /// Decomposes a multi-span NurbsCurve into exact Bezier spans via BezierCurve.CreateBeziers,
        /// matches consecutive span domains via D(M) = D(R) * (L(M) / L(R)) (including rational end-weight
        /// ratios when rational), and assembles an exact clamped piecewise-Bezier NurbsCurve in memory.
        /// </summary>
        private static NurbsCurve TryCreateDomainMatchedPiecewiseNurbs(
            NurbsCurve curveIn,
            out bool anyDomainAdjusted,
            bool debug,
            StringBuilder log)
        {
            anyDomainAdjusted = false;
            if (curveIn == null || curveIn.IsPeriodic || curveIn.SpanCount <= 1)
                return null;

            BezierCurve[] beziers = BezierCurve.CreateBeziers(curveIn);
            if (beziers == null || beziers.Length <= 1)
                return null;

            int spanCount = beziers.Length;
            int deg = curveIn.Degree;
            var bezNurbs = new NurbsCurve[spanCount];

            try
            {
                for (int i = 0; i < spanCount; i++)
                {
                    if (beziers[i] == null) return null;
                    bezNurbs[i] = beziers[i].ToNurbsCurve();
                    if (bezNurbs[i] == null || bezNurbs[i].Degree != deg || bezNurbs[i].Points.Count != deg + 1)
                        return null;
                }

                double[] origSpans = curveIn.SpanVector();
                var spanLengths = new double[spanCount];
                spanLengths[0] = (origSpans != null && origSpans.Length == spanCount + 1 && origSpans[1] > origSpans[0])
                    ? (origSpans[1] - origSpans[0])
                    : 1.0;

                for (int i = 1; i < spanCount; i++)
                {
                    NurbsCurve ncR = bezNurbs[i - 1];
                    NurbsCurve ncM = bezNurbs[i];

                    double origLenM = (origSpans != null && origSpans.Length == spanCount + 1 && origSpans[i + 1] > origSpans[i])
                        ? (origSpans[i + 1] - origSpans[i])
                        : spanLengths[i - 1];

                    double idealLenM = ComputeMatchedDomainLength(ncR, spanLengths[i - 1], ncM, origLenM);
                    if (Math.Abs(idealLenM - origLenM) > DomainMatchEps * Math.Max(1.0, origLenM))
                        anyDomainAdjusted = true;

                    spanLengths[i] = idealLenM;
                }

                bool isRat = curveIn.IsRational;
                int totalPts = spanCount * deg + 1;
                var outNc = new NurbsCurve(3, isRat, deg + 1, totalPts);

                // Populate control points & weights
                for (int j = 0; j <= deg; j++)
                {
                    ControlPoint cp = bezNurbs[0].Points[j];
                    if (isRat) outNc.Points.SetPoint(j, cp.Location, cp.Weight);
                    else outNc.Points.SetPoint(j, cp.Location);
                }

                for (int s = 1; s < spanCount; s++)
                {
                    int basePt = s * deg;
                    for (int j = 1; j <= deg; j++)
                    {
                        ControlPoint cp = bezNurbs[s].Points[j];
                        if (isRat) outNc.Points.SetPoint(basePt + j, cp.Location, cp.Weight);
                        else outNc.Points.SetPoint(basePt + j, cp.Location);
                    }
                }

                // Populate clamped full-multiplicity knot vector: (spanCount + 1) * deg knots
                double uCum = 0.0;
                int knotCursor = 0;
                for (int r = 0; r < deg; r++)
                    outNc.Knots[knotCursor++] = 0.0;

                for (int s = 0; s < spanCount; s++)
                {
                    uCum += spanLengths[s];
                    for (int r = 0; r < deg; r++)
                        outNc.Knots[knotCursor++] = uCum;
                }

                if (!outNc.IsValid)
                {
                    outNc.Dispose();
                    return null;
                }

                if (debug && anyDomainAdjusted)
                    log.AppendLine($"Constructed {spanCount}-span C1-domain-matched piecewise Bezier.");

                return outNc;
            }
            finally
            {
                for (int i = 0; i < spanCount; i++)
                    bezNurbs[i]?.Dispose();
            }
        }

        private static double ComputeMatchedDomainLength(NurbsCurve ncR, double dR, NurbsCurve ncA, double fallbackDA)
        {
            int idxR = ncR.Points.Count - 1;
            if (idxR < 1 || ncA.Points.Count < 2 || dR <= 1e-12)
                return fallbackDA > 1e-12 ? fallbackDA : 1.0;

            Point3d pR1 = ncR.Points[idxR].Location;
            Point3d pR0 = ncR.Points[idxR - 1].Location;
            Point3d pA0 = ncA.Points[0].Location;
            Point3d pA1 = ncA.Points[1].Location;

            double lR = pR1.DistanceTo(pR0);
            double lA = pA1.DistanceTo(pA0);
            if (lR <= 1e-12 || lA <= 1e-12)
                return fallbackDA > 1e-12 ? fallbackDA : dR;

            double wRatio = 1.0;
            if (ncR.IsRational || ncA.IsRational)
            {
                double wEndR = ncR.Points[idxR].Weight;
                double wPrevR = ncR.Points[idxR - 1].Weight;
                double wStartA = ncA.Points[0].Weight;
                double wNextA = ncA.Points[1].Weight;
                if (wEndR > 1e-12 && wPrevR > 1e-12 && wStartA > 1e-12 && wNextA > 1e-12)
                    wRatio = (wNextA / wStartA) / (wPrevR / wEndR);
            }

            double ideal = dR * (lA / lR) * wRatio;
            if (ideal <= 1e-12 || double.IsNaN(ideal) || double.IsInfinity(ideal))
                return fallbackDA > 1e-12 ? fallbackDA : dR;

            return ideal;
        }

        /// <summary>
        /// Modifies the domain of ncA to match the parametric speed of ncR at the joint:
        /// D(A) = D(R) * (L(A) / L(R)) (with rational end-weight scaling when rational).
        /// </summary>
        private static void NormalizeDomain(NurbsCurve ncR, NurbsCurve ncA, bool debug, StringBuilder log)
        {
            double dR = ncR.SpanDomain(ncR.SpanCount - 1).Length;
            double dA = ncA.SpanDomain(0).Length;
            if (dR <= 1e-12 || dA <= 1e-12) return;

            double idealDA = ComputeMatchedDomainLength(ncR, dR, ncA, dA);
            double m = idealDA / dA;

            if (Math.Abs(m - 1.0) > DomainMatchEps)
            {
                if (debug) log.AppendLine($"Normalizing domain of next segment. Multiplier: {m:G15}");
                double newLength = ncA.Domain.Length * m;
                ncA.Domain = new Interval(ncA.Domain.T0, ncA.Domain.T0 + newLength);
            }
            else if (debug)
            {
                log.AppendLine("Domains already matched within machine tolerance.");
            }
        }

        /// <summary>
        /// Tests all 6 removal strategies against refForDev and returns the one with the fewest knots
        /// (disposing all non-winning temporary NurbsCurves).
        /// </summary>
        private static (NurbsCurve OptimizedCurve, double MaxDeviation, string Strategy) RunRemovalStrategies(
            NurbsCurve ncIn,
            Curve refForDev,
            double devTol,
            double sampleTol,
            PreserveEndType preserveEnd,
            bool debug,
            StringBuilder log)
        {
            var results = new List<(NurbsCurve Curve, double Dev, int KnotCount, string Strategy)>();

            // Strategy 1: Remove All interior knots at once
            var allRemoved = ncIn.DuplicateCurve() as NurbsCurve;
            if (allRemoved != null)
            {
                bool kept = false;
                if (allRemoved.Knots.Count > 2 * allRemoved.Degree &&
                    allRemoved.Knots.RemoveKnots(allRemoved.Degree, allRemoved.Knots.Count - allRemoved.Degree) &&
                    allRemoved.IsValid &&
                    ApplyEndConditions(allRemoved, ncIn, preserveEnd))
                {
                    double dev = GetMaxDeviation(refForDev, allRemoved, sampleTol);
                    LogStrategy("RemoveAll", dev, allRemoved, debug, log);
                    if (dev <= devTol)
                    {
                        results.Add((allRemoved, dev, allRemoved.Knots.Count, "RemoveAll"));
                        kept = true;
                    }
                }
                if (!kept) allRemoved.Dispose();
            }

            // Strategy 2 & 3: Plural Forward / Plural Reverse
            RunIterativeStrategy(ncIn, refForDev, devTol, sampleTol, preserveEnd, true, true, "PluralForward", results, debug, log);
            RunIterativeStrategy(ncIn, refForDev, devTol, sampleTol, preserveEnd, false, true, "PluralReverse", results, debug, log);

            // Strategy 4 & 5: Singular Forward / Singular Reverse
            RunIterativeStrategy(ncIn, refForDev, devTol, sampleTol, preserveEnd, true, false, "SingularForward", results, debug, log);
            RunIterativeStrategy(ncIn, refForDev, devTol, sampleTol, preserveEnd, false, false, "SingularReverse", results, debug, log);

            // Strategy 6: Bracketed Multiplicity
            for (int minM = 1; minM < ncIn.Degree; minM++)
            {
                for (int maxM = ncIn.Degree + 1; maxM > minM; maxM--)
                {
                    var multiCurve = ncIn.DuplicateCurve() as NurbsCurve;
                    if (multiCurve == null) continue;

                    bool kept = false;
                    int removed = multiCurve.Knots.RemoveMultipleKnots(minM, maxM, RhinoMath.UnsetValue);
                    if (removed > 0 && multiCurve.IsValid && ApplyEndConditions(multiCurve, ncIn, preserveEnd))
                    {
                        double dev = GetMaxDeviation(refForDev, multiCurve, sampleTol);
                        string sName = $"RemoveMulti[{minM},{maxM}]";
                        LogStrategy(sName, dev, multiCurve, debug, log);
                        if (dev <= devTol)
                        {
                            results.Add((multiCurve, dev, multiCurve.Knots.Count, sName));
                            kept = true;
                        }
                    }
                    if (!kept) multiCurve.Dispose();
                }
            }

            if (results.Count == 0)
                return (ncIn, 0.0, "None");

            results.Sort((a, b) =>
            {
                int knotCmp = a.KnotCount.CompareTo(b.KnotCount);
                if (knotCmp != 0) return knotCmp;
                return a.Dev.CompareTo(b.Dev);
            });

            var winner = results[0];
            for (int i = 1; i < results.Count; i++)
            {
                if (results[i].Curve != null &&
                    !ReferenceEquals(results[i].Curve, winner.Curve) &&
                    !ReferenceEquals(results[i].Curve, ncIn))
                {
                    results[i].Curve.Dispose();
                }
            }

            if (debug) log.AppendLine($"Winning Strategy: {winner.Strategy} (Dev: {winner.Dev:E3})");
            return (winner.Curve, winner.Dev, winner.Strategy);
        }

        private static void RunIterativeStrategy(
            NurbsCurve ncIn,
            Curve refForDev,
            double devTol,
            double sampleTol,
            PreserveEndType preserveEnd,
            bool forward,
            bool plural,
            string name,
            List<(NurbsCurve Curve, double Dev, int KnotCount, string Strategy)> results,
            bool debug,
            StringBuilder log)
        {
            var ncOut = ncIn.DuplicateCurve() as NurbsCurve;
            if (ncOut == null) return;

            int degree = ncOut.Degree;
            int iK = forward ? degree : ncOut.Knots.Count - degree - 1;

            while (forward ? (iK < ncOut.Knots.Count - degree) : (iK >= degree))
            {
                int m = ncOut.Knots.KnotMultiplicity(iK);
                int targetToRemove = plural ? m : 1;
                bool success = false;

                for (int r = targetToRemove; r >= 1; r--)
                {
                    var trial = ncOut.DuplicateCurve() as NurbsCurve;
                    if (trial == null) break;

                    int startIdx = forward ? iK : (iK - r + 1);
                    if (trial.Knots.RemoveKnots(startIdx, startIdx + r) &&
                        trial.IsValid &&
                        ApplyEndConditions(trial, ncIn, preserveEnd))
                    {
                        if (GetMaxDeviation(refForDev, trial, sampleTol) <= devTol)
                        {
                            ncOut.Dispose();
                            ncOut = trial;
                            success = true;
                            break;
                        }
                    }
                    trial.Dispose();
                }

                if (success)
                {
                    if (forward) iK += (plural ? 0 : 1);
                    else iK -= (plural ? m : 1);
                }
                else
                {
                    if (forward) iK += m;
                    else iK -= m;
                }
            }

            if (ncOut.Knots.Count < ncIn.Knots.Count && ncOut.IsValid)
            {
                double finalDev = GetMaxDeviation(refForDev, ncOut, sampleTol);
                LogStrategy(name, finalDev, ncOut, debug, log);
                if (finalDev <= devTol)
                {
                    results.Add((ncOut, finalDev, ncOut.Knots.Count, name));
                    return;
                }
            }

            ncOut.Dispose();
        }

        // INVARIANT: Never silently downgrade PreserveEndType.Curvature to Tangency when Points.Count < 6;
        // verify actual end tangents/curvatures via VerifyEndConditionsPreserved so direct callers
        // (such as ccRemoveCrvKnots) reject knot removals that degrade end continuity.
        // INVARIANT: Do not rely directly on RhinoCommon SetEndCondition(Curvature) when restoring end
        // curvature after knot removal -- OpenNURBS zeroes tangential acceleration (C''(t) * T = 0), which
        // can shove P[2] / P[n-3] far along the tangent on curves with non-zero tangential acceleration.
        // Instead, adjust only the perpendicular component of P[2] / P[n-3] (preserving its existing
        // tangential coordinate), fall back to SetEndCondition only on degenerate legs, and always
        // validate the result with VerifyEndConditionsPreserved.
        private static bool ApplyEndConditions(NurbsCurve ncMod, NurbsCurve ncRef, PreserveEndType type)
        {
            if (type == PreserveEndType.None || ncMod.IsPeriodic) return true;

            bool startOk = IsEndConditionSatisfied(ncMod, ncRef, atEnd: false, type);
            bool endOk = IsEndConditionSatisfied(ncMod, ncRef, atEnd: true, type);
            if (startOk && endOk)
                return ncMod.IsValid;

            if (type == PreserveEndType.Curvature)
            {
                if (ncMod.Points.Count >= 6)
                {
                    if (!startOk && !TryApplyMinimumShiftEndCondition(ncMod, ncRef, atEnd: false, matchCurvature: true))
                    {
                        ncMod.SetEndCondition(
                            false, NurbsCurve.NurbsCurveEndConditionType.Curvature,
                            ncRef.PointAtStart, ncRef.TangentAtStart, ncRef.CurvatureAt(ncRef.Domain.T0));
                    }
                    if (!endOk && !TryApplyMinimumShiftEndCondition(ncMod, ncRef, atEnd: true, matchCurvature: true))
                    {
                        ncMod.SetEndCondition(
                            true, NurbsCurve.NurbsCurveEndConditionType.Curvature,
                            ncRef.PointAtEnd, ncRef.TangentAtEnd, ncRef.CurvatureAt(ncRef.Domain.T1));
                    }
                }

                return ncMod.IsValid && VerifyEndConditionsPreserved(ncMod, ncRef, type);
            }

            if (ncMod.Points.Count >= 4)
            {
                if (!startOk && !TryApplyMinimumShiftEndCondition(ncMod, ncRef, atEnd: false, matchCurvature: false))
                {
                    ncMod.SetEndCondition(
                        false, NurbsCurve.NurbsCurveEndConditionType.Tangency,
                        ncRef.PointAtStart, ncRef.TangentAtStart, Vector3d.Zero);
                }
                if (!endOk && !TryApplyMinimumShiftEndCondition(ncMod, ncRef, atEnd: true, matchCurvature: false))
                {
                    ncMod.SetEndCondition(
                        true, NurbsCurve.NurbsCurveEndConditionType.Tangency,
                        ncRef.PointAtEnd, ncRef.TangentAtEnd, Vector3d.Zero);
                }
            }

            return ncMod.IsValid && VerifyEndConditionsPreserved(ncMod, ncRef, type);
        }

        /// <summary>
        /// Projects boundary control points of a clamped non-rational or rational B-spline onto the exact
        /// G1 (P[0..1] / P[n-2..n-1]) or G2 (P[0..2] / P[n-3..n-1]) target manifold while preserving the
        /// existing tangential projection of P[1] and P[2] (zero tangential-acceleration blow-up).
        /// </summary>
        private static bool TryApplyMinimumShiftEndCondition(NurbsCurve ncMod, NurbsCurve ncRef, bool atEnd, bool matchCurvature)
        {
            if (ncMod == null || ncRef == null || ncMod.IsPeriodic)
                return false;

            int p = ncMod.Degree;
            int n = ncMod.Points.Count;
            if (p < 1 || (matchCurvature && (p < 2 || n < 6)) || (!matchCurvature && n < 4))
                return false;

            int i0, i1, i2;
            double d1, d2;
            Point3d pRef;
            Vector3d inwardT;
            Vector3d kRef = Vector3d.Zero;

            if (!atEnd)
            {
                i0 = 0; i1 = 1; i2 = 2;
                double t0 = ncMod.Knots[p - 1];
                d1 = ncMod.Knots[p] - t0;
                d2 = matchCurvature ? (ncMod.Knots[p + 1] - t0) : d1;
                pRef = ncRef.PointAtStart;
                inwardT = ncRef.TangentAtStart;
                if (matchCurvature) kRef = ncRef.CurvatureAt(ncRef.Domain.T0);
            }
            else
            {
                i0 = n - 1; i1 = n - 2; i2 = n - 3;
                double t1 = ncMod.Knots[n - 1];
                d1 = t1 - ncMod.Knots[n - 2];
                d2 = matchCurvature ? (t1 - ncMod.Knots[n - 3]) : d1;
                pRef = ncRef.PointAtEnd;
                inwardT = -ncRef.TangentAtEnd;
                if (matchCurvature) kRef = ncRef.CurvatureAt(ncRef.Domain.T1);
            }

            if (!inwardT.Unitize() || d1 <= RhinoMath.ZeroTolerance || (matchCurvature && d2 <= RhinoMath.ZeroTolerance))
                return false;

            double w0 = ncMod.Points.GetWeight(i0);
            double w1 = ncMod.Points.GetWeight(i1);
            if (w0 <= RhinoMath.ZeroTolerance || w1 <= RhinoMath.ZeroTolerance)
                return false;

            Point3d curP1 = ncMod.Points[i1].Location;
            double l1 = (curP1 - pRef) * inwardT;
            if (l1 <= RhinoMath.ZeroTolerance)
                return false;

            Point3d newP1 = pRef + (l1 * inwardT);

            if (ncMod.IsRational)
            {
                ncMod.Points.SetPoint(i0, pRef, w0);
                ncMod.Points.SetPoint(i1, newP1, w1);
            }
            else
            {
                ncMod.Points.SetPoint(i0, pRef);
                ncMod.Points.SetPoint(i1, newP1);
            }

            if (matchCurvature)
            {
                double w2 = ncMod.Points.GetWeight(i2);
                if (w2 <= RhinoMath.ZeroTolerance)
                    return false;

                Vector3d kPerp = kRef - (kRef * inwardT) * inwardT;
                Point3d curP2 = ncMod.Points[i2].Location;
                double tau2 = (curP2 - pRef) * inwardT;
                double coeff = ((double)p / (p - 1.0)) * (d2 / d1) * ((w1 * w1) / (w0 * w2)) * (l1 * l1);
                Point3d newP2 = pRef + (tau2 * inwardT) + (coeff * kPerp);
                if (!newP2.IsValid)
                    return false;

                if (ncMod.IsRational)
                    ncMod.Points.SetPoint(i2, newP2, w2);
                else
                    ncMod.Points.SetPoint(i2, newP2);
            }

            return ncMod.IsValid;
        }

        private static bool VerifyEndConditionsPreserved(NurbsCurve ncMod, NurbsCurve ncRef, PreserveEndType type)
        {
            return IsEndConditionSatisfied(ncMod, ncRef, atEnd: false, type) &&
                   IsEndConditionSatisfied(ncMod, ncRef, atEnd: true, type);
        }

        private static bool IsEndConditionSatisfied(NurbsCurve ncMod, NurbsCurve ncRef, bool atEnd, PreserveEndType type)
        {
            var doc = RhinoDoc.ActiveDoc;
            double docAbsTol = doc != null && doc.ModelAbsoluteTolerance > 0.0
                ? doc.ModelAbsoluteTolerance
                : 1e-3;
            double docAngRad = doc != null && doc.ModelAngleToleranceRadians > 0.0
                ? doc.ModelAngleToleranceRadians
                : RhinoMath.ToRadians(1.0);
            double docRelTol = doc != null && doc.ModelRelativeTolerance > 0.0
                ? doc.ModelRelativeTolerance
                : 0.01;
            double posTol = Math.Max(0.01 * docAbsTol, 1e-6);
            double angTol = Math.Max(0.1 * docAngRad, 1e-6);
            double curvTol = Math.Max(0.1 * docRelTol, 1e-6);

            Point3d pRef = atEnd ? ncRef.PointAtEnd : ncRef.PointAtStart;
            Point3d pMod = atEnd ? ncMod.PointAtEnd : ncMod.PointAtStart;
            if (pRef.DistanceTo(pMod) > posTol)
                return false;

            Vector3d tRef = atEnd ? ncRef.TangentAtEnd : ncRef.TangentAtStart;
            Vector3d tMod = atEnd ? ncMod.TangentAtEnd : ncMod.TangentAtStart;
            if (Vector3d.VectorAngle(tRef, tMod) > angTol)
                return false;

            if (type == PreserveEndType.Curvature)
            {
                double tRefParam = atEnd ? ncRef.Domain.T1 : ncRef.Domain.T0;
                double tModParam = atEnd ? ncMod.Domain.T1 : ncMod.Domain.T0;
                if (!CurvaturesMatch(ncRef.CurvatureAt(tRefParam), ncMod.CurvatureAt(tModParam), curvTol))
                    return false;
            }

            return true;
        }

        private static bool CurvaturesMatch(Vector3d kRef, Vector3d kMod, double relTol)
        {
            double maxLen = Math.Max(kRef.Length, kMod.Length);
            if (maxLen <= 1e-7) return true;
            return (kRef - kMod).Length / maxLen <= relTol;
        }

        private static double GetMaxDeviation(Curve crvA, Curve crvB, double sampleTol)
        {
            if (crvA == null || crvB == null) return double.MaxValue;
            if (Curve.GetDistancesBetweenCurves(crvA, crvB, sampleTol, out double maxDev, out _, out _, out _, out _, out _))
                return maxDev;
            return double.MaxValue;
        }

        private static void LogStrategy(string name, double dev, NurbsCurve crv, bool debug, StringBuilder log)
        {
            if (!debug) return;
            List<int> mults = new List<int>();
            for (int i = 0; i < crv.Knots.Count; i += crv.Knots.KnotMultiplicity(i))
                mults.Add(crv.Knots.KnotMultiplicity(i));

            log.AppendLine($"{name}  Dev: {dev:E3}  KnotCt: {crv.Knots.Count}  Multies: ({string.Join(",", mults)})");
        }
    }
}
