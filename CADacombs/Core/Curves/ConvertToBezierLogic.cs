using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Text;
using Rhino;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;

namespace CADacombs.Core.Curves
{
    public static class ConvertToBezierLogic
    {
        // Precomputed 17-point uniform grid (u = 0, 1/16, ..., 1) cubic Bernstein basis weights
        // for fast, globally convergent point-to-cubic-Bezier closest-point seeding.
        private const int CoarseGridCount = 17;
        private static readonly double[] CoarseU = BuildCoarseU();
        private static readonly double[] CoarseB0 = BuildCoarseBasis(0);
        private static readonly double[] CoarseB1 = BuildCoarseBasis(1);
        private static readonly double[] CoarseB2 = BuildCoarseBasis(2);
        private static readonly double[] CoarseB3 = BuildCoarseBasis(3);

        private static double[] BuildCoarseU()
        {
            var arr = new double[CoarseGridCount];
            for (int i = 0; i < CoarseGridCount; i++)
                arr[i] = i / (double)(CoarseGridCount - 1);
            return arr;
        }

        private static double[] BuildCoarseBasis(int idx)
        {
            var arr = new double[CoarseGridCount];
            for (int i = 0; i < CoarseGridCount; i++)
            {
                double u = i / (double)(CoarseGridCount - 1);
                double om = 1.0 - u;
                if (idx == 0) arr[i] = om * om * om;
                else if (idx == 1) arr[i] = 3.0 * om * om * u;
                else if (idx == 2) arr[i] = 3.0 * om * u * u;
                else arr[i] = u * u * u;
            }
            return arr;
        }

        public static List<int> ParseDegreesString(string input, int minDegree = 2)
        {
            if (string.IsNullOrWhiteSpace(input)) return new List<int>();

            return input.Where(c => char.IsDigit(c))
                        .Select(c => int.Parse(c.ToString()))
                        .Where(d => d >= minDegree)
                        .Distinct()
                        .ToList();
        }

        // Backward-compatible 12-parameter entry point (used by SimplifyCrvLogic & regression suite)
        public static (NurbsCurve Bezier, double Deviation, string Log) TryConvert(
            Curve crvIn, List<int> targetDegrees, bool limitDev, double devTol,
            KnotRemovalUtils.PreserveEndType preserveEnds, bool convertToNonrational,
            bool includeLines, bool includeArcs, bool includeOtherConical,
            bool includeRational, bool includeBeziers, bool debug = false)
        {
            var res = TryConvertCore(
                crvIn, targetDegrees, limitDev, devTol, preserveEnds, convertToNonrational,
                includeLines, includeArcs, includeOtherConical, includeRational, includeBeziers,
                debug, trackBestFailureDev: false, matchInputDegree: false);
            return (res.Bezier, res.Deviation, res.Log);
        }

        // 13-parameter fast entry point supporting MatchInputDegree (preserves fast early-rejection)
        public static (NurbsCurve Bezier, double Deviation, string Log) TryConvert(
            Curve crvIn, List<int> targetDegrees, bool limitDev, double devTol,
            KnotRemovalUtils.PreserveEndType preserveEnds, bool convertToNonrational,
            bool includeLines, bool includeArcs, bool includeOtherConical,
            bool includeRational, bool includeBeziers, bool debug, bool matchInputDegree)
        {
            var res = TryConvertCore(
                crvIn, targetDegrees, limitDev, devTol, preserveEnds, convertToNonrational,
                includeLines, includeArcs, includeOtherConical, includeRational, includeBeziers,
                debug, trackBestFailureDev: false, matchInputDegree: matchInputDegree,
                preserveEndG3: false, shapeReference: null);
            return (res.Bezier, res.Deviation, res.Log);
        }

        // 15-parameter entry point supporting exact 3D G3 end preservation (deg >= 7) and pre-smoothed shape reference
        public static (NurbsCurve Bezier, double Deviation, string Log) TryConvert(
            Curve crvIn, List<int> targetDegrees, bool limitDev, double devTol,
            KnotRemovalUtils.PreserveEndType preserveEnds, bool convertToNonrational,
            bool includeLines, bool includeArcs, bool includeOtherConical,
            bool includeRational, bool includeBeziers, bool debug,
            bool matchInputDegree, bool preserveEndG3, Curve shapeReference = null)
        {
            var effPreserve = preserveEndG3 ? KnotRemovalUtils.PreserveEndType.Curvature : preserveEnds;
            var res = TryConvertCore(
                crvIn, targetDegrees, limitDev, devTol, effPreserve, convertToNonrational,
                includeLines, includeArcs, includeOtherConical, includeRational, includeBeziers,
                debug, trackBestFailureDev: false, matchInputDegree: matchInputDegree,
                preserveEndG3: preserveEndG3, shapeReference: shapeReference);
            return (res.Bezier, res.Deviation, res.Log);
        }

        /// <summary>
        /// Returns true when crvIn is a rational NURBS representation of an exact conic section
        /// (circular arc/circle, elliptical arc/ellipse, parabola, or hyperbola).
        /// </summary>
        public static bool IsRationalConic(Curve crvIn)
        {
            if (crvIn == null) return false;
            NurbsCurve nc = crvIn as NurbsCurve;
            if (nc == null || !nc.IsRational) return false;
            if (crvIn.IsLinear(RhinoMath.ZeroTolerance)) return false;

            return crvIn.IsArc(RhinoMath.ZeroTolerance) ||
                   crvIn.IsEllipse(RhinoMath.ZeroTolerance) ||
                   IsParabolaOrHyperbola(crvIn);
        }

        private static bool HasUniformWeights(NurbsCurve nc)
        {
            if (nc == null || !nc.IsRational || nc.Points.Count == 0)
                return true;

            double w0 = nc.Points[0].Weight;
            if (w0 <= RhinoMath.ZeroTolerance)
                return false;

            double tol = 1e-12 * Math.Max(1.0, Math.Abs(w0));
            for (int i = 1; i < nc.Points.Count; i++)
            {
                if (Math.Abs(nc.Points[i].Weight - w0) > tol)
                    return false;
            }
            return true;
        }

        // Backward-compatible 12-parameter detailed entry point
        public static (NurbsCurve Bezier, double Deviation, bool WasSkipped, string Log) TryConvertDetailed(
            Curve crvIn, List<int> targetDegrees, bool limitDev, double devTol,
            KnotRemovalUtils.PreserveEndType preserveEnds, bool convertToNonrational,
            bool includeLines, bool includeArcs, bool includeOtherConical,
            bool includeRational, bool includeBeziers, bool debug = false)
        {
            return TryConvertCore(
                crvIn, targetDegrees, limitDev, devTol, preserveEnds, convertToNonrational,
                includeLines, includeArcs, includeOtherConical, includeRational, includeBeziers,
                debug, trackBestFailureDev: true, matchInputDegree: false);
        }

        // 13-parameter detailed entry point supporting MatchInputDegree
        public static (NurbsCurve Bezier, double Deviation, bool WasSkipped, string Log) TryConvertDetailed(
            Curve crvIn, List<int> targetDegrees, bool limitDev, double devTol,
            KnotRemovalUtils.PreserveEndType preserveEnds, bool convertToNonrational,
            bool includeLines, bool includeArcs, bool includeOtherConical,
            bool includeRational, bool includeBeziers, bool debug, bool matchInputDegree)
        {
            return TryConvertCore(
                crvIn, targetDegrees, limitDev, devTol, preserveEnds, convertToNonrational,
                includeLines, includeArcs, includeOtherConical, includeRational, includeBeziers,
                debug, trackBestFailureDev: true, matchInputDegree: matchInputDegree);
        }

        private static (NurbsCurve Bezier, double Deviation, bool WasSkipped, string Log) TryConvertCore(
            Curve crvIn, List<int> targetDegrees, bool limitDev, double devTol,
            KnotRemovalUtils.PreserveEndType preserveEnds, bool convertToNonrational,
            bool includeLines, bool includeArcs, bool includeOtherConical,
            bool includeRational, bool includeBeziers, bool debug,
            bool trackBestFailureDev, bool matchInputDegree,
            bool preserveEndG3 = false, Curve shapeReference = null)
        {
            if (crvIn == null)
                return (null, 0.0, true, "Input is null.");

            if (!matchInputDegree && (targetDegrees == null || targetDegrees.Count == 0))
                return (null, 0.0, true, "No target degrees provided.");

            StringBuilder log = new StringBuilder();
            Stopwatch sw = new Stopwatch();
            if (debug) sw.Start();

            var doc = RhinoDoc.ActiveDoc;
            double docTol = doc != null && doc.ModelAbsoluteTolerance > 0.0 ? doc.ModelAbsoluteTolerance : 1e-3;
            double docAngRad = doc != null && doc.ModelAngleToleranceRadians > 0.0 ? doc.ModelAngleToleranceRadians : RhinoMath.ToRadians(1.0);
            double docRelTol = doc != null && doc.ModelRelativeTolerance > 0.0 ? doc.ModelRelativeTolerance : 0.01;

            double activeDevTol = limitDev ? devTol : double.MaxValue;
            double distTol = Math.Max(1e-7, Math.Min(0.1 * activeDevTol, 0.1 * docTol));
            double angTol = Math.Max(0.1 * docAngRad, 1e-6);
            double curvTol = Math.Max(0.1 * docRelTol, 1e-6);
            double bestFailedDev = double.MaxValue;

            NurbsCurve ncIn = null;
            bool ownsNcIn = false;

            try
            {
                // 1. Mutually exclusive classification: once matched, either skip or proceed to conversion.
                bool deferBezierSkipCheck = false;
                if (crvIn is LineCurve || crvIn.IsLinear())
                {
                    if (!includeLines) return (null, 0.0, true, "Skipped linear curve.");
                }
                else if (crvIn is ArcCurve || crvIn.IsArc())
                {
                    if (!includeArcs) return (null, 0.0, true, "Skipped arc curve.");
                }
                else if (crvIn.IsEllipse() || IsParabolaOrHyperbola(crvIn))
                {
                    // INVARIANT: Every non-rational Degree-2 Bezier is geometrically a parabola (wNorm == 1).
                    // When OtherConical=No and Beziers=Yes, defer non-rational single-span Beziers to the
                    // Bezier target-degree check so they can still elevate/convert while rational conics stay skipped.
                    bool isNonRatBezier = crvIn is NurbsCurve bc && !bc.IsRational && bc.SpanCount == 1;
                    if (!includeOtherConical)
                    {
                        if (isNonRatBezier && includeBeziers)
                            deferBezierSkipCheck = true;
                        else
                            return (null, 0.0, true, "Skipped conical curve.");
                    }
                }
                else
                {
                    ncIn = crvIn as NurbsCurve ?? crvIn.ToNurbsCurve();
                    if (ncIn == null) return (null, 0.0, true, "Failed to convert to NurbsCurve.");
                    ownsNcIn = !ReferenceEquals(ncIn, crvIn);

                    if (ncIn.IsRational)
                    {
                        if (!includeRational) return (null, 0.0, true, "Skipped rational curve.");
                    }
                    else if (ncIn.SpanCount == 1)
                    {
                        deferBezierSkipCheck = true;
                    }
                }

                if (ncIn == null)
                {
                    ncIn = crvIn.ToNurbsCurve();
                    if (ncIn == null) return (null, 0.0, true, "Failed to convert to NurbsCurve.");
                    ownsNcIn = !ReferenceEquals(ncIn, crvIn);
                }

                Curve evalRef = (shapeReference != null && shapeReference.IsValid) ? shapeReference : crvIn;

                // 2. Resolve active target degrees
                int minAllowedDeg = preserveEndG3
                    ? 7
                    : (preserveEnds == KnotRemovalUtils.PreserveEndType.Curvature
                        ? 5
                        : (matchInputDegree && ncIn.Degree == 1 ? 1 : 2));

                List<int> activeTargets;
                if (matchInputDegree)
                {
                    if (ncIn.Degree < minAllowedDeg)
                        return (null, 0.0, true, $"Input degree {ncIn.Degree} is below minimum degree {minAllowedDeg} required for {preserveEnds}.");
                    activeTargets = new List<int> { ncIn.Degree };
                }
                else
                {
                    activeTargets = targetDegrees
                        .Where(d => d >= minAllowedDeg)
                        .Distinct()
                        .OrderBy(d => d)
                        .ToList();
                    if (activeTargets.Count == 0)
                        return (null, 0.0, true, $"No target degrees >= {minAllowedDeg} available for {preserveEnds}.");
                }

                if (deferBezierSkipCheck && activeTargets.Contains(ncIn.Degree) && !includeBeziers)
                    return (null, 0.0, true, $"Already a degree {ncIn.Degree} Bezier.");

                bool isAlreadyValidBezier = ncIn.SpanCount == 1 && (!convertToNonrational || !ncIn.IsRational);
                if (matchInputDegree && isAlreadyValidBezier)
                    return (null, 0.0, true, $"Already a valid degree {ncIn.Degree} Bezier.");

                int maxTarget = activeTargets.Max();
                bool canUseKnotRemoval = ncIn.SpanCount > 1 && (!convertToNonrational || !ncIn.IsRational);
                bool preserveTans = preserveEnds != KnotRemovalUtils.PreserveEndType.None;
                bool allowEarlyReject = !trackBestFailureDev;

                int loopStartDeg = matchInputDegree ? ncIn.Degree : minAllowedDeg;
                int maxLoopDeg = matchInputDegree
                    ? ncIn.Degree
                    : (isAlreadyValidBezier ? Math.Min(maxTarget, ncIn.Degree - 1) : maxTarget);

                // 3. Ascending Degree Loop: at each degree `deg`, all applicable methods compete
                //    (Knot Removal when deg == ncIn.Degree, Analytical Cubic/G2 Fit, and Native Rebuild),
                //    selecting the valid single-span candidate with the least deviation.
                for (int deg = loopStartDeg; deg <= maxLoopDeg; deg++)
                {
                    if (!matchInputDegree && isAlreadyValidBezier && !activeTargets.Contains(deg))
                    {
                        int nextForDeg = activeTargets.Where(d => d > deg).Min();
                        if (nextForDeg >= ncIn.Degree)
                            continue;
                    }

                    bool preferFairCvs = limitDev && activeDevTol < double.MaxValue &&
                                         (preserveEnds == KnotRemovalUtils.PreserveEndType.Curvature || preserveEndG3);
                    double fairCandDevLimit = activeDevTol;
                    if (preferFairCvs)
                    {
                        double refLen = Math.Max(evalRef.GetLength(), RhinoMath.ZeroTolerance);
                        fairCandDevLimit = activeDevTol >= 0.05 * refLen ? activeDevTol : 0.50 * activeDevTol;
                    }
                    NurbsCurve bestAtDeg = null;
                    double bestAtDegDev = double.MaxValue;
                    double bestAtDegUnfair = double.MaxValue;
                    string bestAtDegLog = "";

                    void ConsiderDegreeCandidate(NurbsCurve cand, double candDev, string candLog)
                    {
                        if (cand == null) return;

                        if (candDev <= activeDevTol)
                        {
                            double candUnfair = preferFairCvs ? ComputeBezierCvUnfairness(cand) : 1.0;
                            bool candFairOk = preferFairCvs && candDev <= fairCandDevLimit;
                            bool bestFairOk = preferFairCvs && bestAtDegDev <= fairCandDevLimit;
                            bool accept;
                            if (bestAtDeg == null)
                                accept = true;
                            else if (candFairOk && bestFairOk)
                                accept = candUnfair < bestAtDegUnfair - 0.10 ||
                                         (Math.Abs(candUnfair - bestAtDegUnfair) <= 0.10 && candDev < bestAtDegDev);
                            else if (candFairOk != bestFairOk)
                                accept = candFairOk;
                            else
                                accept = candDev < bestAtDegDev;

                            if (accept)
                            {
                                bestAtDeg?.Dispose();
                                bestAtDeg = cand;
                                bestAtDegDev = candDev;
                                bestAtDegUnfair = candUnfair;
                                bestAtDegLog = candLog;
                            }
                            else
                            {
                                cand.Dispose();
                            }
                        }
                        else
                        {
                            if (trackBestFailureDev && candDev < bestFailedDev)
                                bestFailedDev = candDev;
                            cand.Dispose();
                        }
                    }

                    // Method 0: Exact de-rationalization for single-span rational-flagged curves whose weights are already uniform
                    bool exactKnotCollapse = false;
                    if (convertToNonrational && ncIn.SpanCount == 1 && ncIn.IsRational && deg == ncIn.Degree && HasUniformWeights(ncIn))
                    {
                        long tNr = sw.ElapsedMilliseconds;
                        var nonRatCand = ncIn.DuplicateCurve() as NurbsCurve;
                        if (nonRatCand != null &&
                            nonRatCand.Points.MakeNonRational() &&
                            nonRatCand.IsValid &&
                            !nonRatCand.IsRational &&
                            VerifyBezierEndContinuity(crvIn, nonRatCand, preserveEnds, angTol, curvTol, preserveEndG3) &&
                            Curve.GetDistancesBetweenCurves(evalRef, nonRatCand, distTol, out double nrDev, out _, out _, out _, out _, out _))
                        {
                            NurbsCurve acceptedNr = nonRatCand;
                            nonRatCand = null;
                            ConsiderDegreeCandidate(
                                acceptedNr, nrDev,
                                $"Uniform-weight MakeNonRational deg {deg} succeeded in {sw.ElapsedMilliseconds - tNr}ms. Dev: {nrDev:E3}");

                            if (bestAtDeg != null && limitDev && bestAtDegDev <= Math.Max(1e-7, 0.02 * activeDevTol))
                                exactKnotCollapse = true;
                        }
                        nonRatCand?.Dispose();
                    }

                    // Method A: Same-Degree Knot Removal (when multi-span and deg == ncIn.Degree)
                    if (!exactKnotCollapse && canUseKnotRemoval && deg == ncIn.Degree)
                    {
                        long t0 = sw.ElapsedMilliseconds;
                        double krTol = trackBestFailureDev ? double.MaxValue : activeDevTol;
                        var optResult = KnotRemovalUtils.OptimizeKnots(ncIn, krTol, preserveEnds, debug);

                        if (optResult.OptimizedCurve != null)
                        {
                            bool isNewInst = !ReferenceEquals(optResult.OptimizedCurve, ncIn) &&
                                             !ReferenceEquals(optResult.OptimizedCurve, crvIn);

                            if (optResult.OptimizedCurve.IsValid &&
                                optResult.OptimizedCurve.SpanCount == 1 &&
                                (!convertToNonrational || !optResult.OptimizedCurve.IsRational) &&
                                VerifyBezierEndContinuity(crvIn, optResult.OptimizedCurve, preserveEnds, angTol, curvTol, preserveEndG3) &&
                                Curve.GetDistancesBetweenCurves(evalRef, optResult.OptimizedCurve, distTol, out double krDev, out _, out _, out _, out _, out _))
                            {
                                NurbsCurve krCand = isNewInst
                                    ? optResult.OptimizedCurve
                                    : (NurbsCurve)optResult.OptimizedCurve.DuplicateCurve();
                                isNewInst = false; // ownership transferred to ConsiderDegreeCandidate

                                ConsiderDegreeCandidate(
                                    krCand, krDev,
                                    $"Knot removal deg {deg} succeeded in {sw.ElapsedMilliseconds - t0}ms. Dev: {krDev:E3}");

                                if (bestAtDeg != null && limitDev && bestAtDegDev <= Math.Max(1e-7, 0.02 * activeDevTol) &&
                                    (!preferFairCvs || bestAtDegUnfair <= 1.35))
                                {
                                    exactKnotCollapse = true;
                                }
                            }

                            if (isNewInst)
                                optResult.OptimizedCurve.Dispose();
                        }
                    }

                    // Method B: Analytical Cubic Bulge Fit (deg == 3), G2 Bezier Fit (deg >= 5), or G3 Bezier Fit (deg >= 7)
                    if (!exactKnotCollapse)
                    {
                        if (preserveEndG3 && deg >= 7)
                        {
                            long tG3 = sw.ElapsedMilliseconds;
                            var g3Bez = TryG3BezierFit(crvIn, evalRef, deg, distTol, activeDevTol, docAngRad, docRelTol, out double g3Dev, allowEarlyReject);
                            if (g3Bez != null)
                            {
                                ConsiderDegreeCandidate(
                                    g3Bez, g3Dev,
                                    $"G3 Bezier deg {deg} fit succeeded in {sw.ElapsedMilliseconds - tG3}ms. Dev: {g3Dev:E3}");
                            }

                            if (!ReferenceEquals(evalRef, crvIn))
                            {
                                var g3Direct = TryG3BezierFit(crvIn, crvIn, deg, distTol, activeDevTol, docAngRad, docRelTol, out _, allowEarlyReject);
                                if (g3Direct != null)
                                {
                                    if (Curve.GetDistancesBetweenCurves(evalRef, g3Direct, distTol, out double g3DirRefDev, out _, out _, out _, out _, out _))
                                    {
                                        ConsiderDegreeCandidate(
                                            g3Direct, g3DirRefDev,
                                            $"G3 Bezier deg {deg} direct fit succeeded. Dev: {g3DirRefDev:E3}");
                                    }
                                    else
                                    {
                                        g3Direct.Dispose();
                                    }
                                }
                            }
                        }
                        else if (deg == 3 && preserveEnds != KnotRemovalUtils.PreserveEndType.Curvature)
                        {
                            long t1 = sw.ElapsedMilliseconds;
                            var cubic = TryCubicBulgeFit(crvIn, distTol, activeDevTol, out double cubicDev, allowEarlyReject);
                            if (cubic != null)
                            {
                                ConsiderDegreeCandidate(
                                    cubic, cubicDev,
                                    $"Cubic Fit succeeded in {sw.ElapsedMilliseconds - t1}ms. Dev: {cubicDev:E3}");
                            }
                        }
                        else if (preserveEnds == KnotRemovalUtils.PreserveEndType.Curvature && deg >= 5)
                        {
                            long tG2 = sw.ElapsedMilliseconds;
                            var g2Bez = TryG2BezierFit(crvIn, deg, distTol, activeDevTol, docAngRad, docRelTol, out double g2Dev, allowEarlyReject, evalRef);
                            if (g2Bez != null)
                            {
                                ConsiderDegreeCandidate(
                                    g2Bez, g2Dev,
                                    $"G2 Bezier deg {deg} fit succeeded in {sw.ElapsedMilliseconds - tG2}ms. Dev: {g2Dev:E3}");
                            }

                            if (!ReferenceEquals(evalRef, crvIn))
                            {
                                var g2Direct = TryG2BezierFit(crvIn, deg, distTol, activeDevTol, docAngRad, docRelTol, out _, allowEarlyReject, crvIn);
                                if (g2Direct != null)
                                {
                                    if (Curve.GetDistancesBetweenCurves(evalRef, g2Direct, distTol, out double g2DirRefDev, out _, out _, out _, out _, out _))
                                    {
                                        ConsiderDegreeCandidate(
                                            g2Direct, g2DirRefDev,
                                            $"G2 Bezier deg {deg} direct fit succeeded. Dev: {g2DirRefDev:E3}");
                                    }
                                    else
                                    {
                                        g2Direct.Dispose();
                                    }
                                }
                            }
                        }
                    }

                    // Method C: Native OpenNURBS Rebuild (competes whenever no exact collapse or alternative fit may improve; skipped for G3)
                    if (!exactKnotCollapse && !preserveEndG3)
                    {
                        long t2 = sw.ElapsedMilliseconds;
                        var rebuilt = ncIn.Rebuild(deg + 1, deg, preserveTans);
                        if (rebuilt != null && rebuilt.IsValid)
                        {
                            bool endCondPassed = rebuilt.SpanCount == 1 && (!convertToNonrational || !rebuilt.IsRational);
                            if (endCondPassed && preserveEnds == KnotRemovalUtils.PreserveEndType.Curvature)
                            {
                                bool startOk = rebuilt.SetEndCondition(false, NurbsCurve.NurbsCurveEndConditionType.Curvature,
                                    rebuilt.PointAtStart, crvIn.TangentAtStart, crvIn.CurvatureAt(crvIn.Domain.T0));
                                bool endOk = rebuilt.SetEndCondition(true, NurbsCurve.NurbsCurveEndConditionType.Curvature,
                                    rebuilt.PointAtEnd, crvIn.TangentAtEnd, crvIn.CurvatureAt(crvIn.Domain.T1));
                                endCondPassed = startOk && endOk && rebuilt.SpanCount == 1 && (!convertToNonrational || !rebuilt.IsRational);
                            }

                            if (endCondPassed &&
                                VerifyBezierEndContinuity(crvIn, rebuilt, preserveEnds, angTol, curvTol, preserveEndG3) &&
                                Curve.GetDistancesBetweenCurves(evalRef, rebuilt, distTol, out double rebDev, out _, out _, out _, out _, out _))
                            {
                                NurbsCurve rebCand = rebuilt;
                                rebuilt = null;
                                ConsiderDegreeCandidate(
                                    rebCand, rebDev,
                                    $"Rebuild deg {deg} succeeded in {sw.ElapsedMilliseconds - t2}ms. Dev: {rebDev:E3}");
                            }
                        }
                        rebuilt?.Dispose();
                    }

                    if (bestAtDeg != null)
                    {
                        if (activeTargets.Contains(deg))
                        {
                            if (debug) log.AppendLine(bestAtDegLog);
                            return (bestAtDeg, bestAtDegDev, false, log.ToString());
                        }
                        else
                        {
                            int nextAllowed = activeTargets.Where(d => d > deg).Min();
                            if (isAlreadyValidBezier && nextAllowed >= ncIn.Degree)
                            {
                                bestAtDeg.Dispose();
                                continue;
                            }

                            bestAtDeg.IncreaseDegree(nextAllowed);
                            if (debug) log.AppendLine(bestAtDegLog + $" -> Elevated to Degree {nextAllowed}");
                            return (bestAtDeg, bestAtDegDev, false, log.ToString());
                        }
                    }
                }

                // 4. Exact Degree Elevation for existing valid Beziers whose degree isn't in targetDegrees
                if (!matchInputDegree && isAlreadyValidBezier)
                {
                    if (activeTargets.Contains(ncIn.Degree))
                    {
                        if (debug) log.AppendLine($"Already a valid degree {ncIn.Degree} Bezier; no lower target degree met tolerance.");
                        double failDev = (trackBestFailureDev && bestFailedDev < double.MaxValue) ? bestFailedDev : 0.0;
                        bool skipped = !trackBestFailureDev || bestFailedDev == double.MaxValue;
                        return (null, failDev, skipped, log.ToString());
                    }
                    else if (ncIn.Degree < maxTarget)
                    {
                        int nextAllowed = activeTargets.Where(d => d > ncIn.Degree).Min();
                        var elevated = ncIn.DuplicateCurve() as NurbsCurve;
                        if (elevated != null && elevated.IncreaseDegree(nextAllowed))
                        {
                            if (debug) log.AppendLine($"Exact degree elevation from {ncIn.Degree} to {nextAllowed} succeeded. Dev: 0.000E+000");
                            return (elevated, 0.0, false, log.ToString());
                        }
                        elevated?.Dispose();
                    }
                }

                if (debug) { sw.Stop(); log.AppendLine($"Total process failed after {sw.ElapsedMilliseconds}ms."); }
                double outFailDev = (trackBestFailureDev && bestFailedDev < double.MaxValue) ? bestFailedDev : 0.0;
                return (null, outFailDev, false, log.ToString());
            }
            finally
            {
                if (ownsNcIn) ncIn?.Dispose();
            }
        }

        private static bool VerifyBezierEndContinuity(
            Curve crvIn,
            NurbsCurve cand,
            KnotRemovalUtils.PreserveEndType preserveEnds,
            double angTolRad,
            double curvRelTol,
            bool preserveEndG3 = false)
        {
            if (cand == null) return false;

            if (preserveEndG3)
                return VerifyEndG3Continuity(crvIn, cand, angTolRad, curvRelTol);

            if (preserveEnds != KnotRemovalUtils.PreserveEndType.None)
            {
                if (Vector3d.VectorAngle(crvIn.TangentAtStart, cand.TangentAtStart) > angTolRad ||
                    Vector3d.VectorAngle(crvIn.TangentAtEnd, cand.TangentAtEnd) > angTolRad)
                {
                    return false;
                }
            }

            if (preserveEnds == KnotRemovalUtils.PreserveEndType.Curvature)
            {
                if (!CurvatureMatches(crvIn.CurvatureAt(crvIn.Domain.T0), cand.CurvatureAt(cand.Domain.T0), curvRelTol) ||
                    !CurvatureMatches(crvIn.CurvatureAt(crvIn.Domain.T1), cand.CurvatureAt(cand.Domain.T1), curvRelTol))
                {
                    return false;
                }
            }

            return true;
        }

        private static bool VerifyEndG3Continuity(Curve crvIn, NurbsCurve cand, double angTolRad, double curvRelTol)
        {
            if (!TryExtractIntrinsicG3(crvIn, false, false, out _, out Vector3d t0In, out Vector3d k0In, out Vector3d j0In) ||
                !TryExtractIntrinsicG3(cand, false, false, out _, out Vector3d t0Out, out Vector3d k0Out, out Vector3d j0Out) ||
                !TryExtractIntrinsicG3(crvIn, true, false, out _, out Vector3d t1In, out Vector3d k1In, out Vector3d j1In) ||
                !TryExtractIntrinsicG3(cand, true, false, out _, out Vector3d t1Out, out Vector3d k1Out, out Vector3d j1Out))
            {
                return false;
            }

            if (Vector3d.VectorAngle(t0In, t0Out) > angTolRad ||
                Vector3d.VectorAngle(t1In, t1Out) > angTolRad)
            {
                return false;
            }

            if (!CurvatureMatches(k0In, k0Out, curvRelTol) ||
                !CurvatureMatches(k1In, k1Out, curvRelTol))
            {
                return false;
            }

            return JerkMatches(j0In, j0Out, curvRelTol) &&
                   JerkMatches(j1In, j1Out, curvRelTol);
        }

        private static bool TryExtractIntrinsicG3(
            Curve crv,
            bool atT1,
            bool reverseFlow,
            out Point3d pt,
            out Vector3d unitTan,
            out Vector3d curvVec,
            out Vector3d jerkPerp)
        {
            pt = Point3d.Unset;
            unitTan = Vector3d.Unset;
            curvVec = Vector3d.Zero;
            jerkPerp = Vector3d.Zero;
            if (crv == null) return false;

            double t = atT1 ? crv.Domain.T1 : crv.Domain.T0;
            CurveEvaluationSide side = atT1 ? CurveEvaluationSide.Below : CurveEvaluationSide.Above;
            Vector3d[] der = crv.DerivativeAt(t, 3, side);
            if (der == null || der.Length < 2)
                return false;

            pt = new Point3d(der[0].X, der[0].Y, der[0].Z);
            Vector3d r1 = der[1];
            Vector3d r2 = der.Length > 2 ? der[2] : Vector3d.Zero;
            Vector3d r3 = der.Length > 3 ? der[3] : Vector3d.Zero;

            if (reverseFlow)
            {
                r1 = -r1;
                r3 = -r3;
            }

            double v = r1.Length;
            if (v <= RhinoMath.ZeroTolerance)
                return false;

            unitTan = r1 / v;
            double vp = r2 * unitTan;
            curvVec = (r2 - vp * unitTan) / (v * v);
            curvVec -= (curvVec * unitTan) * unitTan;

            Vector3d r3Perp = r3 - (r3 * unitTan) * unitTan;
            jerkPerp = (r3Perp - (3.0 * v * vp) * curvVec) / (v * v * v);
            jerkPerp -= (jerkPerp * unitTan) * unitTan;
            return true;
        }

        /// <summary>
        /// Maps each interior sample's chord-axis progression onto the natural Bernstein step curve
        /// Phi_m^d(u) = sum_{i=m}^d binom(d, i) (1-u)^(d-i) u^i (m = 3 for G2, m = 4 for G3) so
        /// flat-boundary osculating fits start aligned in height on iteration 0.
        /// </summary>
        private static double[] BuildBernsteinStepParams(
            Point3d[] samples,
            Point3d p0,
            Point3d pd,
            double[] fallbackU,
            int deg,
            int stepOrderM,
            double[] binom)
        {
            int nInner = samples.Length - 2;
            var uOut = new double[nInner];
            Vector3d chordVec = pd - p0;
            double chordLenSq = chordVec.SquareLength;
            if (chordLenSq <= RhinoMath.ZeroTolerance)
            {
                Array.Copy(fallbackU, uOut, nInner);
                return uOut;
            }

            for (int k = 0; k < nInner; k++)
            {
                double prog = ((samples[k + 1] - p0) * chordVec) / chordLenSq;
                if (prog <= 1e-4 || prog >= 1.0 - 1e-4)
                {
                    uOut[k] = fallbackU[k];
                    continue;
                }

                double lo = 0.0, hi = 1.0;
                for (int it = 0; it < 18; it++)
                {
                    double mid = 0.5 * (lo + hi);
                    double om = 1.0 - mid;
                    double phi = 0.0;
                    for (int i = stepOrderM; i <= deg; i++)
                        phi += binom[i] * Math.Pow(om, deg - i) * Math.Pow(mid, i);

                    if (phi < prog) lo = mid;
                    else hi = mid;
                }
                uOut[k] = 0.5 * (lo + hi);
            }
            return uOut;
        }

        private static bool IsParabolaOrHyperbola(Curve crvIn)
        {
            if (crvIn == null || crvIn.IsLinear(RhinoMath.ZeroTolerance))
                return false;

            // Stage A: Fast-path for single-span degree-2 NurbsCurve
            if (crvIn is NurbsCurve nc && nc.SpanCount == 1 && nc.Degree == 2 && nc.Points.Count == 3)
            {
                double w0 = nc.Points[0].Weight;
                double w1 = nc.Points[1].Weight;
                double w2 = nc.Points[2].Weight;

                if (w0 > RhinoMath.ZeroTolerance && w2 > RhinoMath.ZeroTolerance)
                {
                    double wNorm = w1 / Math.Sqrt(w0 * w2);
                    if (wNorm >= 1.0 - RhinoMath.ZeroTolerance)
                        return true;
                }
            }

            // Stage B: Shape-based fallback (handles degree-elevated or multi-span parabolas/hyperbolas)
            if (!crvIn.TryGetPlane(out Plane plane, RhinoMath.ZeroTolerance))
                return false;

            Point3d p0 = crvIn.PointAtStart;
            Point3d p2 = crvIn.PointAtEnd;
            Vector3d t0 = crvIn.TangentAtStart;
            Vector3d t2 = crvIn.TangentAtEnd;

            Line line0 = new Line(p0, p0 + t0);
            Line line2 = new Line(p2, p2 + t2);

            if (!Intersection.LineLine(line0, line2, out double a, out double b, RhinoMath.ZeroTolerance, false))
                return false;

            // Apex must lie forward along start tangent and backward along end tangent
            if (a <= RhinoMath.ZeroTolerance || b >= -RhinoMath.ZeroTolerance)
                return false;

            Point3d ptA = line0.PointAt(a);
            Point3d ptB = line2.PointAt(b);
            if (ptA.DistanceTo(ptB) > RhinoMath.ZeroTolerance)
                return false;

            Point3d p1 = 0.5 * (ptA + ptB);
            Point3d mid = crvIn.PointAt(crvIn.Domain.Mid);

            // Compute barycentric coordinates (u, v, w) of mid in triangle (p0, p1, p2) in the curve's plane
            plane.ClosestParameter(p0, out double x0, out double y0);
            plane.ClosestParameter(p1, out double x1, out double y1);
            plane.ClosestParameter(p2, out double x2, out double y2);
            plane.ClosestParameter(mid, out double xm, out double ym);

            double det = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2);
            if (Math.Abs(det) <= RhinoMath.ZeroTolerance)
                return false;

            double u = ((y1 - y2) * (xm - x2) + (x2 - x1) * (ym - y2)) / det;
            double v = ((y2 - y0) * (xm - x2) + (x0 - x2) * (ym - y2)) / det;
            double w = 1.0 - u - v;

            if (u <= RhinoMath.ZeroTolerance || v <= RhinoMath.ZeroTolerance || w <= RhinoMath.ZeroTolerance)
                return false;

            double w1Candidate = v / (2.0 * Math.Sqrt(u * w));
            if (w1Candidate < 1.0 - RhinoMath.ZeroTolerance)
                return false;

            using (var candidate = new NurbsCurve(3, true, 3, 3))
            {
                candidate.Points.SetPoint(0, p0, 1.0);
                candidate.Points.SetPoint(1, p1, w1Candidate);
                candidate.Points.SetPoint(2, p2, 1.0);
                candidate.Knots.CreateUniformKnots(1.0);

                if (!candidate.IsValid)
                    return false;

                if (Curve.GetDistancesBetweenCurves(crvIn, candidate, RhinoMath.ZeroTolerance, out double maxDev, out _, out _, out _, out _, out _))
                {
                    return maxDev <= RhinoMath.ZeroTolerance;
                }
            }

            return false;
        }

        /// <summary>
        /// Fits a G1-preserving cubic Bezier B(u; mA, mB) = [P0, P0 + mA*d*T0, P3 - mB*d*T1, P3]
        /// using alternating 2x2 Gauss-Newton least-squares seeding + fast pure-C# minimax refinement,
        /// early-exiting without native OpenNURBS calls when outside activeDevTol and verifying/polishing
        /// feasible candidates via Curve.GetDistancesBetweenCurves.
        /// </summary>
        private static NurbsCurve TryCubicBulgeFit(Curve crvIn, double distTol, double activeDevTol, out double minDev, bool allowEarlyReject = true)
        {
            minDev = double.MaxValue;

            Point3d p0 = crvIn.PointAtStart;
            Point3d p3 = crvIn.PointAtEnd;
            double chordDist = p0.DistanceTo(p3);
            if (chordDist < RhinoMath.ZeroTolerance)
                return null;

            Vector3d t0 = crvIn.TangentAtStart;
            Vector3d t1 = crvIn.TangentAtEnd;
            if (!t0.Unitize() || !t1.Unitize())
                return null;

            const int segCount = 64;
            Point3d[] samples = SampleCurveUniformly(crvIn, segCount);
            if (samples == null || samples.Length < 5)
                return null;

            int nPts = samples.Length;
            int nInner = nPts - 2;
            var uParams = new double[nPts];
            double totalChord = 0.0;
            for (int i = 1; i < nPts; i++)
            {
                totalChord += samples[i - 1].DistanceTo(samples[i]);
                uParams[i] = totalChord;
            }
            if (totalChord <= RhinoMath.ZeroTolerance)
                return null;

            for (int i = 1; i < nPts - 1; i++)
                uParams[i] /= totalChord;
            uParams[nPts - 1] = 1.0;

            // Precompute polyline segments of crvIn for fast reverse-Hausdorff check
            var polySegV = new Vector3d[nPts - 1];
            var polySegInvLen2 = new double[nPts - 1];
            for (int i = 0; i < nPts - 1; i++)
            {
                Vector3d v = samples[i + 1] - samples[i];
                polySegV[i] = v;
                double l2 = v.SquareLength;
                polySegInvLen2[i] = l2 > 1e-24 ? 1.0 / l2 : 0.0;
            }

            // Stage 1: 4 alternating iterations of closed-form 2x2 L2 solve + global closest-point re-parameterization
            double mA = 1.0 / 3.0;
            double mB = 1.0 / 3.0;
            var coarsePts = new Point3d[CoarseGridCount];

            for (int iter = 0; iter < 4; iter++)
            {
                double a11 = 0.0, a12 = 0.0, a22 = 0.0, b1 = 0.0, b2 = 0.0;

                for (int k = 1; k <= nInner; k++)
                {
                    double u = uParams[k];
                    double om = 1.0 - u;
                    double om2 = om * om;
                    double u2 = u * u;

                    double h0 = om2 * (1.0 + 2.0 * u);
                    double h3 = u2 * (3.0 - 2.0 * u);
                    Point3d basePt = new Point3d(
                        h0 * p0.X + h3 * p3.X,
                        h0 * p0.Y + h3 * p3.Y,
                        h0 * p0.Z + h3 * p3.Z);

                    Vector3d r = samples[k] - basePt;
                    Vector3d vA = (3.0 * om2 * u * chordDist) * t0;
                    Vector3d vB = (-3.0 * om * u2 * chordDist) * t1;

                    a11 += vA * vA;
                    a12 += vA * vB;
                    a22 += vB * vB;
                    b1 += vA * r;
                    b2 += vB * r;
                }

                double det = a11 * a22 - a12 * a12;
                if (Math.Abs(det) > 1e-18)
                {
                    double solvedA = (b1 * a22 - b2 * a12) / det;
                    double solvedB = (a11 * b2 - a12 * b1) / det;
                    mA = solvedA > 1e-4 ? solvedA : 1e-4;
                    mB = solvedB > 1e-4 ? solvedB : 1e-4;
                }

                Point3d c1 = p0 + (mA * chordDist) * t0;
                Point3d c2 = p3 - (mB * chordDist) * t1;
                FillCoarseCubicGrid(p0, c1, c2, p3, coarsePts);

                for (int k = 1; k <= nInner; k++)
                {
                    uParams[k] = ProjectPointToCubic(samples[k], p0, c1, c2, p3, coarsePts, out _);
                }
            }

            // Pure-C# bidirectional minimax deviation evaluator (~2 microseconds, zero native allocations)
            (double FwdLowerBound, double BidirectionalDev) EvalSampledDev(double candA, double candB)
            {
                if (candA <= 1e-6 || candB <= 1e-6)
                    return (double.MaxValue, double.MaxValue);

                Point3d c1 = p0 + (candA * chordDist) * t0;
                Point3d c2 = p3 - (candB * chordDist) * t1;
                FillCoarseCubicGrid(p0, c1, c2, p3, coarsePts);

                double fwdMaxSq = 0.0;
                for (int k = 1; k <= nInner; k++)
                {
                    ProjectPointToCubic(samples[k], p0, c1, c2, p3, coarsePts, out double distSq);
                    if (distSq > fwdMaxSq) fwdMaxSq = distSq;
                }

                double revMaxSq = 0.0;
                const int revSteps = 32;
                for (int r = 1; r < revSteps; r++)
                {
                    double ur = r / (double)revSteps;
                    Point3d pr = EvalCubicPoint(p0, c1, c2, p3, ur);

                    double minSegDistSq = double.MaxValue;
                    for (int s = 0; s < nPts - 1; s++)
                    {
                        Vector3d diff = pr - samples[s];
                        double invL2 = polySegInvLen2[s];
                        double proj = invL2 > 0.0 ? (diff * polySegV[s]) * invL2 : 0.0;
                        if (proj < 0.0) proj = 0.0;
                        else if (proj > 1.0) proj = 1.0;

                        double dx = diff.X - proj * polySegV[s].X;
                        double dy = diff.Y - proj * polySegV[s].Y;
                        double dz = diff.Z - proj * polySegV[s].Z;
                        double dSq = dx * dx + dy * dy + dz * dz;
                        if (dSq < minSegDistSq) minSegDistSq = dSq;
                    }

                    if (minSegDistSq > revMaxSq) revMaxSq = minSegDistSq;
                }

                double fwdMax = Math.Sqrt(fwdMaxSq);
                double biMax = revMaxSq > fwdMaxSq ? Math.Sqrt(revMaxSq) : fwdMax;
                return (fwdMax, biMax);
            }

            // Stage 2A: 1D symmetric minimax coordinate refinement
            double mSym = Math.Max(1e-4, 0.5 * (mA + mB));
            var symMetrics = EvalSampledDev(mSym, mSym);
            var thirdMetrics = EvalSampledDev(1.0 / 3.0, 1.0 / 3.0);
            if (thirdMetrics.BidirectionalDev < symMetrics.BidirectionalDev)
            {
                mSym = 1.0 / 3.0;
                symMetrics = thirdMetrics;
            }

            double stepSym = Math.Max(0.08 * mSym, 0.02);
            for (int iter = 0; iter < 20; iter++)
            {
                bool improved = false;
                for (int dir = 0; dir < 2; dir++)
                {
                    double cand = mSym + (dir == 0 ? stepSym : -stepSym);
                    if (cand <= 1e-5) continue;
                    var m = EvalSampledDev(cand, cand);
                    if (m.BidirectionalDev < symMetrics.BidirectionalDev - 1e-12)
                    {
                        mSym = cand;
                        symMetrics = m;
                        improved = true;
                        break;
                    }
                }
                if (!improved)
                {
                    stepSym *= 0.5;
                    if (stepSym < 1e-7) break;
                }
            }

            // Stage 2B: 2D asymmetric 8-direction pattern minimax refinement
            (double BestA, double BestB, double FwdLb, double BiDev) Polish2D(double startA, double startB)
            {
                double curA = startA;
                double curB = startB;
                var curM = EvalSampledDev(curA, curB);
                double st = Math.Max(0.08 * Math.Max(curA, curB), 0.02);

                int[] dA = { 1, -1, 0, 0, 1, -1, 1, -1 };
                int[] dB = { 0, 0, 1, -1, 1, -1, -1, 1 };

                for (int iter = 0; iter < 28; iter++)
                {
                    double bestNb = curM.BidirectionalDev;
                    double winA = curA, winB = curB;
                    var winM = curM;
                    bool found = false;

                    for (int d = 0; d < 8; d++)
                    {
                        double na = curA + dA[d] * st;
                        double nb = curB + dB[d] * st;
                        if (na <= 1e-5 || nb <= 1e-5) continue;

                        var m = EvalSampledDev(na, nb);
                        if (m.BidirectionalDev < bestNb - 1e-12)
                        {
                            bestNb = m.BidirectionalDev;
                            winA = na;
                            winB = nb;
                            winM = m;
                            found = true;
                        }
                    }

                    if (found)
                    {
                        curA = winA;
                        curB = winB;
                        curM = winM;
                    }
                    else
                    {
                        st *= 0.5;
                        if (st < 1e-7) break;
                    }
                }

                return (curA, curB, curM.FwdLowerBound, curM.BidirectionalDev);
            }

            var asymFromL2 = Polish2D(mA, mB);
            if (Math.Abs(mA - mB) > 1e-4 && symMetrics.BidirectionalDev < asymFromL2.BiDev)
            {
                var asymFromSym = Polish2D(mSym, mSym);
                if (asymFromSym.BiDev < asymFromL2.BiDev)
                    asymFromL2 = asymFromSym;
            }
            else if (Math.Abs(mA - mB) <= 1e-4)
            {
                var asymFromSym = Polish2D(mSym, mSym);
                if (asymFromSym.BiDev < asymFromL2.BiDev)
                    asymFromL2 = asymFromSym;
            }

            // Stage 3: Safe early rejection without native OpenNURBS calls when activeDevTol is finite.
            // Because samples[k] lie strictly on crvIn, FwdLowerBound <= true Hausdorff deviation for each candidate.
            if (allowEarlyReject && activeDevTol < double.MaxValue)
            {
                double bestLowerBound = Math.Min(symMetrics.FwdLowerBound, asymFromL2.FwdLb);
                double rejectCutoff = Math.Max(activeDevTol * 1.35, activeDevTol + 10.0 * distTol);
                if (bestLowerBound > rejectCutoff)
                {
                    minDev = bestLowerBound;
                    return null;
                }
            }

            // Stage 4: Exact native Curve.GetDistancesBetweenCurves evaluation (+ brief polish if unbounded or near threshold)
            NurbsCurve winner = null;
            double winnerDev = double.MaxValue;
            double winParamA = mSym, winParamB = mSym;
            bool winnerIsSym = true;

            NurbsCurve symCrv = BuildCubic(p0, p3, t0, t1, mSym, mSym, chordDist);
            if (symCrv != null)
            {
                if (Curve.GetDistancesBetweenCurves(crvIn, symCrv, distTol, out double sDev, out _, out _, out _, out _, out _))
                {
                    winner = symCrv;
                    winnerDev = sDev;
                    winParamA = mSym;
                    winParamB = mSym;
                    winnerIsSym = true;
                }
                else
                {
                    symCrv.Dispose();
                }
            }

            if (Math.Abs(asymFromL2.BestA - asymFromL2.BestB) > 1e-5)
            {
                NurbsCurve asymCrv = BuildCubic(p0, p3, t0, t1, asymFromL2.BestA, asymFromL2.BestB, chordDist);
                if (asymCrv != null)
                {
                    if (Curve.GetDistancesBetweenCurves(crvIn, asymCrv, distTol, out double aDev, out _, out _, out _, out _, out _) &&
                        aDev < winnerDev - 1e-12)
                    {
                        winner?.Dispose();
                        winner = asymCrv;
                        winnerDev = aDev;
                        winParamA = asymFromL2.BestA;
                        winParamB = asymFromL2.BestB;
                        winnerIsSym = false;
                    }
                    else
                    {
                        asymCrv.Dispose();
                    }
                }
            }

            if (winner == null)
                return null;

            // Optional fine native polish (at most ~12 calls) when LimitDev=No or candidate sits right on the tolerance boundary
            bool needsNativePolish = activeDevTol == double.MaxValue ||
                                     (winnerDev > distTol && winnerDev <= activeDevTol * 1.15 && winnerDev >= activeDevTol * 0.85);

            if (needsNativePolish)
            {
                double nStep = 0.01 * Math.Max(winParamA, winParamB);
                int[] ndA = winnerIsSym ? new[] { 1, -1 } : new[] { 1, -1, 0, 0 };
                int[] ndB = winnerIsSym ? new[] { 1, -1 } : new[] { 0, 0, 1, -1 };

                for (int iter = 0; iter < 6; iter++)
                {
                    bool improved = false;
                    for (int d = 0; d < ndA.Length; d++)
                    {
                        double ca = winParamA + ndA[d] * nStep;
                        double cb = winParamB + ndB[d] * nStep;
                        if (ca <= 1e-5 || cb <= 1e-5) continue;

                        NurbsCurve candCrv = BuildCubic(p0, p3, t0, t1, ca, cb, chordDist);
                        if (candCrv == null) continue;

                        if (Curve.GetDistancesBetweenCurves(crvIn, candCrv, distTol, out double cDev, out _, out _, out _, out _, out _) &&
                            cDev < winnerDev - 1e-9)
                        {
                            winner.Dispose();
                            winner = candCrv;
                            winnerDev = cDev;
                            winParamA = ca;
                            winParamB = cb;
                            improved = true;
                            break;
                        }

                        candCrv.Dispose();
                    }

                    if (!improved)
                    {
                        nStep *= 0.5;
                        if (nStep < 1e-6) break;
                    }
                }
            }

            minDev = winnerDev;
            return winner;
        }

        private static Point3d[] SampleCurveUniformly(Curve crv, int segCount)
        {
            crv.DivideByCount(segCount, true, out Point3d[] pts);
            if (pts != null && pts.Length == segCount + 1)
                return pts;

            pts = new Point3d[segCount + 1];
            Interval dom = crv.Domain;
            for (int i = 0; i <= segCount; i++)
                pts[i] = crv.PointAt(dom.ParameterAt(i / (double)segCount));
            return pts;
        }

        private static void FillCoarseCubicGrid(Point3d p0, Point3d c1, Point3d c2, Point3d p3, Point3d[] gridOut)
        {
            for (int i = 0; i < CoarseGridCount; i++)
            {
                double b0 = CoarseB0[i];
                double b1 = CoarseB1[i];
                double b2 = CoarseB2[i];
                double b3 = CoarseB3[i];
                gridOut[i] = new Point3d(
                    b0 * p0.X + b1 * c1.X + b2 * c2.X + b3 * p3.X,
                    b0 * p0.Y + b1 * c1.Y + b2 * c2.Y + b3 * p3.Y,
                    b0 * p0.Z + b1 * c1.Z + b2 * c2.Z + b3 * p3.Z);
            }
        }

        private static Point3d EvalCubicPoint(Point3d p0, Point3d c1, Point3d c2, Point3d p3, double u)
        {
            double om = 1.0 - u;
            double om2 = om * om;
            double u2 = u * u;
            double b0 = om2 * om;
            double b1 = 3.0 * om2 * u;
            double b2 = 3.0 * om * u2;
            double b3 = u2 * u;
            return new Point3d(
                b0 * p0.X + b1 * c1.X + b2 * c2.X + b3 * p3.X,
                b0 * p0.Y + b1 * c1.Y + b2 * c2.Y + b3 * p3.Y,
                b0 * p0.Z + b1 * c1.Z + b2 * c2.Z + b3 * p3.Z);
        }

        private static double ProjectPointToCubic(
            Point3d q, Point3d p0, Point3d c1, Point3d c2, Point3d p3, Point3d[] coarseGrid, out double bestDistSq)
        {
            int bestIdx = 0;
            bestDistSq = double.MaxValue;

            for (int i = 0; i < CoarseGridCount; i++)
            {
                double dx = coarseGrid[i].X - q.X;
                double dy = coarseGrid[i].Y - q.Y;
                double dz = coarseGrid[i].Z - q.Z;
                double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 < bestDistSq)
                {
                    bestDistSq = d2;
                    bestIdx = i;
                }
            }

            double u = CoarseU[bestIdx];

            Vector3d d10 = c1 - p0;
            Vector3d d21 = c2 - c1;
            Vector3d d32 = p3 - c2;
            Vector3d dd0 = d21 - d10;
            Vector3d dd1 = d32 - d21;

            for (int step = 0; step < 3; step++)
            {
                double om = 1.0 - u;
                double om2 = om * om;
                double u2 = u * u;

                Point3d bu = EvalCubicPoint(p0, c1, c2, p3, u);
                Vector3d diff = bu - q;
                double curSq = diff.SquareLength;
                if (curSq < bestDistSq)
                    bestDistSq = curSq;

                Vector3d dBu = (3.0 * om2) * d10 + (6.0 * om * u) * d21 + (3.0 * u2) * d32;
                Vector3d d2Bu = (6.0 * om) * dd0 + (6.0 * u) * dd1;

                double f1 = diff * dBu;
                double f2 = (dBu * dBu) + (diff * d2Bu);
                if (f2 <= 1e-16)
                    break;

                double uNext = u - (f1 / f2);
                if (uNext < 0.0) uNext = 0.0;
                else if (uNext > 1.0) uNext = 1.0;

                if (Math.Abs(uNext - u) <= 1e-9)
                {
                    u = uNext;
                    break;
                }

                Point3d bNext = EvalCubicPoint(p0, c1, c2, p3, uNext);
                double nextSq = (bNext - q).SquareLength;
                if (nextSq <= curSq)
                {
                    u = uNext;
                    if (nextSq < bestDistSq) bestDistSq = nextSq;
                }
                else
                {
                    double uHalf = 0.5 * (u + uNext);
                    Point3d bHalf = EvalCubicPoint(p0, c1, c2, p3, uHalf);
                    double halfSq = (bHalf - q).SquareLength;
                    if (halfSq < bestDistSq)
                    {
                        u = uHalf;
                        bestDistSq = halfSq;
                    }
                    break;
                }
            }

            return u;
        }

        /// <summary>
        /// Fits a single-span non-rational Bezier of degree >= 5 that preserves exact G2 (position,
        /// unit tangent, and curvature vector) at both endpoints while optimizing end handle speeds,
        /// tangential accelerations, and any interior control points (for deg >= 6) to minimize deviation.
        /// </summary>
        private static NurbsCurve TryG2BezierFit(
            Curve crvIn,
            int deg,
            double distTol,
            double activeDevTol,
            double docAngRad,
            double docRelTol,
            out double minDev,
            bool allowEarlyReject = true,
            Curve shapeRef = null)
        {
            minDev = double.MaxValue;
            if (crvIn == null || deg < 5)
                return null;

            Curve sampleSource = (shapeRef != null && shapeRef.IsValid) ? shapeRef : crvIn;

            Point3d p0 = crvIn.PointAtStart;
            Point3d pd = crvIn.PointAtEnd;
            double chordDist = p0.DistanceTo(pd);
            if (chordDist < RhinoMath.ZeroTolerance)
                return null;

            Interval dom = crvIn.Domain;
            Vector3d[] derStart = crvIn.DerivativeAt(dom.T0, 1, CurveEvaluationSide.Above);
            Vector3d[] derEnd = crvIn.DerivativeAt(dom.T1, 1, CurveEvaluationSide.Below);

            Vector3d d1Start = (derStart != null && derStart.Length > 1 && !derStart[1].IsTiny())
                ? derStart[1]
                : crvIn.TangentAtStart;
            Vector3d d1End = (derEnd != null && derEnd.Length > 1 && !derEnd[1].IsTiny())
                ? derEnd[1]
                : crvIn.TangentAtEnd;

            Vector3d t0 = d1Start;
            Vector3d t1 = d1End;
            if (!t0.Unitize() || !t1.Unitize())
                return null;

            Vector3d k0Raw = crvIn.CurvatureAt(dom.T0);
            Vector3d k1Raw = crvIn.CurvatureAt(dom.T1);
            if (!k0Raw.IsValid) k0Raw = Vector3d.Zero;
            if (!k1Raw.IsValid) k1Raw = Vector3d.Zero;

            // Project curvature vectors strictly orthogonal to unit tangents so C2 / C_{d-2} enforce exact G2
            Vector3d k0 = k0Raw - (k0Raw * t0) * t0;
            Vector3d k1 = k1Raw - (k1Raw * t1) * t1;
            Vector3d negT1 = -t1;

            int segCount = Math.Max(64, 8 * deg);
            Point3d[] samples = SampleCurveUniformly(sampleSource, segCount);
            if (samples == null || samples.Length < 7)
                return null;

            int nPts = samples.Length;
            int nInner = nPts - 2;
            var uChord = new double[nInner];
            var uUnif = new double[nInner];
            var cumLen = new double[nPts];

            double arcLen = 0.0;
            for (int i = 1; i < nPts; i++)
            {
                arcLen += samples[i - 1].DistanceTo(samples[i]);
                cumLen[i] = arcLen;
            }
            if (arcLen <= RhinoMath.ZeroTolerance)
                return null;

            for (int k = 1; k <= nInner; k++)
            {
                uChord[k - 1] = cumLen[k] / arcLen;
                uUnif[k - 1] = k / (double)(nPts - 1);
            }

            // Precompute polyline chords of crvIn for fast reverse-Hausdorff evaluation
            var polySegV = new Vector3d[nPts - 1];
            var polySegInvLen2 = new double[nPts - 1];
            for (int i = 0; i < nPts - 1; i++)
            {
                Vector3d v = samples[i + 1] - samples[i];
                polySegV[i] = v;
                double l2 = v.SquareLength;
                polySegInvLen2[i] = l2 > 1e-24 ? 1.0 / l2 : 0.0;
            }

            double[] binom = BuildBinomialCoefficients(deg);
            double curvScale = deg / (double)(deg - 1);
            int nInt = deg - 5;
            int nVars = 2 + 3 * nInt;

            const int coarseN = 33;
            var coarseGrid = new Point3d[coarseN];
            var basisRow = new double[deg + 1];

            Point3d[] SolveLinearDofs(double a0, double a1, double[] uVec, double maxBetaRatio = double.MaxValue)
            {
                var cBase = new Point3d[deg + 1];
                cBase[0] = p0;
                cBase[1] = p0 + (a0 * t0);
                cBase[2] = p0 + ((2.0 * a0) * t0) + ((curvScale * a0 * a0) * k0);
                cBase[deg] = pd;
                cBase[deg - 1] = pd - (a1 * t1);
                cBase[deg - 2] = pd - ((2.0 * a1) * t1) + ((curvScale * a1 * a1) * k1);

                if (maxBetaRatio <= 1e-9 && nInt == 0)
                    return cBase;

                var ata = new double[nVars, nVars];
                var atb = new double[nVars];
                double t0DotNegT1 = t0 * negT1;

                for (int k = 0; k < nInner; k++)
                {
                    FillBernsteinRow(deg, binom, uVec[k], basisRow);

                    // Fixed boundary contribution (indices 0, 1, 2, deg-2, deg-1, deg)
                    double fx = basisRow[0] * cBase[0].X + basisRow[1] * cBase[1].X + basisRow[2] * cBase[2].X +
                                basisRow[deg - 2] * cBase[deg - 2].X + basisRow[deg - 1] * cBase[deg - 1].X + basisRow[deg] * cBase[deg].X;
                    double fy = basisRow[0] * cBase[0].Y + basisRow[1] * cBase[1].Y + basisRow[2] * cBase[2].Y +
                                basisRow[deg - 2] * cBase[deg - 2].Y + basisRow[deg - 1] * cBase[deg - 1].Y + basisRow[deg] * cBase[deg].Y;
                    double fz = basisRow[0] * cBase[0].Z + basisRow[1] * cBase[1].Z + basisRow[2] * cBase[2].Z +
                                basisRow[deg - 2] * cBase[deg - 2].Z + basisRow[deg - 1] * cBase[deg - 1].Z + basisRow[deg] * cBase[deg].Z;

                    Point3d qk = samples[k + 1];
                    Vector3d r = new Vector3d(qk.X - fx, qk.Y - fy, qk.Z - fz);

                    double b2 = basisRow[2];
                    double bd2 = basisRow[deg - 2];

                    ata[0, 0] += b2 * b2;
                    ata[1, 1] += bd2 * bd2;
                    ata[0, 1] += (b2 * bd2) * t0DotNegT1;

                    atb[0] += b2 * (r * t0);
                    atb[1] += bd2 * (r * negT1);

                    for (int j = 0; j < nInt; j++)
                    {
                        double bj = basisRow[3 + j];
                        double b2bj = b2 * bj;
                        double bd2bj = bd2 * bj;
                        int baseCol = 2 + 3 * j;

                        ata[0, baseCol] += b2bj * t0.X;
                        ata[0, baseCol + 1] += b2bj * t0.Y;
                        ata[0, baseCol + 2] += b2bj * t0.Z;

                        ata[1, baseCol] += bd2bj * negT1.X;
                        ata[1, baseCol + 1] += bd2bj * negT1.Y;
                        ata[1, baseCol + 2] += bd2bj * negT1.Z;

                        atb[baseCol] += bj * r.X;
                        atb[baseCol + 1] += bj * r.Y;
                        atb[baseCol + 2] += bj * r.Z;

                        for (int j2 = j; j2 < nInt; j2++)
                        {
                            double bjBj2 = bj * basisRow[3 + j2];
                            int col2 = 2 + 3 * j2;
                            ata[baseCol, col2] += bjBj2;
                            ata[baseCol + 1, col2 + 1] += bjBj2;
                            ata[baseCol + 2, col2 + 2] += bjBj2;
                        }
                    }
                }

                // Symmetrize lower triangle & add tiny ridge regularization
                double trace = 0.0;
                for (int i = 0; i < nVars; i++)
                {
                    trace += ata[i, i];
                    for (int j = i + 1; j < nVars; j++)
                        ata[j, i] = ata[i, j];
                }

                double reg = 1e-12 * (trace / nVars) + 1e-18;
                for (int i = 0; i < nVars; i++)
                    ata[i, i] += reg;

                double[] sol = SolveDenseLinearSystem(ata, atb, nVars);
                if (sol == null)
                    return null;

                // Prevent C2 / C_{d-2} from folding backward past C1 / C_{d-1} (enforce L12 >= 0.25 * L01) while allowing S-curve reach
                double maxBeta0 = Math.Max(4.0 * a0, 0.85 * arcLen - 2.0 * a0);
                double maxBeta1 = Math.Max(4.0 * a1, 0.85 * arcLen - 2.0 * a1);
                double minBeta0 = -0.75 * a0;
                double minBeta1 = -0.75 * a1;
                if (maxBetaRatio < 1e9)
                {
                    maxBeta0 = Math.Min(maxBeta0, maxBetaRatio * a0);
                    maxBeta1 = Math.Min(maxBeta1, maxBetaRatio * a1);
                    minBeta0 = Math.Max(minBeta0, -(maxBetaRatio / (1.0 + maxBetaRatio)) * a0);
                    minBeta1 = Math.Max(minBeta1, -(maxBetaRatio / (1.0 + maxBetaRatio)) * a1);
                }
                double beta0 = Math.Max(minBeta0, Math.Min(maxBeta0, sol[0]));
                double beta1 = Math.Max(minBeta1, Math.Min(maxBeta1, sol[1]));
                bool betaClamped = (Math.Abs(beta0 - sol[0]) > 1e-12) || (Math.Abs(beta1 - sol[1]) > 1e-12);

                var cOut = new Point3d[deg + 1];
                cOut[0] = cBase[0];
                cOut[1] = cBase[1];
                cOut[2] = cBase[2] + (beta0 * t0);
                cOut[deg - 2] = cBase[deg - 2] + (beta1 * negT1);
                cOut[deg - 1] = cBase[deg - 1];
                cOut[deg] = cBase[deg];

                if (nInt > 0)
                {
                    if (!betaClamped)
                    {
                        for (int j = 0; j < nInt; j++)
                        {
                            int idx = 2 + 3 * j;
                            cOut[3 + j] = new Point3d(sol[idx], sol[idx + 1], sol[idx + 2]);
                        }
                    }
                    else
                    {
                        // Re-solve interior CVs cleanly for the clamped beta0 / beta1
                        var gram = new double[nInt, nInt];
                        var rhsX = new double[nInt];
                        var rhsY = new double[nInt];
                        var rhsZ = new double[nInt];

                        for (int k = 0; k < nInner; k++)
                        {
                            FillBernsteinRow(deg, binom, uVec[k], basisRow);
                            double fx = basisRow[0] * cOut[0].X + basisRow[1] * cOut[1].X + basisRow[2] * cOut[2].X +
                                        basisRow[deg - 2] * cOut[deg - 2].X + basisRow[deg - 1] * cOut[deg - 1].X + basisRow[deg] * cOut[deg].X;
                            double fy = basisRow[0] * cOut[0].Y + basisRow[1] * cOut[1].Y + basisRow[2] * cOut[2].Y +
                                        basisRow[deg - 2] * cOut[deg - 2].Y + basisRow[deg - 1] * cOut[deg - 1].Y + basisRow[deg] * cOut[deg].Y;
                            double fz = basisRow[0] * cOut[0].Z + basisRow[1] * cOut[1].Z + basisRow[2] * cOut[2].Z +
                                        basisRow[deg - 2] * cOut[deg - 2].Z + basisRow[deg - 1] * cOut[deg - 1].Z + basisRow[deg] * cOut[deg].Z;

                            Point3d qk = samples[k + 1];
                            double rx = qk.X - fx;
                            double ry = qk.Y - fy;
                            double rz = qk.Z - fz;

                            for (int j = 0; j < nInt; j++)
                            {
                                double bj = basisRow[3 + j];
                                rhsX[j] += bj * rx;
                                rhsY[j] += bj * ry;
                                rhsZ[j] += bj * rz;
                                for (int j2 = j; j2 < nInt; j2++)
                                    gram[j, j2] += bj * basisRow[3 + j2];
                            }
                        }

                        double gTrace = 0.0;
                        for (int i = 0; i < nInt; i++)
                        {
                            gTrace += gram[i, i];
                            for (int j = i + 1; j < nInt; j++)
                                gram[j, i] = gram[i, j];
                        }
                        double gReg = 1e-12 * (gTrace / nInt) + 1e-18;
                        for (int i = 0; i < nInt; i++)
                            gram[i, i] += gReg;

                        double[] ix = SolveDenseLinearSystem(gram, rhsX, nInt);
                        double[] iy = SolveDenseLinearSystem(gram, rhsY, nInt);
                        double[] iz = SolveDenseLinearSystem(gram, rhsZ, nInt);
                        if (ix == null || iy == null || iz == null)
                            return null;

                        for (int j = 0; j < nInt; j++)
                            cOut[3 + j] = new Point3d(ix[j], iy[j], iz[j]);
                    }
                }

                return cOut;
            }

            (double FwdLowerBound, double BiDev) ProjectAndMeasure(Point3d[] ctrlPts, double[] uOut)
            {
                if (ctrlPts == null)
                    return (double.MaxValue, double.MaxValue);

                var d1Cvs = new Vector3d[deg];
                for (int i = 0; i < deg; i++)
                    d1Cvs[i] = deg * (ctrlPts[i + 1] - ctrlPts[i]);

                var d2Cvs = new Vector3d[deg - 1];
                for (int i = 0; i < deg - 1; i++)
                    d2Cvs[i] = (deg - 1) * (d1Cvs[i + 1] - d1Cvs[i]);

                for (int g = 0; g < coarseN; g++)
                    coarseGrid[g] = EvalBezierPoint(ctrlPts, deg, binom, g / (double)(coarseN - 1));

                double fwdMaxSq = 0.0;
                for (int k = 0; k < nInner; k++)
                {
                    Point3d q = samples[k + 1];
                    int bestIdx = 0;
                    double bestSq = double.MaxValue;
                    for (int g = 0; g < coarseN; g++)
                    {
                        double dx = coarseGrid[g].X - q.X;
                        double dy = coarseGrid[g].Y - q.Y;
                        double dz = coarseGrid[g].Z - q.Z;
                        double d2 = dx * dx + dy * dy + dz * dz;
                        if (d2 < bestSq)
                        {
                            bestSq = d2;
                            bestIdx = g;
                        }
                    }

                    double u = bestIdx / (double)(coarseN - 1);
                    for (int step = 0; step < 3; step++)
                    {
                        Point3d bu = EvalBezierPoint(ctrlPts, deg, binom, u);
                        Vector3d diff = bu - q;
                        double curSq = diff.SquareLength;
                        if (curSq < bestSq) bestSq = curSq;

                        Vector3d dBu = EvalBezierVector(d1Cvs, deg - 1, u);
                        Vector3d d2Bu = EvalBezierVector(d2Cvs, deg - 2, u);
                        double f1 = diff * dBu;
                        double f2 = (dBu * dBu) + (diff * d2Bu);
                        if (f2 <= 1e-16) break;

                        double uNext = u - (f1 / f2);
                        if (uNext < 0.0) uNext = 0.0;
                        else if (uNext > 1.0) uNext = 1.0;

                        if (Math.Abs(uNext - u) <= 1e-9)
                        {
                            u = uNext;
                            break;
                        }

                        Point3d bNext = EvalBezierPoint(ctrlPts, deg, binom, uNext);
                        double nextSq = (bNext - q).SquareLength;
                        if (nextSq <= curSq)
                        {
                            u = uNext;
                            if (nextSq < bestSq) bestSq = nextSq;
                        }
                        else
                        {
                            double uHalf = 0.5 * (u + uNext);
                            Point3d bHalf = EvalBezierPoint(ctrlPts, deg, binom, uHalf);
                            double halfSq = (bHalf - q).SquareLength;
                            if (halfSq < bestSq)
                            {
                                u = uHalf;
                                bestSq = halfSq;
                            }
                            break;
                        }
                    }

                    if (uOut != null) uOut[k] = u;
                    if (bestSq > fwdMaxSq) fwdMaxSq = bestSq;
                }

                double revMaxSq = 0.0;
                const int revSteps = 32;
                for (int r = 1; r < revSteps; r++)
                {
                    Point3d pr = coarseGrid[r]; // coarseN == 33 => index r corresponds to r / 32.0
                    double minSegDistSq = double.MaxValue;
                    for (int s = 0; s < nPts - 1; s++)
                    {
                        Vector3d diff = pr - samples[s];
                        double invL2 = polySegInvLen2[s];
                        double proj = invL2 > 0.0 ? (diff * polySegV[s]) * invL2 : 0.0;
                        if (proj < 0.0) proj = 0.0;
                        else if (proj > 1.0) proj = 1.0;

                        double dx = diff.X - proj * polySegV[s].X;
                        double dy = diff.Y - proj * polySegV[s].Y;
                        double dz = diff.Z - proj * polySegV[s].Z;
                        double dSq = dx * dx + dy * dy + dz * dz;
                        if (dSq < minSegDistSq) minSegDistSq = dSq;
                    }
                    if (minSegDistSq > revMaxSq) revMaxSq = minSegDistSq;
                }

                double fwdMax = Math.Sqrt(fwdMaxSq);
                double biMax = revMaxSq > fwdMaxSq ? Math.Sqrt(revMaxSq) : fwdMax;
                return (fwdMax, biMax);
            }

            // Stage 1: Evaluate natural handle-speed seeds with anti-stacking floor (>= 3% of average leg)
            double minHandle = Math.Max(0.03 * arcLen / deg, Math.Max(1e-4 * chordDist, RhinoMath.ZeroTolerance));
            double maxHandle = 3.0 * arcLen / deg;
            double a0Param = Math.Max(0.02 * chordDist / deg, Math.Min(maxHandle, d1Start.Length * dom.Length / deg));
            double a1Param = Math.Max(0.02 * chordDist / deg, Math.Min(maxHandle, d1End.Length * dom.Length / deg));
            double aArc = Math.Max(minHandle, arcLen / deg);
            double aChord = Math.Max(minHandle, chordDist / deg);

            double[] uSCurve = BuildBernsteinStepParams(samples, p0, pd, uChord, deg, 3, binom);
            var seeds = new (double A0, double A1, double[] InitU)[]
            {
                (a0Param, a1Param, uUnif),
                (aArc, aArc, uChord),
                (aChord, aChord, uChord),
                (Math.Max(minHandle, 0.40 * aArc), Math.Max(minHandle, 0.40 * aArc), uSCurve),
                (Math.Max(minHandle, 0.18 * aArc), Math.Max(minHandle, 0.18 * aArc), uSCurve)
            };

            Point3d[] bestCvs = null;
            double bestFwdLb = double.MaxValue;
            double bestBiDev = double.MaxValue;
            double bestA0 = aArc, bestA1 = aArc;
            var bestU = new double[nInner];
            var workU = new double[nInner];

            for (int s = 0; s < seeds.Length; s++)
            {
                Array.Copy(seeds[s].InitU, workU, nInner);
                Point3d[] candCvs = null;
                (double FwdLowerBound, double BiDev) metrics = (double.MaxValue, double.MaxValue);

                for (int it = 0; it < 3; it++)
                {
                    candCvs = SolveLinearDofs(seeds[s].A0, seeds[s].A1, workU);
                    if (candCvs == null) break;
                    metrics = ProjectAndMeasure(candCvs, workU);
                }

                if (candCvs != null && metrics.BiDev < bestBiDev)
                {
                    bestCvs = candCvs;
                    bestFwdLb = metrics.FwdLowerBound;
                    bestBiDev = metrics.BiDev;
                    bestA0 = seeds[s].A0;
                    bestA1 = seeds[s].A1;
                    Array.Copy(workU, bestU, nInner);
                }
            }

            if (bestCvs == null)
                return null;

            // Stage 2: 2D pattern refinement over handle lengths (a0, a1)
            int[] dA0 = { 1, -1, 1, -1, 0, 0, 1, -1 };
            int[] dA1 = { 1, -1, 0, 0, 1, -1, -1, 1 };
            double stepA = 0.12 * Math.Max(bestA0, bestA1);

            for (int iter = 0; iter < 14; iter++)
            {
                bool improved = false;
                for (int d = 0; d < 8; d++)
                {
                    double na0 = bestA0 + dA0[d] * stepA;
                    double na1 = bestA1 + dA1[d] * stepA;
                    if (na0 <= minHandle || na1 <= minHandle || na0 > maxHandle * 2.0 || na1 > maxHandle * 2.0)
                        continue;

                    Point3d[] candCvs = SolveLinearDofs(na0, na1, bestU);
                    if (candCvs == null) continue;

                    var m = ProjectAndMeasure(candCvs, workU);
                    if (m.BiDev < bestBiDev - 1e-10)
                    {
                        bestCvs = candCvs;
                        bestFwdLb = m.FwdLowerBound;
                        bestBiDev = m.BiDev;
                        bestA0 = na0;
                        bestA1 = na1;
                        Array.Copy(workU, bestU, nInner);
                        improved = true;
                        break;
                    }
                }

                if (!improved)
                {
                    stepA *= 0.5;
                    if (stepA < 1e-5 * chordDist)
                        break;
                }
            }

            // Stage 3: Safe early rejection without native OpenNURBS calls when outside activeDevTol
            if (allowEarlyReject && activeDevTol < double.MaxValue)
            {
                double rejectCutoff = Math.Max(activeDevTol * 1.35, activeDevTol + 10.0 * distTol);
                if (bestFwdLb > rejectCutoff)
                {
                    minDev = bestFwdLb;
                    return null;
                }
            }

            // Stage 3b: Tolerance-aware even CV spacing -- cap fairness sacrifice to <= 50% of activeDevTol on tight/moderate
            // tolerances (opening up to 95% only when activeDevTol is generous, >= 5% of arcLen).
            double fairFrac = activeDevTol >= 0.05 * arcLen ? 0.95 : 0.50;
            double fairDevLimit = Math.Min(0.96 * activeDevTol, fairFrac * activeDevTol);
            if (activeDevTol < double.MaxValue && bestBiDev < 0.90 * fairDevLimit)
            {
                double origUnfair = ComputeControlPolygonUnfairness(bestCvs);
                if (origUnfair > 1.35)
                {
                    double angTolFair = Math.Max(0.1 * docAngRad, 1e-6);
                    double curvTolFair = Math.Max(0.1 * docRelTol, 1e-6);
                    double[] fairAlphas = { 0.0, 0.35, 0.8, 1.5, 2.5, 4.0 };
                    var fairSeeds = new (double A0, double A1, double[] InitU)[]
                    {
                        (aArc, aArc, uChord),
                        (Math.Max(minHandle, 0.85 * aArc), Math.Max(minHandle, 0.85 * aArc), uSCurve),
                        (Math.Max(minHandle, 0.45 * aArc), Math.Max(minHandle, 0.45 * aArc), uSCurve),
                        (Math.Max(minHandle, 0.22 * aArc), Math.Max(minHandle, 0.22 * aArc), uSCurve)
                    };
                    var fairBestU = new double[nInner];

                    for (int ai = 0; ai < fairAlphas.Length; ai++)
                    {
                        double alpha = fairAlphas[ai];
                        Point3d[] fCvs = null;
                        double fBiDev = double.MaxValue;
                        double fa0 = aArc, fa1 = aArc;

                        for (int s = 0; s < fairSeeds.Length; s++)
                        {
                            Array.Copy(fairSeeds[s].InitU, workU, nInner);
                            Point3d[] cTry = null;
                            (double FwdLowerBound, double BiDev) fm = (double.MaxValue, double.MaxValue);
                            for (int it = 0; it < 3; it++)
                            {
                                cTry = SolveLinearDofs(fairSeeds[s].A0, fairSeeds[s].A1, workU, alpha);
                                if (cTry == null) break;
                                fm = ProjectAndMeasure(cTry, workU);
                            }
                            if (cTry != null && fm.BiDev < fBiDev)
                            {
                                fCvs = cTry; fBiDev = fm.BiDev;
                                fa0 = fairSeeds[s].A0; fa1 = fairSeeds[s].A1;
                                Array.Copy(workU, fairBestU, nInner);
                            }
                        }

                        if (fCvs == null) continue;

                        double fStep = 0.14 * Math.Max(fa0, fa1);
                        for (int iter = 0; iter < 10; iter++)
                        {
                            bool imp = false;
                            for (int d = 0; d < 8; d++)
                            {
                                double na0 = fa0 + dA0[d] * fStep;
                                double na1 = fa1 + dA1[d] * fStep;
                                if (na0 <= minHandle || na1 <= minHandle || na0 > maxHandle * 2.0 || na1 > maxHandle * 2.0)
                                    continue;
                                Point3d[] cTry = SolveLinearDofs(na0, na1, fairBestU, alpha);
                                if (cTry == null) continue;
                                var fm = ProjectAndMeasure(cTry, workU);
                                if (fm.BiDev < fBiDev - 1e-10)
                                {
                                    fCvs = cTry; fBiDev = fm.BiDev; fa0 = na0; fa1 = na1;
                                    Array.Copy(workU, fairBestU, nInner);
                                    imp = true; break;
                                }
                            }
                            if (!imp)
                            {
                                fStep *= 0.5;
                                if (fStep < 1e-4 * chordDist) break;
                            }
                        }

                        if (fBiDev <= fairDevLimit && ComputeControlPolygonUnfairness(fCvs) < origUnfair - 0.10)
                        {
                            NurbsCurve fairCurve = NurbsCurve.Create(false, deg, fCvs);
                            if (fairCurve != null && fairCurve.IsValid && fairCurve.SpanCount == 1 &&
                                Vector3d.VectorAngle(crvIn.TangentAtStart, fairCurve.TangentAtStart) <= angTolFair &&
                                Vector3d.VectorAngle(crvIn.TangentAtEnd, fairCurve.TangentAtEnd) <= angTolFair &&
                                CurvatureMatches(k0Raw, fairCurve.CurvatureAt(fairCurve.Domain.T0), curvTolFair) &&
                                CurvatureMatches(k1Raw, fairCurve.CurvatureAt(fairCurve.Domain.T1), curvTolFair) &&
                                Curve.GetDistancesBetweenCurves(sampleSource, fairCurve, distTol, out double fairDev, out _, out _, out _, out _, out _) &&
                                fairDev <= fairDevLimit)
                            {
                                minDev = fairDev;
                                return fairCurve;
                            }
                            fairCurve?.Dispose();
                        }
                    }
                }
            }

            // Stage 4: Build exact single-span polynomial NurbsCurve & verify deviation + end G2 continuity
            NurbsCurve g2Curve = NurbsCurve.Create(false, deg, bestCvs);
            if (g2Curve == null || !g2Curve.IsValid || g2Curve.SpanCount != 1)
            {
                g2Curve?.Dispose();
                return null;
            }

            double angTol = Math.Max(0.1 * docAngRad, 1e-6);
            if (Vector3d.VectorAngle(crvIn.TangentAtStart, g2Curve.TangentAtStart) > angTol ||
                Vector3d.VectorAngle(crvIn.TangentAtEnd, g2Curve.TangentAtEnd) > angTol)
            {
                g2Curve.Dispose();
                return null;
            }

            double curvTol = Math.Max(0.1 * docRelTol, 1e-6);
            if (!CurvatureMatches(k0Raw, g2Curve.CurvatureAt(g2Curve.Domain.T0), curvTol) ||
                !CurvatureMatches(k1Raw, g2Curve.CurvatureAt(g2Curve.Domain.T1), curvTol))
            {
                g2Curve.Dispose();
                return null;
            }

            if (!Curve.GetDistancesBetweenCurves(sampleSource, g2Curve, distTol, out double exactDev, out _, out _, out _, out _, out _))
            {
                g2Curve.Dispose();
                return null;
            }

            minDev = exactDev;
            return g2Curve;
        }

        /// <summary>
        /// Fits a single-span non-rational Bezier of degree >= 7 that preserves exact 3D G3 continuity
        /// (position, unit tangent, curvature vector, and orthogonal 3rd arc-length derivative J_perp)
        /// from crvIn at both endpoints while minimizing deviation against shapeRef (or crvIn).
        /// </summary>
        private static NurbsCurve TryG3BezierFit(
            Curve crvIn,
            Curve shapeRef,
            int deg,
            double distTol,
            double activeDevTol,
            double docAngRad,
            double docRelTol,
            out double minDev,
            bool allowEarlyReject = true)
        {
            minDev = double.MaxValue;
            if (crvIn == null || deg < 7)
                return null;

            Curve sampleSource = (shapeRef != null && shapeRef.IsValid) ? shapeRef : crvIn;

            if (!TryExtractIntrinsicG3(crvIn, false, false, out Point3d p0, out Vector3d t0, out Vector3d k0, out Vector3d j0p) ||
                !TryExtractIntrinsicG3(crvIn, true, true, out Point3d pd, out Vector3d t1Bwd, out Vector3d k1Bwd, out Vector3d j1pBwd))
            {
                return null;
            }

            double chordDist = p0.DistanceTo(pd);
            if (chordDist < RhinoMath.ZeroTolerance)
                return null;

            int segCount = Math.Max(64, 8 * deg);
            Point3d[] samples = SampleCurveUniformly(sampleSource, segCount);
            if (samples == null || samples.Length < 9)
                return null;

            int nPts = samples.Length;
            int nInner = nPts - 2;
            var uChord = new double[nInner];
            var uUnif = new double[nInner];
            var cumLen = new double[nPts];

            double arcLen = 0.0;
            for (int i = 1; i < nPts; i++)
            {
                arcLen += samples[i - 1].DistanceTo(samples[i]);
                cumLen[i] = arcLen;
            }
            if (arcLen <= RhinoMath.ZeroTolerance)
                return null;

            for (int k = 1; k <= nInner; k++)
            {
                uChord[k - 1] = cumLen[k] / arcLen;
                uUnif[k - 1] = k / (double)(nPts - 1);
            }

            var polySegV = new Vector3d[nPts - 1];
            var polySegInvLen2 = new double[nPts - 1];
            for (int i = 0; i < nPts - 1; i++)
            {
                Vector3d v = samples[i + 1] - samples[i];
                polySegV[i] = v;
                double l2 = v.SquareLength;
                polySegInvLen2[i] = l2 > 1e-24 ? 1.0 / l2 : 0.0;
            }

            double[] binom = BuildBinomialCoefficients(deg);
            double c2Scale = deg / (double)(deg - 1);
            double c3KScale = 3.0 * deg / (deg - 1.0);
            double c3JScale = (deg * (double)deg) / ((deg - 1.0) * (deg - 2.0));
            double vBetaKScale = 3.0 * deg / (deg - 2.0);

            int nInt = deg - 7;
            int nVars = 4 + 3 * nInt; // [beta0, eta0, beta1, eta1, C_4 .. C_{d-4}]

            const int coarseN = 33;
            var coarseGrid = new Point3d[coarseN];
            var basisRow = new double[deg + 1];

            Point3d[] SolveG3LinearDofs(double a0, double a1, double[] uVec, double maxBetaRatio = double.MaxValue)
            {
                var cBase = new Point3d[deg + 1];
                cBase[0] = p0;
                cBase[1] = p0 + (a0 * t0);
                cBase[2] = p0 + ((2.0 * a0) * t0) + ((c2Scale * a0 * a0) * k0);
                cBase[3] = p0 + ((3.0 * a0) * t0) + ((c3KScale * a0 * a0) * k0) + ((c3JScale * a0 * a0 * a0) * j0p);

                cBase[deg] = pd;
                cBase[deg - 1] = pd + (a1 * t1Bwd);
                cBase[deg - 2] = pd + ((2.0 * a1) * t1Bwd) + ((c2Scale * a1 * a1) * k1Bwd);
                cBase[deg - 3] = pd + ((3.0 * a1) * t1Bwd) + ((c3KScale * a1 * a1) * k1Bwd) + ((c3JScale * a1 * a1 * a1) * j1pBwd);

                if (maxBetaRatio <= 1e-9 && nInt == 0)
                    return cBase;

                Vector3d vBeta0_3 = (3.0 * t0) + ((vBetaKScale * a0) * k0);
                Vector3d vBeta1_d3 = (3.0 * t1Bwd) + ((vBetaKScale * a1) * k1Bwd);

                var ata = new double[nVars, nVars];
                var atb = new double[nVars];
                var colVecs = new Vector3d[4];

                for (int k = 0; k < nInner; k++)
                {
                    FillBernsteinRow(deg, binom, uVec[k], basisRow);

                    double fx = basisRow[0] * cBase[0].X + basisRow[1] * cBase[1].X + basisRow[2] * cBase[2].X + basisRow[3] * cBase[3].X +
                                basisRow[deg - 3] * cBase[deg - 3].X + basisRow[deg - 2] * cBase[deg - 2].X + basisRow[deg - 1] * cBase[deg - 1].X + basisRow[deg] * cBase[deg].X;
                    double fy = basisRow[0] * cBase[0].Y + basisRow[1] * cBase[1].Y + basisRow[2] * cBase[2].Y + basisRow[3] * cBase[3].Y +
                                basisRow[deg - 3] * cBase[deg - 3].Y + basisRow[deg - 2] * cBase[deg - 2].Y + basisRow[deg - 1] * cBase[deg - 1].Y + basisRow[deg] * cBase[deg].Y;
                    double fz = basisRow[0] * cBase[0].Z + basisRow[1] * cBase[1].Z + basisRow[2] * cBase[2].Z + basisRow[3] * cBase[3].Z +
                                basisRow[deg - 3] * cBase[deg - 3].Z + basisRow[deg - 2] * cBase[deg - 2].Z + basisRow[deg - 1] * cBase[deg - 1].Z + basisRow[deg] * cBase[deg].Z;

                    Point3d qk = samples[k + 1];
                    Vector3d r = new Vector3d(qk.X - fx, qk.Y - fy, qk.Z - fz);

                    double b2 = basisRow[2];
                    double b3 = basisRow[3];
                    double bd3 = basisRow[deg - 3];
                    double bd2 = basisRow[deg - 2];

                    colVecs[0] = (b2 * t0) + (b3 * vBeta0_3);
                    colVecs[1] = b3 * t0;
                    colVecs[2] = (bd2 * t1Bwd) + (bd3 * vBeta1_d3);
                    colVecs[3] = bd3 * t1Bwd;

                    for (int cA = 0; cA < 4; cA++)
                    {
                        atb[cA] += colVecs[cA] * r;
                        for (int cB = cA; cB < 4; cB++)
                            ata[cA, cB] += colVecs[cA] * colVecs[cB];
                    }

                    for (int j = 0; j < nInt; j++)
                    {
                        double bj = basisRow[4 + j];
                        int baseCol = 4 + 3 * j;

                        for (int cA = 0; cA < 4; cA++)
                        {
                            ata[cA, baseCol] += colVecs[cA].X * bj;
                            ata[cA, baseCol + 1] += colVecs[cA].Y * bj;
                            ata[cA, baseCol + 2] += colVecs[cA].Z * bj;
                        }

                        atb[baseCol] += bj * r.X;
                        atb[baseCol + 1] += bj * r.Y;
                        atb[baseCol + 2] += bj * r.Z;

                        for (int j2 = j; j2 < nInt; j2++)
                        {
                            double bjBj2 = bj * basisRow[4 + j2];
                            int col2 = 4 + 3 * j2;
                            ata[baseCol, col2] += bjBj2;
                            ata[baseCol + 1, col2 + 1] += bjBj2;
                            ata[baseCol + 2, col2 + 2] += bjBj2;
                        }
                    }
                }

                double trace = 0.0;
                for (int i = 0; i < nVars; i++)
                {
                    trace += ata[i, i];
                    for (int j = i + 1; j < nVars; j++)
                        ata[j, i] = ata[i, j];
                }

                double reg = 1e-12 * (trace / nVars) + 1e-18;
                for (int i = 0; i < nVars; i++)
                    ata[i, i] += reg;

                double[] sol = SolveDenseLinearSystem(ata, atb, nVars);
                if (sol == null)
                    return null;

                double maxBeta0 = Math.Max(5.0 * a0, 0.85 * arcLen - 2.0 * a0);
                double maxBeta1 = Math.Max(5.0 * a1, 0.85 * arcLen - 2.0 * a1);
                double minBeta0 = -0.75 * a0;
                double minBeta1 = -0.75 * a1;
                if (maxBetaRatio < 1e9)
                {
                    maxBeta0 = Math.Min(maxBeta0, maxBetaRatio * a0);
                    maxBeta1 = Math.Min(maxBeta1, maxBetaRatio * a1);
                    minBeta0 = Math.Max(minBeta0, -(maxBetaRatio / (1.0 + maxBetaRatio)) * a0);
                    minBeta1 = Math.Max(minBeta1, -(maxBetaRatio / (1.0 + maxBetaRatio)) * a1);
                }
                double beta0 = Math.Max(minBeta0, Math.Min(maxBeta0, sol[0]));
                double beta1 = Math.Max(minBeta1, Math.Min(maxBeta1, sol[2]));

                double baseLeg12_0 = Math.Max(0.25 * a0, a0 + beta0);
                double baseLeg12_1 = Math.Max(0.25 * a1, a1 + beta1);
                double minEta0 = 0.25 * baseLeg12_0 - a0 - 2.0 * beta0;
                double maxEta0 = Math.Max(6.0 * a0, 1.15 * arcLen - 3.0 * a0 - 3.0 * beta0);
                if (minEta0 > maxEta0) minEta0 = maxEta0;
                double minEta1 = 0.25 * baseLeg12_1 - a1 - 2.0 * beta1;
                double maxEta1 = Math.Max(6.0 * a1, 1.15 * arcLen - 3.0 * a1 - 3.0 * beta1);
                if (minEta1 > maxEta1) minEta1 = maxEta1;
                if (maxBetaRatio < 1e9)
                {
                    double leg12_0 = Math.Max(0.1 * a0, a0 + beta0);
                    minEta0 = Math.Max(minEta0, (leg12_0 / (1.0 + maxBetaRatio)) - a0 - 2.0 * beta0);
                    maxEta0 = Math.Min(maxEta0, (leg12_0 * (1.0 + maxBetaRatio)) - a0 - 2.0 * beta0);
                    if (minEta0 > maxEta0) minEta0 = maxEta0;

                    double leg12_1 = Math.Max(0.1 * a1, a1 + beta1);
                    minEta1 = Math.Max(minEta1, (leg12_1 / (1.0 + maxBetaRatio)) - a1 - 2.0 * beta1);
                    maxEta1 = Math.Min(maxEta1, (leg12_1 * (1.0 + maxBetaRatio)) - a1 - 2.0 * beta1);
                    if (minEta1 > maxEta1) minEta1 = maxEta1;
                }
                double eta0 = Math.Max(minEta0, Math.Min(maxEta0, sol[1]));
                double eta1 = Math.Max(minEta1, Math.Min(maxEta1, sol[3]));

                var cOut = new Point3d[deg + 1];
                cOut[0] = cBase[0];
                cOut[1] = cBase[1];
                cOut[2] = cBase[2] + (beta0 * t0);
                cOut[3] = cBase[3] + (beta0 * vBeta0_3) + (eta0 * t0);

                cOut[deg] = cBase[deg];
                cOut[deg - 1] = cBase[deg - 1];
                cOut[deg - 2] = cBase[deg - 2] + (beta1 * t1Bwd);
                cOut[deg - 3] = cBase[deg - 3] + (beta1 * vBeta1_d3) + (eta1 * t1Bwd);

                for (int j = 0; j < nInt; j++)
                {
                    int idx = 4 + 3 * j;
                    cOut[4 + j] = new Point3d(sol[idx], sol[idx + 1], sol[idx + 2]);
                }

                return cOut;
            }

            (double FwdLowerBound, double BiDev) ProjectAndMeasureG3(Point3d[] ctrlPts, double[] uOut)
            {
                if (ctrlPts == null)
                    return (double.MaxValue, double.MaxValue);

                var d1Cvs = new Vector3d[deg];
                for (int i = 0; i < deg; i++)
                    d1Cvs[i] = deg * (ctrlPts[i + 1] - ctrlPts[i]);

                var d2Cvs = new Vector3d[deg - 1];
                for (int i = 0; i < deg - 1; i++)
                    d2Cvs[i] = (deg - 1) * (d1Cvs[i + 1] - d1Cvs[i]);

                for (int g = 0; g < coarseN; g++)
                    coarseGrid[g] = EvalBezierPoint(ctrlPts, deg, binom, g / (double)(coarseN - 1));

                double fwdMaxSq = 0.0;
                for (int k = 0; k < nInner; k++)
                {
                    Point3d q = samples[k + 1];
                    int bestIdx = 0;
                    double bestSq = double.MaxValue;
                    for (int g = 0; g < coarseN; g++)
                    {
                        double dx = coarseGrid[g].X - q.X;
                        double dy = coarseGrid[g].Y - q.Y;
                        double dz = coarseGrid[g].Z - q.Z;
                        double d2 = dx * dx + dy * dy + dz * dz;
                        if (d2 < bestSq)
                        {
                            bestSq = d2;
                            bestIdx = g;
                        }
                    }

                    double u = bestIdx / (double)(coarseN - 1);
                    for (int step = 0; step < 3; step++)
                    {
                        Point3d bu = EvalBezierPoint(ctrlPts, deg, binom, u);
                        Vector3d diff = bu - q;
                        double curSq = diff.SquareLength;
                        if (curSq < bestSq) bestSq = curSq;

                        Vector3d dBu = EvalBezierVector(d1Cvs, deg - 1, u);
                        Vector3d d2Bu = EvalBezierVector(d2Cvs, deg - 2, u);
                        double f1 = diff * dBu;
                        double f2 = (dBu * dBu) + (diff * d2Bu);
                        if (f2 <= 1e-16) break;

                        double uNext = u - (f1 / f2);
                        if (uNext < 0.0) uNext = 0.0;
                        else if (uNext > 1.0) uNext = 1.0;

                        if (Math.Abs(uNext - u) <= 1e-9)
                        {
                            u = uNext;
                            break;
                        }

                        Point3d bNext = EvalBezierPoint(ctrlPts, deg, binom, uNext);
                        double nextSq = (bNext - q).SquareLength;
                        if (nextSq <= curSq)
                        {
                            u = uNext;
                            if (nextSq < bestSq) bestSq = nextSq;
                        }
                        else
                        {
                            double uHalf = 0.5 * (u + uNext);
                            Point3d bHalf = EvalBezierPoint(ctrlPts, deg, binom, uHalf);
                            double halfSq = (bHalf - q).SquareLength;
                            if (halfSq < bestSq)
                            {
                                u = uHalf;
                                bestSq = halfSq;
                            }
                            break;
                        }
                    }

                    if (uOut != null) uOut[k] = u;
                    if (bestSq > fwdMaxSq) fwdMaxSq = bestSq;
                }

                double revMaxSq = 0.0;
                const int revSteps = 32;
                for (int r = 1; r < revSteps; r++)
                {
                    Point3d pr = coarseGrid[r];
                    double minSegDistSq = double.MaxValue;
                    for (int s = 0; s < nPts - 1; s++)
                    {
                        Vector3d diff = pr - samples[s];
                        double invL2 = polySegInvLen2[s];
                        double proj = invL2 > 0.0 ? (diff * polySegV[s]) * invL2 : 0.0;
                        if (proj < 0.0) proj = 0.0;
                        else if (proj > 1.0) proj = 1.0;

                        double dx = diff.X - proj * polySegV[s].X;
                        double dy = diff.Y - proj * polySegV[s].Y;
                        double dz = diff.Z - proj * polySegV[s].Z;
                        double dSq = dx * dx + dy * dy + dz * dz;
                        if (dSq < minSegDistSq) minSegDistSq = dSq;
                    }
                    if (minSegDistSq > revMaxSq) revMaxSq = minSegDistSq;
                }

                double fwdMax = Math.Sqrt(fwdMaxSq);
                double biMax = revMaxSq > fwdMaxSq ? Math.Sqrt(revMaxSq) : fwdMax;
                return (fwdMax, biMax);
            }

            Interval dom = crvIn.Domain;
            Vector3d[] derS = crvIn.DerivativeAt(dom.T0, 1, CurveEvaluationSide.Above);
            Vector3d[] derE = crvIn.DerivativeAt(dom.T1, 1, CurveEvaluationSide.Below);
            double vStart = (derS != null && derS.Length > 1 && !derS[1].IsTiny()) ? derS[1].Length : arcLen;
            double vEnd = (derE != null && derE.Length > 1 && !derE[1].IsTiny()) ? derE[1].Length : arcLen;

            double minHandle = Math.Max(0.03 * arcLen / deg, Math.Max(1e-4 * chordDist, RhinoMath.ZeroTolerance));
            double maxHandle = 3.0 * arcLen / deg;
            double a0Param = Math.Max(0.01 * chordDist / deg, Math.Min(maxHandle, vStart * dom.Length / deg));
            double a1Param = Math.Max(0.01 * chordDist / deg, Math.Min(maxHandle, vEnd * dom.Length / deg));
            double aArc = Math.Max(minHandle, arcLen / deg);
            double aChord = Math.Max(minHandle, chordDist / deg);

            double[] uSCurve = BuildBernsteinStepParams(samples, p0, pd, uChord, deg, 4, binom);
            var seeds = new (double A0, double A1, double[] InitU)[]
            {
                (a0Param, a1Param, uUnif),
                (aArc, aArc, uChord),
                (aChord, aChord, uChord),
                (Math.Max(minHandle, 0.45 * aArc), Math.Max(minHandle, 0.45 * aArc), uSCurve),
                (Math.Max(minHandle, 0.20 * aArc), Math.Max(minHandle, 0.20 * aArc), uSCurve),
                (Math.Max(minHandle, 0.08 * aArc), Math.Max(minHandle, 0.08 * aArc), uSCurve)
            };

            Point3d[] bestCvs = null;
            double bestFwdLb = double.MaxValue;
            double bestBiDev = double.MaxValue;
            double bestA0 = aArc, bestA1 = aArc;
            var bestU = new double[nInner];
            var workU = new double[nInner];

            for (int s = 0; s < seeds.Length; s++)
            {
                Array.Copy(seeds[s].InitU, workU, nInner);
                Point3d[] candCvs = null;
                (double FwdLowerBound, double BiDev) metrics = (double.MaxValue, double.MaxValue);

                for (int it = 0; it < 3; it++)
                {
                    candCvs = SolveG3LinearDofs(seeds[s].A0, seeds[s].A1, workU);
                    if (candCvs == null) break;
                    metrics = ProjectAndMeasureG3(candCvs, workU);
                }

                if (candCvs != null && metrics.BiDev < bestBiDev)
                {
                    bestCvs = candCvs;
                    bestFwdLb = metrics.FwdLowerBound;
                    bestBiDev = metrics.BiDev;
                    bestA0 = seeds[s].A0;
                    bestA1 = seeds[s].A1;
                    Array.Copy(workU, bestU, nInner);
                }
            }

            if (bestCvs == null)
                return null;

            int[] dA0 = { 1, -1, 1, -1, 0, 0, 1, -1 };
            int[] dA1 = { 1, -1, 0, 0, 1, -1, -1, 1 };
            double stepA = 0.15 * Math.Max(bestA0, bestA1);

            for (int iter = 0; iter < 16; iter++)
            {
                bool improved = false;
                for (int d = 0; d < 8; d++)
                {
                    double na0 = bestA0 + dA0[d] * stepA;
                    double na1 = bestA1 + dA1[d] * stepA;
                    if (na0 <= minHandle || na1 <= minHandle || na0 > maxHandle * 2.0 || na1 > maxHandle * 2.0)
                        continue;

                    Point3d[] candCvs = SolveG3LinearDofs(na0, na1, bestU);
                    if (candCvs == null) continue;

                    var m = ProjectAndMeasureG3(candCvs, workU);
                    if (m.BiDev < bestBiDev - 1e-10)
                    {
                        bestCvs = candCvs;
                        bestFwdLb = m.FwdLowerBound;
                        bestBiDev = m.BiDev;
                        bestA0 = na0;
                        bestA1 = na1;
                        Array.Copy(workU, bestU, nInner);
                        improved = true;
                        break;
                    }
                }

                if (!improved)
                {
                    stepA *= 0.5;
                    if (stepA < 1e-5 * chordDist)
                        break;
                }
            }

            if (allowEarlyReject && activeDevTol < double.MaxValue)
            {
                double rejectCutoff = Math.Max(activeDevTol * 1.35, activeDevTol + 10.0 * distTol);
                if (bestFwdLb > rejectCutoff)
                {
                    minDev = bestFwdLb;
                    return null;
                }
            }

            double fairFrac = activeDevTol >= 0.05 * arcLen ? 0.95 : 0.50;
            double fairDevLimit = Math.Min(0.96 * activeDevTol, fairFrac * activeDevTol);
            if (activeDevTol < double.MaxValue && bestBiDev < 0.90 * fairDevLimit)
            {
                double origUnfair = ComputeControlPolygonUnfairness(bestCvs);
                if (origUnfair > 1.35)
                {
                    double angTolFair = Math.Max(0.1 * docAngRad, 1e-6);
                    double curvTolFair = Math.Max(0.1 * docRelTol, 1e-6);
                    double[] fairAlphas = { 0.0, 0.35, 0.8, 1.5, 2.5, 3.5 };
                    var fairSeeds = new (double A0, double A1, double[] InitU)[]
                    {
                        (aArc, aArc, uChord),
                        (Math.Max(minHandle, 0.80 * aArc), Math.Max(minHandle, 0.80 * aArc), uSCurve),
                        (Math.Max(minHandle, 0.40 * aArc), Math.Max(minHandle, 0.40 * aArc), uSCurve),
                        (Math.Max(minHandle, 0.16 * aArc), Math.Max(minHandle, 0.16 * aArc), uSCurve)
                    };
                    var fairBestU = new double[nInner];

                    for (int ai = 0; ai < fairAlphas.Length; ai++)
                    {
                        double alpha = fairAlphas[ai];
                        Point3d[] fCvs = null;
                        double fBiDev = double.MaxValue;
                        double fa0 = aArc, fa1 = aArc;

                        for (int s = 0; s < fairSeeds.Length; s++)
                        {
                            Array.Copy(fairSeeds[s].InitU, workU, nInner);
                            Point3d[] cTry = null;
                            (double FwdLowerBound, double BiDev) fm = (double.MaxValue, double.MaxValue);
                            for (int it = 0; it < 3; it++)
                            {
                                cTry = SolveG3LinearDofs(fairSeeds[s].A0, fairSeeds[s].A1, workU, alpha);
                                if (cTry == null) break;
                                fm = ProjectAndMeasureG3(cTry, workU);
                            }
                            if (cTry != null && fm.BiDev < fBiDev)
                            {
                                fCvs = cTry; fBiDev = fm.BiDev;
                                fa0 = fairSeeds[s].A0; fa1 = fairSeeds[s].A1;
                                Array.Copy(workU, fairBestU, nInner);
                            }
                        }

                        if (fCvs == null) continue;

                        double fStep = 0.14 * Math.Max(fa0, fa1);
                        for (int iter = 0; iter < 10; iter++)
                        {
                            bool imp = false;
                            for (int d = 0; d < 8; d++)
                            {
                                double na0 = fa0 + dA0[d] * fStep;
                                double na1 = fa1 + dA1[d] * fStep;
                                if (na0 <= minHandle || na1 <= minHandle || na0 > maxHandle * 2.0 || na1 > maxHandle * 2.0)
                                    continue;
                                Point3d[] cTry = SolveG3LinearDofs(na0, na1, fairBestU, alpha);
                                if (cTry == null) continue;
                                var fm = ProjectAndMeasureG3(cTry, workU);
                                if (fm.BiDev < fBiDev - 1e-10)
                                {
                                    fCvs = cTry; fBiDev = fm.BiDev; fa0 = na0; fa1 = na1;
                                    Array.Copy(workU, fairBestU, nInner);
                                    imp = true; break;
                                }
                            }
                            if (!imp)
                            {
                                fStep *= 0.5;
                                if (fStep < 1e-4 * chordDist) break;
                            }
                        }

                        if (fBiDev <= fairDevLimit && ComputeControlPolygonUnfairness(fCvs) < origUnfair - 0.10)
                        {
                            NurbsCurve fairCurve = NurbsCurve.Create(false, deg, fCvs);
                            if (fairCurve != null && fairCurve.IsValid && fairCurve.SpanCount == 1 &&
                                VerifyEndG3Continuity(crvIn, fairCurve, angTolFair, curvTolFair) &&
                                Curve.GetDistancesBetweenCurves(sampleSource, fairCurve, distTol, out double fairDev, out _, out _, out _, out _, out _) &&
                                fairDev <= fairDevLimit)
                            {
                                minDev = fairDev;
                                return fairCurve;
                            }
                            fairCurve?.Dispose();
                        }
                    }
                }
            }

            NurbsCurve g3Curve = NurbsCurve.Create(false, deg, bestCvs);
            if (g3Curve == null || !g3Curve.IsValid || g3Curve.SpanCount != 1)
            {
                g3Curve?.Dispose();
                return null;
            }

            double angTol = Math.Max(0.1 * docAngRad, 1e-6);
            double curvTol = Math.Max(0.1 * docRelTol, 1e-6);
            if (!VerifyEndG3Continuity(crvIn, g3Curve, angTol, curvTol))
            {
                g3Curve.Dispose();
                return null;
            }

            if (!Curve.GetDistancesBetweenCurves(sampleSource, g3Curve, distTol, out double exactDev, out _, out _, out _, out _, out _))
            {
                g3Curve.Dispose();
                return null;
            }

            minDev = exactDev;
            return g3Curve;
        }

        private static double[] BuildBinomialCoefficients(int deg)
        {
            var binom = new double[deg + 1];
            binom[0] = 1.0;
            for (int i = 1; i <= deg; i++)
                binom[i] = binom[i - 1] * (deg - i + 1) / i;
            return binom;
        }

        private static void FillBernsteinRow(int deg, double[] binom, double u, double[] rowOut)
        {
            if (u <= 0.0)
            {
                rowOut[0] = 1.0;
                for (int i = 1; i <= deg; i++) rowOut[i] = 0.0;
                return;
            }
            if (u >= 1.0)
            {
                for (int i = 0; i < deg; i++) rowOut[i] = 0.0;
                rowOut[deg] = 1.0;
                return;
            }

            double om = 1.0 - u;
            double uPow = 1.0;
            for (int i = 0; i <= deg; i++)
            {
                rowOut[i] = binom[i] * uPow;
                uPow *= u;
            }
            double omPow = 1.0;
            for (int i = deg; i >= 0; i--)
            {
                rowOut[i] *= omPow;
                omPow *= om;
            }
        }

        private static Point3d EvalBezierPoint(Point3d[] pts, int deg, double[] binom, double u)
        {
            if (u <= 0.0) return pts[0];
            if (u >= 1.0) return pts[deg];

            double om = 1.0 - u;
            double ratio = u / om;
            double omPow = Math.Pow(om, deg);
            double weight = omPow;

            double x = 0.0, y = 0.0, z = 0.0;
            if (om >= 0.5)
            {
                for (int i = 0; i <= deg; i++)
                {
                    double b = binom[i] * weight;
                    x += b * pts[i].X;
                    y += b * pts[i].Y;
                    z += b * pts[i].Z;
                    weight *= ratio;
                }
            }
            else
            {
                double invRatio = om / u;
                weight = Math.Pow(u, deg);
                for (int i = deg; i >= 0; i--)
                {
                    double b = binom[i] * weight;
                    x += b * pts[i].X;
                    y += b * pts[i].Y;
                    z += b * pts[i].Z;
                    weight *= invRatio;
                }
            }

            return new Point3d(x, y, z);
        }

        private static Vector3d EvalBezierVector(Vector3d[] vecs, int deg, double u)
        {
            if (deg <= 0) return vecs[0];
            if (u <= 0.0) return vecs[0];
            if (u >= 1.0) return vecs[deg];

            // De Casteljau evaluation for short derivative control polygons (deg <= 8 typically)
            var work = new Vector3d[deg + 1];
            Array.Copy(vecs, work, deg + 1);
            double om = 1.0 - u;
            for (int r = 1; r <= deg; r++)
            {
                for (int i = 0; i <= deg - r; i++)
                    work[i] = (om * work[i]) + (u * work[i + 1]);
            }
            return work[0];
        }

        private static double[] SolveDenseLinearSystem(double[,] aIn, double[] bIn, int n)
        {
            var m = new double[n, n + 1];
            for (int r = 0; r < n; r++)
            {
                for (int c = 0; c < n; c++)
                    m[r, c] = aIn[r, c];
                m[r, n] = bIn[r];
            }

            for (int col = 0; col < n; col++)
            {
                int piv = col;
                double maxAbs = Math.Abs(m[col, col]);
                for (int r = col + 1; r < n; r++)
                {
                    double v = Math.Abs(m[r, col]);
                    if (v > maxAbs)
                    {
                        maxAbs = v;
                        piv = r;
                    }
                }

                if (maxAbs < 1e-22)
                    return null;

                if (piv != col)
                {
                    for (int c = col; c <= n; c++)
                    {
                        double tmp = m[col, c];
                        m[col, c] = m[piv, c];
                        m[piv, c] = tmp;
                    }
                }

                double invDiag = 1.0 / m[col, col];
                for (int c = col; c <= n; c++)
                    m[col, c] *= invDiag;

                for (int r = col + 1; r < n; r++)
                {
                    double factor = m[r, col];
                    if (Math.Abs(factor) < 1e-24) continue;
                    for (int c = col; c <= n; c++)
                        m[r, c] -= factor * m[col, c];
                }
            }

            var x = new double[n];
            for (int r = n - 1; r >= 0; r--)
            {
                double sum = m[r, n];
                for (int c = r + 1; c < n; c++)
                    sum -= m[r, c] * x[c];
                x[r] = sum;
            }
            return x;
        }

        private static NurbsCurve BuildCubic(Point3d p0, Point3d p3, Vector3d t0, Vector3d t1, double mA, double mB, double dist)
        {
            return NurbsCurve.CreateControlPointCurve(new[]
            {
                p0,
                p0 + (mA * dist * t0),
                p3 - (mB * dist * t1),
                p3
            }, 3) as NurbsCurve;
        }

        private static bool CurvatureMatches(Vector3d kIn, Vector3d kOut, double relTol)
        {
            double maxLen = Math.Max(kIn.Length, kOut.Length);
            if (maxLen <= 1e-7)
                return true;

            return (kIn - kOut).Length / maxLen <= relTol;
        }

        private static bool JerkMatches(Vector3d jIn, Vector3d jOut, double relTol)
        {
            double maxLen = Math.Max(jIn.Length, jOut.Length);
            if (maxLen <= 1e-6)
                return true;

            return (jIn - jOut).Length / maxLen <= Math.Max(relTol * 5.0, 1e-3);
        }

        private static double ComputeBezierCvUnfairness(NurbsCurve nc)
        {
            if (nc == null || nc.Points.Count < 3) return 1.0;
            var pts = new Point3d[nc.Points.Count];
            for (int i = 0; i < pts.Length; i++)
                pts[i] = nc.Points[i].Location;
            return ComputeControlPolygonUnfairness(pts);
        }

        /// <summary>
        /// Scale-invariant control-polygon leg evenness metric (>= 1.0, where 1.0 is perfectly uniform).
        /// Emphasizes boundary tangent-leg ratios (L01:L12, and L12:L23 for degree >= 7) plus overall adjacent leg balance.
        /// </summary>
        private static double ComputeControlPolygonUnfairness(Point3d[] pts)
        {
            if (pts == null || pts.Length < 3) return 1.0;
            int nLegs = pts.Length - 1;
            var legs = new double[nLegs];
            for (int i = 0; i < nLegs; i++)
            {
                legs[i] = pts[i].DistanceTo(pts[i + 1]);
                if (legs[i] <= 1e-12) return 1e6;
            }

            double maxAdj = 1.0;
            var adj = new double[nLegs - 1];
            for (int i = 0; i < nLegs - 1; i++)
            {
                double hi = Math.Max(legs[i], legs[i + 1]);
                double lo = Math.Min(legs[i], legs[i + 1]);
                adj[i] = hi / lo;
                if (adj[i] > maxAdj) maxAdj = adj[i];
            }

            double worstBoundary = Math.Max(adj[0], adj[nLegs - 2]);
            if (nLegs >= 7 && nLegs - 3 >= 1)
            {
                worstBoundary = Math.Max(worstBoundary, Math.Max(adj[1], adj[nLegs - 3]));
            }

            return worstBoundary + 0.15 * (maxAdj - 1.0);
        }
    }
}
