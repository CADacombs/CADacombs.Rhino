using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using Rhino;
using Rhino.Geometry;

namespace CADacombs.Core.Curves
{
    public static class ConvertToUniformCurveLogic
    {
        private const int MaxLsGnSpans = 128;
        private const int HardMaxSpans = 512;
        private const int CoarseGridPerSpan = 16;

        private struct SpanEvalResult
        {
            public NurbsCurve Curve;
            public double Deviation;
            public string Log;
        }

        // Backward-compatible 5-parameter standalone overload (keeps input degree & span count)
        public static (NurbsCurve UniformCurve, double Deviation, string Log) TryMakeUniform(
            Curve crvIn,
            bool limitDev,
            double devTol,
            bool preserveEndTangents,
            bool preserveEndCurvatures)
        {
            var res = TryMakeUniformStandaloneCore(
                crvIn, limitDev, devTol,
                preserveEndTangents, preserveEndCurvatures,
                increaseSpansAsNeeded: false, maxSpans: 64, convertToNonrational: true, trackFailureDev: false);
            return (res.UniformCurve, res.Deviation, res.Log);
        }

        // 7-parameter standalone overload with IncreaseSpansAsNeeded & MaxSpans support
        public static (NurbsCurve UniformCurve, double Deviation, string Log) TryMakeUniform(
            Curve crvIn,
            bool limitDev,
            double devTol,
            bool preserveEndTangents,
            bool preserveEndCurvatures,
            bool increaseSpansAsNeeded,
            int maxSpans = 64)
        {
            var res = TryMakeUniformStandaloneCore(
                crvIn, limitDev, devTol,
                preserveEndTangents, preserveEndCurvatures,
                increaseSpansAsNeeded, maxSpans, convertToNonrational: true, trackFailureDev: false);
            return (res.UniformCurve, res.Deviation, res.Log);
        }

        // 8-parameter standalone overload adding explicit ConvertToNonrational control
        public static (NurbsCurve UniformCurve, double Deviation, string Log) TryMakeUniform(
            Curve crvIn,
            bool limitDev,
            double devTol,
            bool preserveEndTangents,
            bool preserveEndCurvatures,
            bool increaseSpansAsNeeded,
            int maxSpans,
            bool convertToNonrational)
        {
            var res = TryMakeUniformStandaloneCore(
                crvIn, limitDev, devTol,
                preserveEndTangents, preserveEndCurvatures,
                increaseSpansAsNeeded, maxSpans, convertToNonrational, trackFailureDev: false);
            return (res.UniformCurve, res.Deviation, res.Log);
        }

        // 6-parameter target-degrees overload (used by SimplifyCrvLogic & regression suite; degrees 3..5 when targetDegrees != null)
        public static (NurbsCurve UniformCurve, double Deviation, string Log) TryMakeUniform(
            Curve crvIn,
            IList<int> targetDegrees,
            bool limitDev,
            double devTol,
            bool preserveEndTangents,
            bool preserveEndCurvatures)
        {
            return TryMakeUniform(
                crvIn, targetDegrees, limitDev, devTol,
                preserveEndTangents, preserveEndCurvatures,
                convertToNonrational: true, increaseSpansAsNeeded: true, maxSpans: 48);
        }

        // 9-parameter target-degrees overload adding ConvertToNonrational & IncreaseSpansAsNeeded control
        public static (NurbsCurve UniformCurve, double Deviation, string Log) TryMakeUniform(
            Curve crvIn,
            IList<int> targetDegrees,
            bool limitDev,
            double devTol,
            bool preserveEndTangents,
            bool preserveEndCurvatures,
            bool convertToNonrational,
            bool increaseSpansAsNeeded = true,
            int maxSpans = 48)
        {
            if (targetDegrees == null)
            {
                var standalone = TryMakeUniformStandaloneCore(
                    crvIn, limitDev, devTol,
                    preserveEndTangents, preserveEndCurvatures,
                    increaseSpansAsNeeded: increaseSpansAsNeeded,
                    maxSpans: maxSpans,
                    convertToNonrational: convertToNonrational,
                    trackFailureDev: false);
                return (standalone.UniformCurve, standalone.Deviation, standalone.Log);
            }

            var res = TryMakeUniformTargetDegreesCore(
                crvIn, targetDegrees, limitDev, devTol,
                preserveEndTangents, preserveEndCurvatures,
                convertToNonrational, increaseSpansAsNeeded, maxSpans,
                trackFailureDev: false);
            return (res.UniformCurve, res.Deviation, res.Log);
        }

        // Backward-compatible 4-parameter detailed entry point
        public static (NurbsCurve UniformCurve, double Deviation, bool WasSkipped, string Log) TryMakeUniformDetailed(
            Curve crvIn,
            bool limitDev,
            double devTol,
            KnotRemovalUtils.PreserveEndType preserveEnds)
        {
            return TryMakeUniformDetailed(crvIn, limitDev, devTol, preserveEnds, increaseSpansAsNeeded: false, maxSpans: 64, convertToNonrational: true);
        }

        // Backward-compatible 6-parameter detailed entry point
        public static (NurbsCurve UniformCurve, double Deviation, bool WasSkipped, string Log) TryMakeUniformDetailed(
            Curve crvIn,
            bool limitDev,
            double devTol,
            KnotRemovalUtils.PreserveEndType preserveEnds,
            bool increaseSpansAsNeeded,
            int maxSpans = 64)
        {
            return TryMakeUniformDetailed(crvIn, limitDev, devTol, preserveEnds, increaseSpansAsNeeded, maxSpans, convertToNonrational: true);
        }

        // Full 7-parameter detailed standalone entry point for ccConvertCrvToUniform
        public static (NurbsCurve UniformCurve, double Deviation, bool WasSkipped, string Log) TryMakeUniformDetailed(
            Curve crvIn,
            bool limitDev,
            double devTol,
            KnotRemovalUtils.PreserveEndType preserveEnds,
            bool increaseSpansAsNeeded,
            int maxSpans,
            bool convertToNonrational)
        {
            bool preserveTan = preserveEnds != KnotRemovalUtils.PreserveEndType.None;
            bool preserveCurv = preserveEnds == KnotRemovalUtils.PreserveEndType.Curvature;
            return TryMakeUniformStandaloneCore(
                crvIn, limitDev, devTol,
                preserveTan, preserveCurv,
                increaseSpansAsNeeded, maxSpans, convertToNonrational, trackFailureDev: true);
        }

        // =====================================================================
        // STANDALONE MULTI-METHOD UNIFORM SOLVER
        // =====================================================================

        private static (NurbsCurve UniformCurve, double Deviation, bool WasSkipped, string Log) TryMakeUniformStandaloneCore(
            Curve crvIn,
            bool limitDev,
            double devTol,
            bool preserveEndTangents,
            bool preserveEndCurvatures,
            bool increaseSpansAsNeeded,
            int maxSpans,
            bool convertToNonrational,
            bool trackFailureDev)
        {
            if (crvIn == null)
                return (null, 0.0, true, "Input is null.");

            NurbsCurve ncIn = crvIn as NurbsCurve ?? crvIn.ToNurbsCurve();
            if (ncIn == null)
                return (null, 0.0, true, "Failed to convert input to NurbsCurve.");
            bool ownsNcIn = !ReferenceEquals(ncIn, crvIn);

            var spanCache = new Dictionary<int, SpanEvalResult>();

            try
            {
                // Skip if already uniform and either ConvertToNonrational is No or input is already non-rational.
                if ((!convertToNonrational || !ncIn.IsRational) && UniformityChecker.IsUniform(ncIn))
                    return (null, 0.0, true, convertToNonrational
                        ? "Curve is already a non-rational uniform curve."
                        : "Curve is already uniform.");

                double docAbsTol = RhinoDoc.ActiveDoc != null && RhinoDoc.ActiveDoc.ModelAbsoluteTolerance > 0.0
                    ? RhinoDoc.ActiveDoc.ModelAbsoluteTolerance
                    : 1e-3;
                double docAngRad = RhinoDoc.ActiveDoc != null && RhinoDoc.ActiveDoc.ModelAngleToleranceRadians > 0.0
                    ? RhinoDoc.ActiveDoc.ModelAngleToleranceRadians
                    : RhinoMath.ToRadians(1.0);
                double docRelTol = RhinoDoc.ActiveDoc != null && RhinoDoc.ActiveDoc.ModelRelativeTolerance > 0.0
                    ? RhinoDoc.ActiveDoc.ModelRelativeTolerance
                    : 0.01;

                double activeDevTol = limitDev ? devTol : double.MaxValue;
                double sampleTol = Math.Max(1e-6, Math.Min(0.1 * docAbsTol, limitDev && devTol > 0.0 ? 0.1 * devTol : 0.1 * docAbsTol));
                double posTol = Math.Max(1e-6, 0.01 * docAbsTol);
                double angTol = Math.Max(0.1 * docAngRad, 1e-6);
                double curvRelTol = Math.Max(0.1 * docRelTol, 1e-4);

                int deg = ncIn.Degree;
                bool isPeriodic = ncIn.IsPeriodic;
                bool isClosed = ncIn.IsClosed;
                bool wantTan = preserveEndTangents || preserveEndCurvatures;

                int baseSpans = Math.Max(1, ncIn.Points.Count - deg);
                if (isPeriodic && baseSpans < deg + 1)
                    baseSpans = deg + 1;

                int minCondSpans = 1;
                if (!isPeriodic)
                {
                    if (preserveEndCurvatures && deg >= 2)
                        minCondSpans = Math.Max(1, 6 - deg);
                    else if (wantTan)
                        minCondSpans = Math.Max(1, 4 - deg);
                }
                else
                {
                    minCondSpans = deg + 1;
                }

                double bestFailedDev = double.MaxValue;
                int clampedMaxSpans = Math.Max(2, Math.Min(HardMaxSpans, maxSpans));
                int minStartSpans = increaseSpansAsNeeded ? Math.Max(baseSpans, minCondSpans) : baseSpans;
                int effectiveMaxSpans = increaseSpansAsNeeded ? Math.Max(minStartSpans, clampedMaxSpans) : baseSpans;

                int exactSubdivSpans = increaseSpansAsNeeded
                    ? TryFindExactSubdivisionSpanCount(ncIn, minStartSpans, effectiveMaxSpans, allowRational: !convertToNonrational)
                    : -1;

                SpanEvalResult EvaluateSpanCount(int targetSpans)
                {
                    if (spanCache.TryGetValue(targetSpans, out SpanEvalResult cached))
                        return cached;

                    NurbsCurve bestCrv = null;
                    double bestDev = double.MaxValue;
                    string bestMethod = null;
                    var methodNotes = new StringBuilder();

                    void ConsiderCandidate(NurbsCurve cand, string methodLabel)
                    {
                        if (cand == null) return;

                        if (!cand.IsValid ||
                            (convertToNonrational && cand.IsRational) ||
                            cand.Degree != deg ||
                            cand.SpanCount != targetSpans ||
                            !UniformityChecker.IsUniform(cand))
                        {
                            cand.Dispose();
                            return;
                        }

                        if (!ValidateTopologyAndEnds(
                                cand, ncIn, isPeriodic, isClosed,
                                wantTan, preserveEndCurvatures,
                                posTol, angTol, curvRelTol))
                        {
                            cand.Dispose();
                            return;
                        }

                        if (!Curve.GetDistancesBetweenCurves(crvIn, cand, sampleTol, out double dev, out _, out _, out _, out _, out _))
                        {
                            cand.Dispose();
                            return;
                        }

                        if (methodNotes.Length > 0) methodNotes.Append(", ");
                        methodNotes.Append($"{methodLabel}={dev:E3}");

                        if (trackFailureDev && dev > activeDevTol && dev < bestFailedDev)
                            bestFailedDev = dev;

                        if (dev < bestDev)
                        {
                            bestCrv?.Dispose();
                            bestCrv = cand;
                            bestDev = dev;
                            bestMethod = methodLabel;
                        }
                        else
                        {
                            cand.Dispose();
                        }
                    }

                    // Method A: Exact Boehm Knot-Insertion Subdivision (when targetSpans is an exact grid multiple)
                    if (targetSpans == exactSubdivSpans)
                    {
                        NurbsCurve subdiv = TryBuildExactSubdivision(ncIn, targetSpans, allowRational: !convertToNonrational);
                        ConsiderCandidate(subdiv, "ExactSubdiv");
                    }

                    // Method B0: In-Place Weight-Preserving Rational Knot Regularization (only when ConvertToNonrational == false)
                    if (!convertToNonrational && ncIn.IsRational && targetSpans == baseSpans && ncIn.Points.Count == targetSpans + deg)
                    {
                        NurbsCurve inPlaceRat = TryBuildInPlaceRational(
                            ncIn, deg, isPeriodic, wantTan, preserveEndCurvatures);
                        ConsiderCandidate(inPlaceRat, "InPlaceRational");
                    }

                    // Method B: In-Place Non-Rational Euclidean Knot Regularization (at base CV count)
                    if (targetSpans == baseSpans && ncIn.Points.Count == targetSpans + deg)
                    {
                        NurbsCurve inPlace = TryBuildInPlaceNonRational(
                            ncIn, deg, isPeriodic, wantTan, preserveEndCurvatures);
                        ConsiderCandidate(inPlace, "InPlace");
                    }

                    // Method C: OpenNURBS Uniform Rebuild (+ End Condition Matching)
                    NurbsCurve rebuilt = TryBuildOpenNurbsRebuild(
                        ncIn, deg, targetSpans, isPeriodic, wantTan, preserveEndCurvatures);
                    ConsiderCandidate(rebuilt, "Rebuild");

                    // Method D: Constrained Least-Squares + Gauss-Newton B-Spline Refit
                    if (deg >= 2 && targetSpans <= MaxLsGnSpans)
                    {
                        NurbsCurve lsGn = TryFitConstrainedUniformBSpline(
                            crvIn, ncIn, deg, targetSpans, isPeriodic,
                            wantTan, preserveEndCurvatures, docAbsTol);
                        ConsiderCandidate(lsGn, "LeastSquaresGN");
                    }

                    string logLine = bestCrv != null
                        ? $"Uniform deg {deg}, {targetSpans} span(s) best={bestMethod} (Dev: {bestDev:E3}; [{methodNotes}])."
                        : $"No valid non-rational uniform candidate at deg {deg}, {targetSpans} span(s).";

                    var eval = new SpanEvalResult
                    {
                        Curve = bestCrv,
                        Deviation = bestCrv != null ? bestDev : double.MaxValue,
                        Log = logLine
                    };
                    spanCache[targetSpans] = eval;
                    return eval;
                }

                (NurbsCurve UniformCurve, double Deviation, bool WasSkipped, string Log) AcceptFromCache(int winningSpans)
                {
                    SpanEvalResult win = spanCache[winningSpans];
                    spanCache.Remove(winningSpans); // Detach from cache so finally block will not dispose it
                    return (win.Curve, win.Deviation, false, win.Log);
                }

                // 1. Fixed Span Count Mode (IncreaseSpansAsNeeded == false)
                if (!increaseSpansAsNeeded)
                {
                    SpanEvalResult fixedRes = EvaluateSpanCount(baseSpans);
                    if (fixedRes.Curve != null && fixedRes.Deviation <= activeDevTol)
                        return AcceptFromCache(baseSpans);

                    double failDev = (trackFailureDev && bestFailedDev < double.MaxValue) ? bestFailedDev : 0.0;
                    string failMsg = failDev > 0.0
                        ? $"Minimum deviation at {baseSpans} span(s) ({failDev:E3}) exceeded tolerance."
                        : "Could not construct a non-rational uniform curve preserving end conditions at current span count.";
                    return (null, failDev, false, failMsg);
                }

                // 2. IncreaseSpansAsNeeded == true with LimitDev == false
                if (!limitDev)
                {
                    int chosenSpans = minStartSpans;
                    SpanEvalResult bestUnbounded = EvaluateSpanCount(minStartSpans);

                    if (exactSubdivSpans > minStartSpans && exactSubdivSpans <= effectiveMaxSpans)
                    {
                        SpanEvalResult exactRes = EvaluateSpanCount(exactSubdivSpans);
                        if (exactRes.Curve != null &&
                            (bestUnbounded.Curve == null || exactRes.Deviation < bestUnbounded.Deviation))
                        {
                            chosenSpans = exactSubdivSpans;
                            bestUnbounded = exactRes;
                        }
                    }

                    if (bestUnbounded.Curve != null)
                        return AcceptFromCache(chosenSpans);

                    return (null, 0.0, false, "Could not construct a valid non-rational uniform curve.");
                }

                // 3. IncreaseSpansAsNeeded == true with LimitDev == true
                SpanEvalResult startRes = EvaluateSpanCount(minStartSpans);
                if (startRes.Curve != null && startRes.Deviation <= activeDevTol)
                    return AcceptFromCache(minStartSpans);

                if (effectiveMaxSpans > minStartSpans)
                {
                    int searchCap = effectiveMaxSpans;
                    if (exactSubdivSpans > minStartSpans && exactSubdivSpans <= effectiveMaxSpans)
                    {
                        SpanEvalResult exactRes = EvaluateSpanCount(exactSubdivSpans);
                        if (exactRes.Curve != null && exactRes.Deviation <= activeDevTol)
                            searchCap = exactSubdivSpans;
                    }

                    // Exponential bracketing: minStartSpans + 1, +2, +4, +8, ...
                    int lo = minStartSpans;
                    int foundHi = -1;
                    int step = 1;

                    while (true)
                    {
                        int probe = minStartSpans + step;
                        if (probe >= searchCap)
                        {
                            SpanEvalResult capRes = EvaluateSpanCount(searchCap);
                            if (capRes.Curve != null && capRes.Deviation <= activeDevTol)
                                foundHi = searchCap;
                            break;
                        }

                        SpanEvalResult probeRes = EvaluateSpanCount(probe);
                        if (probeRes.Curve != null && probeRes.Deviation <= activeDevTol)
                        {
                            foundHi = probe;
                            break;
                        }

                        lo = probe;
                        step *= 2;
                    }

                    // Binary search between lo (exclusive) and foundHi (inclusive) for minimum feasible span count
                    if (foundHi > 0)
                    {
                        int hi = foundHi;
                        while (lo + 1 < hi)
                        {
                            int mid = lo + (hi - lo) / 2;
                            SpanEvalResult midRes = EvaluateSpanCount(mid);
                            if (midRes.Curve != null && midRes.Deviation <= activeDevTol)
                                hi = mid;
                            else
                                lo = mid;
                        }

                        return AcceptFromCache(hi);
                    }
                }

                double outFailDev = (trackFailureDev && bestFailedDev < double.MaxValue) ? bestFailedDev : 0.0;
                string maxFailLog = outFailDev > 0.0
                    ? $"No non-rational uniform curve up to {effectiveMaxSpans} span(s) met tolerance (Best Dev: {outFailDev:E3})."
                    : $"No non-rational uniform curve up to {effectiveMaxSpans} span(s) could satisfy end conditions.";
                return (null, outFailDev, false, maxFailLog);
            }
            finally
            {
                foreach (var kvp in spanCache)
                    kvp.Value.Curve?.Dispose();
                spanCache.Clear();

                if (ownsNcIn)
                    ncIn.Dispose();
            }
        }

        // =====================================================================
        // SIMPLIFYCRV TARGET-DEGREES OVERLOAD CORE
        // =====================================================================

        private static (NurbsCurve UniformCurve, double Deviation, bool WasSkipped, string Log) TryMakeUniformTargetDegreesCore(
            Curve crvIn,
            IList<int> targetDegrees,
            bool limitDev,
            double devTol,
            bool preserveEndTangents,
            bool preserveEndCurvatures,
            bool convertToNonrational,
            bool increaseSpansAsNeeded,
            int maxSpansCap,
            bool trackFailureDev)
        {
            if (crvIn == null) return (null, 0.0, true, "Input is null.");

            NurbsCurve ncIn = crvIn as NurbsCurve ?? crvIn.ToNurbsCurve();
            if (ncIn == null) return (null, 0.0, true, "Failed to convert input to NurbsCurve.");
            bool ownsNcIn = !ReferenceEquals(ncIn, crvIn);

            try
            {
                double docAbsTol = RhinoDoc.ActiveDoc != null && RhinoDoc.ActiveDoc.ModelAbsoluteTolerance > 0.0
                    ? RhinoDoc.ActiveDoc.ModelAbsoluteTolerance
                    : 1e-3;
                double docAngRad = RhinoDoc.ActiveDoc != null && RhinoDoc.ActiveDoc.ModelAngleToleranceRadians > 0.0
                    ? RhinoDoc.ActiveDoc.ModelAngleToleranceRadians
                    : RhinoMath.ToRadians(1.0);
                double docRelTol = RhinoDoc.ActiveDoc != null && RhinoDoc.ActiveDoc.ModelRelativeTolerance > 0.0
                    ? RhinoDoc.ActiveDoc.ModelRelativeTolerance
                    : 0.01;

                double activeDevTol = limitDev ? devTol : double.MaxValue;
                double sampleTol = Math.Max(1e-6, Math.Min(0.1 * docAbsTol, limitDev && devTol > 0.0 ? 0.1 * devTol : 0.1 * docAbsTol));
                double posTol = Math.Max(1e-6, 0.01 * docAbsTol);
                double angTol = Math.Max(0.1 * docAngRad, 1e-6);
                double curvRelTol = Math.Max(0.1 * docRelTol, 1e-4);

                List<int> activeDegrees = targetDegrees
                    .Where(d => d >= 3 && d <= 5)
                    .Distinct()
                    .OrderBy(d => d)
                    .ToList();

                if (activeDegrees.Count == 0)
                    return (null, 0.0, true, "No target degrees (3-5) enabled for uniform conversion.");

                if ((!convertToNonrational || !ncIn.IsRational) &&
                    UniformityChecker.IsUniform(ncIn) &&
                    activeDegrees.Contains(ncIn.Degree))
                {
                    return (null, 0.0, true, $"Curve is already uniform at degree {ncIn.Degree}.");
                }

                double bestFailedDev = double.MaxValue;
                bool wantTan = preserveEndTangents || preserveEndCurvatures;
                bool isPeriodic = ncIn.IsPeriodic;
                bool isClosed = ncIn.IsClosed;
                int clampedCap = Math.Max(2, Math.Min(HardMaxSpans, maxSpansCap));

                bool ValidateTargetCandidate(NurbsCurve cand, int expectedDeg, int expectedSpans, out double candDev)
                {
                    candDev = double.MaxValue;
                    if (cand == null || !cand.IsValid) return false;
                    if (convertToNonrational && cand.IsRational) return false;
                    if (cand.Degree != expectedDeg || cand.SpanCount != expectedSpans) return false;
                    if (!UniformityChecker.IsUniform(cand)) return false;

                    if (!ValidateTopologyAndEnds(
                            cand, ncIn, isPeriodic, isClosed,
                            wantTan, preserveEndCurvatures,
                            posTol, angTol, curvRelTol))
                    {
                        return false;
                    }

                    return Curve.GetDistancesBetweenCurves(crvIn, cand, sampleTol, out candDev, out _, out _, out _, out _, out _);
                }

                // 1. Same-degree fast paths when ncIn.Degree is in activeDegrees
                if (activeDegrees.Contains(ncIn.Degree))
                {
                    int inDeg = ncIn.Degree;
                    int inBaseSpans = Math.Max(1, ncIn.Points.Count - inDeg);
                    if (isPeriodic && inBaseSpans < inDeg + 1) inBaseSpans = inDeg + 1;
                    int inMaxSpans = increaseSpansAsNeeded
                        ? Math.Max(inBaseSpans, Math.Min(clampedCap, Math.Max(ncIn.SpanCount * 3, 12)))
                        : inBaseSpans;

                    // 1a. Exact Boehm knot subdivision (0 geometric deviation)
                    if (increaseSpansAsNeeded)
                    {
                        int subdivSpans = TryFindExactSubdivisionSpanCount(ncIn, inBaseSpans + 1, inMaxSpans, allowRational: !convertToNonrational);
                        if (subdivSpans > 0)
                        {
                            NurbsCurve subdiv = TryBuildExactSubdivision(ncIn, subdivSpans, allowRational: !convertToNonrational);
                            if (ValidateTargetCandidate(subdiv, inDeg, subdivSpans, out double subdivDev) && subdivDev <= activeDevTol)
                                return (subdiv, subdivDev, false, $"Exact subdivision uniform deg {inDeg} ({subdivSpans} spans, Dev: {subdivDev:E3}).");
                            subdiv?.Dispose();
                        }
                    }

                    // 1b. In-place knot regularization (rational weight-preserving when allowed, plus non-rational Euclidean)
                    bool hasSimpleKnots = isPeriodic || (ncIn.Points.Count == ncIn.SpanCount + inDeg);
                    bool enoughCvsForCurv = !preserveEndCurvatures || isPeriodic || ncIn.Points.Count >= 6;

                    if (hasSimpleKnots && enoughCvsForCurv)
                    {
                        NurbsCurve bestDirect = null;
                        double bestDirectDev = double.MaxValue;

                        if (!convertToNonrational && ncIn.IsRational)
                        {
                            NurbsCurve ratDirect = TryBuildInPlaceRational(ncIn, inDeg, isPeriodic, wantTan, preserveEndCurvatures);
                            if (ValidateTargetCandidate(ratDirect, inDeg, ncIn.SpanCount, out double ratDev))
                            {
                                if (ratDev <= activeDevTol)
                                {
                                    bestDirect = ratDirect;
                                    bestDirectDev = ratDev;
                                    ratDirect = null;
                                }
                                else if (trackFailureDev && ratDev < bestFailedDev)
                                {
                                    bestFailedDev = ratDev;
                                }
                            }
                            ratDirect?.Dispose();
                        }

                        if (!ncIn.IsRational || convertToNonrational)
                        {
                            NurbsCurve nonRatDirect = TryBuildInPlaceNonRational(ncIn, inDeg, isPeriodic, wantTan, preserveEndCurvatures);
                            if (ValidateTargetCandidate(nonRatDirect, inDeg, ncIn.SpanCount, out double nrDev))
                            {
                                if (nrDev <= activeDevTol && nrDev < bestDirectDev)
                                {
                                    bestDirect?.Dispose();
                                    bestDirect = nonRatDirect;
                                    bestDirectDev = nrDev;
                                    nonRatDirect = null;
                                }
                                else if (trackFailureDev && nrDev < bestFailedDev)
                                {
                                    bestFailedDev = nrDev;
                                }
                            }
                            nonRatDirect?.Dispose();
                        }

                        if (bestDirect != null)
                            return (bestDirect, bestDirectDev, false, $"Successfully made uniform at degree {inDeg} (Dev: {bestDirectDev:E3}).");
                    }
                }

                // 2. Ascending degree & span search (competing OpenNURBS Rebuild with LeastSquaresGN at base span count)
                foreach (int deg in activeDegrees)
                {
                    int minSpans = (!isPeriodic && preserveEndCurvatures)
                        ? Math.Max(2, 6 - deg)
                        : Math.Max(2, isPeriodic ? deg + 1 : 2);

                    int baseTargetSpans = Math.Max(minSpans, ncIn.SpanCount);
                    int startSpans = increaseSpansAsNeeded ? minSpans : baseTargetSpans;
                    int effMaxSpans = increaseSpansAsNeeded
                        ? Math.Max(baseTargetSpans, Math.Min(clampedCap, Math.Max(ncIn.SpanCount * 3, 12)))
                        : baseTargetSpans;

                    for (int nSpans = startSpans; nSpans <= effMaxSpans; nSpans++)
                    {
                        NurbsCurve bestAtSpan = null;
                        double bestAtSpanDev = double.MaxValue;

                        NurbsCurve rebuilt = TryBuildOpenNurbsRebuild(ncIn, deg, nSpans, isPeriodic, wantTan, preserveEndCurvatures);
                        if (ValidateTargetCandidate(rebuilt, deg, nSpans, out double rebDev))
                        {
                            if (rebDev <= activeDevTol)
                            {
                                bestAtSpan = rebuilt;
                                bestAtSpanDev = rebDev;
                                rebuilt = null;
                            }
                            else if (trackFailureDev && rebDev < bestFailedDev)
                            {
                                bestFailedDev = rebDev;
                            }
                        }
                        rebuilt?.Dispose();

                        if ((nSpans == baseTargetSpans || !increaseSpansAsNeeded) && nSpans <= MaxLsGnSpans)
                        {
                            NurbsCurve lsGn = TryFitConstrainedUniformBSpline(
                                crvIn, ncIn, deg, nSpans, isPeriodic,
                                wantTan, preserveEndCurvatures, docAbsTol);
                            if (ValidateTargetCandidate(lsGn, deg, nSpans, out double lsDev))
                            {
                                if (lsDev <= activeDevTol && lsDev < bestAtSpanDev)
                                {
                                    bestAtSpan?.Dispose();
                                    bestAtSpan = lsGn;
                                    bestAtSpanDev = lsDev;
                                    lsGn = null;
                                }
                                else if (trackFailureDev && lsDev < bestFailedDev)
                                {
                                    bestFailedDev = lsDev;
                                }
                            }
                            lsGn?.Dispose();
                        }

                        if (bestAtSpan != null)
                        {
                            return (bestAtSpan, bestAtSpanDev, false,
                                $"Uniform deg {deg} ({bestAtSpan.SpanCount} spans, Dev: {bestAtSpanDev:E3}).");
                        }
                    }
                }

                double outFailDev = (trackFailureDev && bestFailedDev < double.MaxValue) ? bestFailedDev : 0.0;
                return (null, outFailDev, false, "No uniform curve within target degrees (3-5) met the deviation tolerance.");
            }
            finally
            {
                if (ownsNcIn) ncIn.Dispose();
            }
        }

        // =====================================================================
        // CANDIDATE GENERATORS (METHODS A, B, C, D)
        // =====================================================================

        private static int TryFindExactSubdivisionSpanCount(NurbsCurve ncIn, int minSpans, int maxSpans, bool allowRational = false)
        {
            if (ncIn == null || (!allowRational && ncIn.IsRational) || ncIn.IsPeriodic)
                return -1;

            int deg = ncIn.Degree;
            int m0 = ncIn.SpanCount;
            if (m0 < 2 || ncIn.Points.Count != m0 + deg)
                return -1;

            double[] sv = ncIn.SpanVector();
            if (sv == null || sv.Length != m0 + 1)
                return -1;

            double t0 = sv[0];
            double domLen = sv[m0] - t0;
            if (domLen <= RhinoMath.ZeroTolerance)
                return -1;

            int startM = Math.Max(m0 + 1, minSpans);
            for (int candM = startM; candM <= maxSpans; candM++)
            {
                int prevGridIdx = 0;
                bool allOnGrid = true;

                for (int i = 1; i < m0; i++)
                {
                    double ratio = ((sv[i] - t0) / domLen) * candM;
                    int gridIdx = (int)Math.Round(ratio);
                    if (Math.Abs(ratio - gridIdx) > 1e-5 || gridIdx <= prevGridIdx || gridIdx >= candM)
                    {
                        allOnGrid = false;
                        break;
                    }
                    prevGridIdx = gridIdx;
                }

                if (allOnGrid)
                    return candM;
            }

            return -1;
        }

        private static NurbsCurve TryBuildExactSubdivision(NurbsCurve ncIn, int targetSpans, bool allowRational = false)
        {
            if (ncIn == null || (!allowRational && ncIn.IsRational) || ncIn.IsPeriodic)
                return null;

            double[] sv = ncIn.SpanVector();
            if (sv == null || sv.Length < 3)
                return null;

            double t0 = sv[0];
            double domLen = sv[sv.Length - 1] - t0;
            if (domLen <= RhinoMath.ZeroTolerance)
                return null;

            var existingGrid = new bool[targetSpans];
            for (int i = 1; i < sv.Length - 1; i++)
            {
                int idx = (int)Math.Round(((sv[i] - t0) / domLen) * targetSpans);
                if (idx <= 0 || idx >= targetSpans)
                    return null;
                existingGrid[idx] = true;
            }

            NurbsCurve subdiv = ncIn.DuplicateCurve() as NurbsCurve;
            if (subdiv == null)
                return null;

            for (int g = 1; g < targetSpans; g++)
            {
                if (!existingGrid[g])
                {
                    double tInsert = t0 + (domLen * g) / targetSpans;
                    if (!subdiv.Knots.InsertKnot(tInsert, 1))
                    {
                        subdiv.Dispose();
                        return null;
                    }
                }
            }

            subdiv.Knots.CreateUniformKnots(1.0);
            if (!subdiv.IsValid || (!allowRational && subdiv.IsRational) || subdiv.SpanCount != targetSpans)
            {
                subdiv.Dispose();
                return null;
            }

            return subdiv;
        }

        private static NurbsCurve TryBuildInPlaceRational(
            NurbsCurve ncIn,
            int deg,
            bool isPeriodic,
            bool wantTan,
            bool preserveEndCurvatures)
        {
            int nPts = ncIn.Points.Count;
            if (!isPeriodic && preserveEndCurvatures && deg >= 2 && nPts < 6)
                return null;

            NurbsCurve ncDirect = ncIn.DuplicateCurve() as NurbsCurve;
            if (ncDirect == null)
                return null;

            if (isPeriodic)
                ncDirect.Knots.CreatePeriodicKnots(1.0);
            else
                ncDirect.Knots.CreateUniformKnots(1.0);

            if (!ncDirect.IsValid)
            {
                ncDirect.Dispose();
                return null;
            }

            if (!isPeriodic && wantTan)
            {
                var condType = (preserveEndCurvatures && deg >= 2)
                    ? NurbsCurve.NurbsCurveEndConditionType.Curvature
                    : NurbsCurve.NurbsCurveEndConditionType.Tangency;

                if (!MatchEndConditions(ncDirect, ncIn, condType))
                {
                    ncDirect.Dispose();
                    return null;
                }
            }

            return ncDirect;
        }

        private static NurbsCurve TryBuildInPlaceNonRational(
            NurbsCurve ncIn,
            int deg,
            bool isPeriodic,
            bool wantTan,
            bool preserveEndCurvatures)
        {
            int nPts = ncIn.Points.Count;
            if (!isPeriodic && preserveEndCurvatures && deg >= 2 && nPts < 6)
                return null;

            var ncDirect = new NurbsCurve(3, false, deg + 1, nPts);
            for (int i = 0; i < nPts; i++)
                ncDirect.Points.SetPoint(i, ncIn.Points[i].Location);

            if (isPeriodic)
                ncDirect.Knots.CreatePeriodicKnots(1.0);
            else
                ncDirect.Knots.CreateUniformKnots(1.0);

            if (!ncDirect.IsValid)
            {
                ncDirect.Dispose();
                return null;
            }

            if (!isPeriodic && wantTan)
            {
                var condType = (preserveEndCurvatures && deg >= 2)
                    ? NurbsCurve.NurbsCurveEndConditionType.Curvature
                    : NurbsCurve.NurbsCurveEndConditionType.Tangency;

                if (!MatchEndConditions(ncDirect, ncIn, condType))
                {
                    ncDirect.Dispose();
                    return null;
                }
            }

            return ncDirect;
        }

        private static NurbsCurve TryBuildOpenNurbsRebuild(
            NurbsCurve ncIn,
            int deg,
            int targetSpans,
            bool isPeriodic,
            bool wantTan,
            bool preserveEndCurvatures)
        {
            if (isPeriodic && targetSpans < deg + 1)
                return null;

            if (!isPeriodic && preserveEndCurvatures && deg >= 2 && (targetSpans + deg) < 6)
                return null;

            int reqPointCount = isPeriodic ? targetSpans : (targetSpans + deg);
            NurbsCurve rebuilt = ncIn.Rebuild(reqPointCount, deg, wantTan);

            // When ncIn is closed but non-periodic (e.g. a rational circle), Rhino's Rebuild may
            // return a periodic curve interpreting reqPointCount as SpanCount instead of Points.Count.
            if (rebuilt != null && !isPeriodic && rebuilt.IsPeriodic && rebuilt.SpanCount != targetSpans)
            {
                rebuilt.Dispose();
                rebuilt = targetSpans >= deg + 1 ? ncIn.Rebuild(targetSpans, deg, wantTan) : null;
            }

            if (rebuilt == null || !rebuilt.IsValid)
            {
                rebuilt?.Dispose();
                return null;
            }

            if (!rebuilt.IsPeriodic && wantTan)
            {
                var condType = (preserveEndCurvatures && deg >= 2)
                    ? NurbsCurve.NurbsCurveEndConditionType.Curvature
                    : NurbsCurve.NurbsCurveEndConditionType.Tangency;

                if (!MatchEndConditions(rebuilt, ncIn, condType))
                {
                    rebuilt.Dispose();
                    return null;
                }
            }

            return rebuilt;
        }

        // =====================================================================
        // METHOD D: CONSTRAINED LEAST-SQUARES + GAUSS-NEWTON B-SPLINE FITTER
        // =====================================================================

        private static NurbsCurve TryFitConstrainedUniformBSpline(
            Curve crvIn,
            NurbsCurve ncIn,
            int deg,
            int m,
            bool isPeriodic,
            bool wantTan,
            bool preserveEndCurvatures,
            double docAbsTol)
        {
            if (deg < 2 || m < 1)
                return null;

            int n = m + deg;
            if (isPeriodic && m < deg + 1)
                return null;
            if (!isPeriodic && preserveEndCurvatures && n < 6)
                return null;
            if (!isPeriodic && wantTan && !preserveEndCurvatures && n < 4)
                return null;

            int segCount = Math.Max(96, 4 * m + 2 * deg);
            double[] tSamples = ncIn.DivideByCount(segCount, true, out Point3d[] samples);
            if (samples == null || samples.Length != segCount + 1 || tSamples == null || tSamples.Length != segCount + 1)
            {
                samples = new Point3d[segCount + 1];
                tSamples = new double[segCount + 1];
                Interval domIn = ncIn.Domain;
                for (int i = 0; i <= segCount; i++)
                {
                    double ti = domIn.ParameterAt(i / (double)segCount);
                    tSamples[i] = ti;
                    samples[i] = ncIn.PointAt(ti);
                }
            }

            var cumLen = new double[segCount + 1];
            double arcLen = 0.0;
            for (int i = 1; i <= segCount; i++)
            {
                arcLen += samples[i - 1].DistanceTo(samples[i]);
                cumLen[i] = arcLen;
            }
            if (arcLen <= RhinoMath.ZeroTolerance)
                return null;

            var uChord = new double[segCount + 1];
            for (int i = 0; i <= segCount; i++)
                uChord[i] = m * (cumLen[i] / arcLen);
            uChord[0] = 0.0;
            uChord[segCount] = m;

            double[] inSpanVec = ncIn.SpanVector();
            double[] uSpan = BuildSpanMappedSeed(tSamples, inSpanVec, m);

            double[] tFull = BuildFullUniformKnots(m, deg, isPeriodic);

            if (isPeriodic)
            {
                return FitPeriodicUniformBSpline(samples, segCount, uChord, uSpan, deg, m, tFull);
            }

            Point3d pStart = crvIn.PointAtStart;
            Point3d pEnd = crvIn.IsClosed ? pStart : crvIn.PointAtEnd;

            if (!wantTan)
            {
                return FitClampedPositionBSpline(samples, segCount, pStart, pEnd, uChord, uSpan, deg, m, tFull);
            }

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

            if (!preserveEndCurvatures)
            {
                return FitClampedG1BSpline(samples, segCount, pStart, pEnd, t0, t1, arcLen, uChord, uSpan, deg, m, tFull);
            }

            Vector3d k0Raw = crvIn.CurvatureAt(dom.T0);
            Vector3d k1Raw = crvIn.CurvatureAt(dom.T1);
            if (!k0Raw.IsValid) k0Raw = Vector3d.Zero;
            if (!k1Raw.IsValid) k1Raw = Vector3d.Zero;

            Vector3d k0 = k0Raw - (k0Raw * t0) * t0;
            Vector3d k1 = k1Raw - (k1Raw * t1) * t1;

            double dtFirst = (inSpanVec != null && inSpanVec.Length >= 2) ? (inSpanVec[1] - inSpanVec[0]) : (dom.Length / m);
            double dtLast = (inSpanVec != null && inSpanVec.Length >= 2) ? (inSpanVec[inSpanVec.Length - 1] - inSpanVec[inSpanVec.Length - 2]) : (dom.Length / m);
            double spanRatio = (inSpanVec != null && inSpanVec.Length >= 2) ? ((inSpanVec.Length - 1) / (double)m) : 1.0;

            double a0Local = d1Start.Length * dtFirst * spanRatio / deg;
            double a1Local = d1End.Length * dtLast * spanRatio / deg;

            return FitClampedG2BSpline(
                samples, segCount, pStart, pEnd, t0, t1, k0, k1,
                arcLen, a0Local, a1Local, uChord, uSpan, deg, m, tFull);
        }

        private static NurbsCurve FitPeriodicUniformBSpline(
            Point3d[] samples,
            int segCount,
            double[] uChord,
            double[] uSpan,
            int deg,
            int m,
            double[] tFull)
        {
            int nPts = m + deg;
            var basis0 = new double[deg + 1];
            var basis1 = new double[deg];
            var basis2 = new double[Math.Max(1, deg - 1)];
            var leftBuf = new double[deg + 1];
            var rightBuf = new double[deg + 1];

            double[][] seeds = uSpan != null ? new[] { uChord, uSpan } : new[] { uChord };
            Point3d[] bestCvs = null;
            double bestDev = double.MaxValue;
            var workU = new double[segCount];

            for (int sIdx = 0; sIdx < seeds.Length; sIdx++)
            {
                Array.Copy(seeds[sIdx], workU, segCount);
                Point3d[] curCvs = null;

                for (int it = 0; it < 5; it++)
                {
                    var gram = new double[m, m];
                    var rx = new double[m];
                    var ry = new double[m];
                    var rz = new double[m];

                    for (int k = 0; k < segCount; k++)
                    {
                        double u = WrapPeriod(workU[k], m);
                        int span = Math.Min(m - 1, Math.Max(0, (int)Math.Floor(u)));
                        FillBasisFunctions(deg + span, u, deg, tFull, basis0, leftBuf, rightBuf);

                        Point3d qk = samples[k];
                        for (int r1 = 0; r1 <= deg; r1++)
                        {
                            double b1 = basis0[r1];
                            if (b1 == 0.0) continue;
                            int i1 = (span + r1) % m;
                            rx[i1] += b1 * qk.X;
                            ry[i1] += b1 * qk.Y;
                            rz[i1] += b1 * qk.Z;

                            for (int r2 = 0; r2 <= deg; r2++)
                            {
                                int i2 = (span + r2) % m;
                                gram[i1, i2] += b1 * basis0[r2];
                            }
                        }
                    }

                    AddRidgeRegularization(gram, m);
                    var chol = new double[m, m];
                    if (!TryCholeskyFactor(gram, m, chol))
                    {
                        curCvs = null;
                        break;
                    }

                    double[] sx = SolveCholeskyVector(chol, rx, m);
                    double[] sy = SolveCholeskyVector(chol, ry, m);
                    double[] sz = SolveCholeskyVector(chol, rz, m);

                    curCvs = new Point3d[nPts];
                    for (int i = 0; i < m; i++)
                        curCvs[i] = new Point3d(sx[i], sy[i], sz[i]);
                    for (int j = 0; j < deg; j++)
                        curCvs[m + j] = curCvs[j];

                    if (it < 4)
                    {
                        ProjectSamplesOntoBSpline(
                            samples, segCount, curCvs, deg, m, isPeriodic: true, tFull,
                            workU, basis0, basis1, basis2, leftBuf, rightBuf, out _);
                    }
                }

                if (curCvs != null)
                {
                    ProjectSamplesOntoBSpline(
                        samples, segCount, curCvs, deg, m, isPeriodic: true, tFull,
                        null, basis0, basis1, basis2, leftBuf, rightBuf, out double maxSampleDev);
                    if (maxSampleDev < bestDev)
                    {
                        bestDev = maxSampleDev;
                        bestCvs = curCvs;
                    }
                }
            }

            if (bestCvs == null)
                return null;

            return CreateUniformNurbsFromControlPoints(bestCvs, deg, isPeriodic: true);
        }

        private static NurbsCurve FitClampedPositionBSpline(
            Point3d[] samples,
            int segCount,
            Point3d pStart,
            Point3d pEnd,
            double[] uChord,
            double[] uSpan,
            int deg,
            int m,
            double[] tFull)
        {
            int n = m + deg;
            int p = n - 2;
            if (p == 0)
            {
                return CreateUniformNurbsFromControlPoints(new[] { pStart, pEnd }, deg, isPeriodic: false);
            }

            var basis0 = new double[deg + 1];
            var basis1 = new double[deg];
            var basis2 = new double[Math.Max(1, deg - 1)];
            var leftBuf = new double[deg + 1];
            var rightBuf = new double[deg + 1];

            double[][] seeds = uSpan != null ? new[] { uChord, uSpan } : new[] { uChord };
            Point3d[] bestCvs = null;
            double bestDev = double.MaxValue;
            var workU = new double[segCount + 1];

            for (int sIdx = 0; sIdx < seeds.Length; sIdx++)
            {
                Array.Copy(seeds[sIdx], workU, segCount + 1);
                Point3d[] curCvs = null;

                for (int it = 0; it < 5; it++)
                {
                    var gram = new double[p, p];
                    var rx = new double[p];
                    var ry = new double[p];
                    var rz = new double[p];

                    for (int k = 1; k < segCount; k++)
                    {
                        double u = Math.Max(0.0, Math.Min(m, workU[k]));
                        int span = Math.Min(m - 1, Math.Max(0, (int)Math.Floor(u)));
                        FillBasisFunctions(deg + span, u, deg, tFull, basis0, leftBuf, rightBuf);

                        double n0 = (span == 0) ? basis0[0] : 0.0;
                        double nn = (span + deg == n - 1) ? basis0[deg] : 0.0;
                        Point3d qk = samples[k];
                        double rkx = qk.X - n0 * pStart.X - nn * pEnd.X;
                        double rky = qk.Y - n0 * pStart.Y - nn * pEnd.Y;
                        double rkz = qk.Z - n0 * pStart.Z - nn * pEnd.Z;

                        for (int r1 = 0; r1 <= deg; r1++)
                        {
                            int idx1 = span + r1 - 1;
                            if (idx1 < 0 || idx1 >= p) continue;
                            double b1 = basis0[r1];
                            rx[idx1] += b1 * rkx;
                            ry[idx1] += b1 * rky;
                            rz[idx1] += b1 * rkz;

                            for (int r2 = 0; r2 <= deg; r2++)
                            {
                                int idx2 = span + r2 - 1;
                                if (idx2 < 0 || idx2 >= p) continue;
                                gram[idx1, idx2] += b1 * basis0[r2];
                            }
                        }
                    }

                    AddRidgeRegularization(gram, p);
                    var chol = new double[p, p];
                    if (!TryCholeskyFactor(gram, p, chol))
                    {
                        curCvs = null;
                        break;
                    }

                    double[] sx = SolveCholeskyVector(chol, rx, p);
                    double[] sy = SolveCholeskyVector(chol, ry, p);
                    double[] sz = SolveCholeskyVector(chol, rz, p);

                    curCvs = new Point3d[n];
                    curCvs[0] = pStart;
                    for (int i = 0; i < p; i++)
                        curCvs[1 + i] = new Point3d(sx[i], sy[i], sz[i]);
                    curCvs[n - 1] = pEnd;

                    if (it < 4)
                    {
                        ProjectSamplesOntoBSpline(
                            samples, segCount, curCvs, deg, m, isPeriodic: false, tFull,
                            workU, basis0, basis1, basis2, leftBuf, rightBuf, out _);
                    }
                }

                if (curCvs != null)
                {
                    ProjectSamplesOntoBSpline(
                        samples, segCount, curCvs, deg, m, isPeriodic: false, tFull,
                        null, basis0, basis1, basis2, leftBuf, rightBuf, out double maxSampleDev);
                    if (maxSampleDev < bestDev)
                    {
                        bestDev = maxSampleDev;
                        bestCvs = curCvs;
                    }
                }
            }

            if (bestCvs == null)
                return null;

            return CreateUniformNurbsFromControlPoints(bestCvs, deg, isPeriodic: false);
        }

        private static NurbsCurve FitClampedG1BSpline(
            Point3d[] samples,
            int segCount,
            Point3d pStart,
            Point3d pEnd,
            Vector3d t0,
            Vector3d t1,
            double arcLen,
            double[] uChord,
            double[] uSpan,
            int deg,
            int m,
            double[] tFull)
        {
            int n = m + deg;
            int p = n - 4;
            if (p < 0)
                return null;

            Vector3d v0 = t0;
            Vector3d v1 = -t1;
            double v0DotV1 = v0 * v1;
            double sMin = Math.Max(1e-5 * arcLen / (m * deg), RhinoMath.ZeroTolerance);
            double sMax = 4.0 * arcLen / deg;

            var basis0 = new double[deg + 1];
            var basis1 = new double[deg];
            var basis2 = new double[Math.Max(1, deg - 1)];
            var leftBuf = new double[deg + 1];
            var rightBuf = new double[deg + 1];

            double[][] seeds = uSpan != null ? new[] { uChord, uSpan } : new[] { uChord };
            Point3d[] bestCvs = null;
            double bestDev = double.MaxValue;
            var workU = new double[segCount + 1];

            for (int sIdx = 0; sIdx < seeds.Length; sIdx++)
            {
                Array.Copy(seeds[sIdx], workU, segCount + 1);
                Point3d[] curCvs = null;

                for (int it = 0; it < 5; it++)
                {
                    var gram = p > 0 ? new double[p, p] : null;
                    var rx = p > 0 ? new double[p] : null;
                    var ry = p > 0 ? new double[p] : null;
                    var rz = p > 0 ? new double[p] : null;
                    var c0 = p > 0 ? new double[p] : null;
                    var c1 = p > 0 ? new double[p] : null;

                    double phi00 = 0.0, phi11 = 0.0, phi01 = 0.0;
                    Vector3d phi0R = Vector3d.Zero;
                    Vector3d phi1R = Vector3d.Zero;

                    for (int k = 1; k < segCount; k++)
                    {
                        double u = Math.Max(0.0, Math.Min(m, workU[k]));
                        int span = Math.Min(m - 1, Math.Max(0, (int)Math.Floor(u)));
                        FillBasisFunctions(deg + span, u, deg, tFull, basis0, leftBuf, rightBuf);

                        double b0 = (span == 0) ? basis0[0] : 0.0;
                        double ph0 = (1 >= span && 1 <= span + deg) ? basis0[1 - span] : 0.0;
                        double ph1 = (n - 2 >= span && n - 2 <= span + deg) ? basis0[(n - 2) - span] : 0.0;
                        double bn1 = (span + deg == n - 1) ? basis0[deg] : 0.0;

                        Point3d qk = samples[k];
                        double wStart = b0 + ph0;
                        double wEnd = ph1 + bn1;
                        Vector3d rk = new Vector3d(
                            qk.X - wStart * pStart.X - wEnd * pEnd.X,
                            qk.Y - wStart * pStart.Y - wEnd * pEnd.Y,
                            qk.Z - wStart * pStart.Z - wEnd * pEnd.Z);

                        phi00 += ph0 * ph0;
                        phi11 += ph1 * ph1;
                        phi01 += ph0 * ph1;
                        phi0R += ph0 * rk;
                        phi1R += ph1 * rk;

                        if (p > 0)
                        {
                            for (int r1 = 0; r1 <= deg; r1++)
                            {
                                int idx1 = span + r1 - 2;
                                if (idx1 < 0 || idx1 >= p) continue;
                                double psi1 = basis0[r1];
                                rx[idx1] += psi1 * rk.X;
                                ry[idx1] += psi1 * rk.Y;
                                rz[idx1] += psi1 * rk.Z;
                                c0[idx1] += psi1 * ph0;
                                c1[idx1] += psi1 * ph1;

                                for (int r2 = 0; r2 <= deg; r2++)
                                {
                                    int idx2 = span + r2 - 2;
                                    if (idx2 < 0 || idx2 >= p) continue;
                                    gram[idx1, idx2] += psi1 * basis0[r2];
                                }
                            }
                        }
                    }

                    double[] xbX = null, xbY = null, xbZ = null, w0 = null, w1 = null;
                    double h00 = phi00;
                    double h11 = phi11;
                    double h01 = phi01 * v0DotV1;
                    Vector3d adj0R = phi0R;
                    Vector3d adj1R = phi1R;

                    if (p > 0)
                    {
                        AddRidgeRegularization(gram, p);
                        var chol = new double[p, p];
                        if (!TryCholeskyFactor(gram, p, chol))
                        {
                            curCvs = null;
                            break;
                        }

                        xbX = SolveCholeskyVector(chol, rx, p);
                        xbY = SolveCholeskyVector(chol, ry, p);
                        xbZ = SolveCholeskyVector(chol, rz, p);
                        w0 = SolveCholeskyVector(chol, c0, p);
                        w1 = SolveCholeskyVector(chol, c1, p);

                        double c0w0 = 0.0, c1w1 = 0.0, c0w1 = 0.0;
                        Vector3d c0Xb = Vector3d.Zero;
                        Vector3d c1Xb = Vector3d.Zero;
                        for (int i = 0; i < p; i++)
                        {
                            c0w0 += c0[i] * w0[i];
                            c1w1 += c1[i] * w1[i];
                            c0w1 += c0[i] * w1[i];
                            c0Xb += new Vector3d(c0[i] * xbX[i], c0[i] * xbY[i], c0[i] * xbZ[i]);
                            c1Xb += new Vector3d(c1[i] * xbX[i], c1[i] * xbY[i], c1[i] * xbZ[i]);
                        }

                        h00 = phi00 - c0w0;
                        h11 = phi11 - c1w1;
                        h01 = (phi01 - c0w1) * v0DotV1;
                        adj0R = phi0R - c0Xb;
                        adj1R = phi1R - c1Xb;
                    }

                    double g0 = adj0R * v0;
                    double g1 = adj1R * v1;
                    SolveBounded2x2(h00, h01, h11, g0, g1, sMin, sMax, sMin, sMax, arcLen / (m * deg), out double s0, out double s1);

                    curCvs = new Point3d[n];
                    curCvs[0] = pStart;
                    curCvs[1] = pStart + (s0 * v0);
                    if (p > 0)
                    {
                        for (int i = 0; i < p; i++)
                        {
                            Vector3d corr = (s0 * w0[i]) * v0 + (s1 * w1[i]) * v1;
                            curCvs[2 + i] = new Point3d(xbX[i] - corr.X, xbY[i] - corr.Y, xbZ[i] - corr.Z);
                        }
                    }
                    curCvs[n - 2] = pEnd + (s1 * v1);
                    curCvs[n - 1] = pEnd;

                    if (it < 4)
                    {
                        ProjectSamplesOntoBSpline(
                            samples, segCount, curCvs, deg, m, isPeriodic: false, tFull,
                            workU, basis0, basis1, basis2, leftBuf, rightBuf, out _);
                    }
                }

                if (curCvs != null)
                {
                    ProjectSamplesOntoBSpline(
                        samples, segCount, curCvs, deg, m, isPeriodic: false, tFull,
                        null, basis0, basis1, basis2, leftBuf, rightBuf, out double maxSampleDev);
                    if (maxSampleDev < bestDev)
                    {
                        bestDev = maxSampleDev;
                        bestCvs = curCvs;
                    }
                }
            }

            if (bestCvs == null)
                return null;

            return CreateUniformNurbsFromControlPoints(bestCvs, deg, isPeriodic: false);
        }

        private static NurbsCurve FitClampedG2BSpline(
            Point3d[] samples,
            int segCount,
            Point3d pStart,
            Point3d pEnd,
            Vector3d t0,
            Vector3d t1,
            Vector3d k0,
            Vector3d k1,
            double arcLen,
            double a0LocalSeed,
            double a1LocalSeed,
            double[] uChord,
            double[] uSpan,
            int deg,
            int m,
            double[] tFull)
        {
            int n = m + deg;
            int p = n - 6;
            if (p < 0 || deg < 2)
                return null;

            Vector3d v0 = t0;
            Vector3d v1 = -t1;
            double v0DotV1 = v0 * v1;

            double delta2 = Math.Min(m, 2);
            double tMult = 1.0 + delta2;
            double curvScale = (delta2 * deg) / (double)(deg - 1);

            var basis0 = new double[deg + 1];
            var basis1 = new double[deg];
            var basis2 = new double[Math.Max(1, deg - 1)];
            var leftBuf = new double[deg + 1];
            var rightBuf = new double[deg + 1];

            Point3d[] SolveLinearG2Dofs(double a0, double a1, double[] uVec)
            {
                Point3d c0Pt = pStart;
                Point3d c1Pt = pStart + (a0 * t0);
                Point3d c2Base = pStart + ((tMult * a0) * t0) + ((curvScale * a0 * a0) * k0);

                Point3d cn1Pt = pEnd;
                Point3d cn2Pt = pEnd - (a1 * t1);
                Point3d cn3Base = pEnd - ((tMult * a1) * t1) + ((curvScale * a1 * a1) * k1);

                var gram = p > 0 ? new double[p, p] : null;
                var rx = p > 0 ? new double[p] : null;
                var ry = p > 0 ? new double[p] : null;
                var rz = p > 0 ? new double[p] : null;
                var c0 = p > 0 ? new double[p] : null;
                var c1 = p > 0 ? new double[p] : null;

                double phi00 = 0.0, phi11 = 0.0, phi01 = 0.0;
                Vector3d phi0R = Vector3d.Zero;
                Vector3d phi1R = Vector3d.Zero;

                for (int k = 1; k < segCount; k++)
                {
                    double u = Math.Max(0.0, Math.Min(m, uVec[k]));
                    int span = Math.Min(m - 1, Math.Max(0, (int)Math.Floor(u)));
                    FillBasisFunctions(deg + span, u, deg, tFull, basis0, leftBuf, rightBuf);

                    double b0 = (0 >= span && 0 <= span + deg) ? basis0[0 - span] : 0.0;
                    double b1 = (1 >= span && 1 <= span + deg) ? basis0[1 - span] : 0.0;
                    double ph0 = (2 >= span && 2 <= span + deg) ? basis0[2 - span] : 0.0;
                    double ph1 = (n - 3 >= span && n - 3 <= span + deg) ? basis0[(n - 3) - span] : 0.0;
                    double bn2 = (n - 2 >= span && n - 2 <= span + deg) ? basis0[(n - 2) - span] : 0.0;
                    double bn1 = (n - 1 >= span && n - 1 <= span + deg) ? basis0[(n - 1) - span] : 0.0;

                    double fx = b0 * c0Pt.X + b1 * c1Pt.X + ph0 * c2Base.X + ph1 * cn3Base.X + bn2 * cn2Pt.X + bn1 * cn1Pt.X;
                    double fy = b0 * c0Pt.Y + b1 * c1Pt.Y + ph0 * c2Base.Y + ph1 * cn3Base.Y + bn2 * cn2Pt.Y + bn1 * cn1Pt.Y;
                    double fz = b0 * c0Pt.Z + b1 * c1Pt.Z + ph0 * c2Base.Z + ph1 * cn3Base.Z + bn2 * cn2Pt.Z + bn1 * cn1Pt.Z;

                    Point3d qk = samples[k];
                    Vector3d rk = new Vector3d(qk.X - fx, qk.Y - fy, qk.Z - fz);

                    phi00 += ph0 * ph0;
                    phi11 += ph1 * ph1;
                    phi01 += ph0 * ph1;
                    phi0R += ph0 * rk;
                    phi1R += ph1 * rk;

                    if (p > 0)
                    {
                        for (int r1 = 0; r1 <= deg; r1++)
                        {
                            int idx1 = span + r1 - 3;
                            if (idx1 < 0 || idx1 >= p) continue;
                            double psi1 = basis0[r1];
                            rx[idx1] += psi1 * rk.X;
                            ry[idx1] += psi1 * rk.Y;
                            rz[idx1] += psi1 * rk.Z;
                            c0[idx1] += psi1 * ph0;
                            c1[idx1] += psi1 * ph1;

                            for (int r2 = 0; r2 <= deg; r2++)
                            {
                                int idx2 = span + r2 - 3;
                                if (idx2 < 0 || idx2 >= p) continue;
                                gram[idx1, idx2] += psi1 * basis0[r2];
                            }
                        }
                    }
                }

                double[] xbX = null, xbY = null, xbZ = null, w0 = null, w1 = null;
                double h00 = phi00;
                double h11 = phi11;
                double h01 = phi01 * v0DotV1;
                Vector3d adj0R = phi0R;
                Vector3d adj1R = phi1R;

                if (p > 0)
                {
                    AddRidgeRegularization(gram, p);
                    var chol = new double[p, p];
                    if (!TryCholeskyFactor(gram, p, chol))
                        return null;

                    xbX = SolveCholeskyVector(chol, rx, p);
                    xbY = SolveCholeskyVector(chol, ry, p);
                    xbZ = SolveCholeskyVector(chol, rz, p);
                    w0 = SolveCholeskyVector(chol, c0, p);
                    w1 = SolveCholeskyVector(chol, c1, p);

                    double c0w0 = 0.0, c1w1 = 0.0, c0w1 = 0.0;
                    Vector3d c0Xb = Vector3d.Zero;
                    Vector3d c1Xb = Vector3d.Zero;
                    for (int i = 0; i < p; i++)
                    {
                        c0w0 += c0[i] * w0[i];
                        c1w1 += c1[i] * w1[i];
                        c0w1 += c0[i] * w1[i];
                        c0Xb += new Vector3d(c0[i] * xbX[i], c0[i] * xbY[i], c0[i] * xbZ[i]);
                        c1Xb += new Vector3d(c1[i] * xbX[i], c1[i] * xbY[i], c1[i] * xbZ[i]);
                    }

                    h00 = phi00 - c0w0;
                    h11 = phi11 - c1w1;
                    h01 = (phi01 - c0w1) * v0DotV1;
                    adj0R = phi0R - c0Xb;
                    adj1R = phi1R - c1Xb;
                }

                double g0 = adj0R * v0;
                double g1 = adj1R * v1;
                SolveBounded2x2(
                    h00, h01, h11, g0, g1,
                    -1.5 * a0, 4.0 * a0, -1.5 * a1, 4.0 * a1, 0.0,
                    out double beta0, out double beta1);

                var cOut = new Point3d[n];
                cOut[0] = c0Pt;
                cOut[1] = c1Pt;
                cOut[2] = c2Base + (beta0 * v0);
                if (p > 0)
                {
                    for (int i = 0; i < p; i++)
                    {
                        Vector3d corr = (beta0 * w0[i]) * v0 + (beta1 * w1[i]) * v1;
                        cOut[3 + i] = new Point3d(xbX[i] - corr.X, xbY[i] - corr.Y, xbZ[i] - corr.Z);
                    }
                }
                cOut[n - 3] = cn3Base + (beta1 * v1);
                cOut[n - 2] = cn2Pt;
                cOut[n - 1] = cn1Pt;
                return cOut;
            }

            double aArc = arcLen / (m * deg);
            double minHandle = Math.Max(1e-4 * aArc, RhinoMath.ZeroTolerance);
            double maxHandle = 4.0 * aArc;
            double seedA0 = Math.Max(0.1 * aArc, Math.Min(maxHandle, a0LocalSeed > 0.0 ? a0LocalSeed : aArc));
            double seedA1 = Math.Max(0.1 * aArc, Math.Min(maxHandle, a1LocalSeed > 0.0 ? a1LocalSeed : aArc));

            var seeds = new List<(double A0, double A1, double[] InitU)>
            {
                (aArc, aArc, uChord),
                (seedA0, seedA1, uSpan ?? uChord)
            };
            if (uSpan != null)
                seeds.Add((aArc, aArc, uSpan));

            Point3d[] bestCvs = null;
            double bestDev = double.MaxValue;
            double bestA0 = aArc, bestA1 = aArc;
            var bestU = new double[segCount + 1];
            var workU = new double[segCount + 1];

            foreach (var seed in seeds)
            {
                Array.Copy(seed.InitU, workU, segCount + 1);
                Point3d[] candCvs = null;
                double candDev = double.MaxValue;

                for (int it = 0; it < 4; it++)
                {
                    candCvs = SolveLinearG2Dofs(seed.A0, seed.A1, workU);
                    if (candCvs == null) break;
                    ProjectSamplesOntoBSpline(
                        samples, segCount, candCvs, deg, m, isPeriodic: false, tFull,
                        workU, basis0, basis1, basis2, leftBuf, rightBuf, out candDev);
                }

                if (candCvs != null)
                {
                    candCvs = SolveLinearG2Dofs(seed.A0, seed.A1, workU);
                    if (candCvs != null)
                    {
                        ProjectSamplesOntoBSpline(
                            samples, segCount, candCvs, deg, m, isPeriodic: false, tFull,
                            null, basis0, basis1, basis2, leftBuf, rightBuf, out candDev);
                        if (candDev < bestDev)
                        {
                            bestDev = candDev;
                            bestCvs = candCvs;
                            bestA0 = seed.A0;
                            bestA1 = seed.A1;
                            Array.Copy(workU, bestU, segCount + 1);
                        }
                    }
                }
            }

            if (bestCvs == null)
                return null;

            // 2D 8-direction handle-speed refinement over (a0, a1)
            int[] dA0 = { 1, -1, 1, -1, 0, 0, 1, -1 };
            int[] dA1 = { 1, -1, 0, 0, 1, -1, -1, 1 };
            double stepA = 0.14 * Math.Max(bestA0, bestA1);

            for (int iter = 0; iter < 10; iter++)
            {
                bool improved = false;
                for (int d = 0; d < 8; d++)
                {
                    double na0 = bestA0 + dA0[d] * stepA;
                    double na1 = bestA1 + dA1[d] * stepA;
                    if (na0 <= minHandle || na1 <= minHandle || na0 > maxHandle * 1.5 || na1 > maxHandle * 1.5)
                        continue;

                    Array.Copy(bestU, workU, segCount + 1);
                    Point3d[] candCvs = SolveLinearG2Dofs(na0, na1, workU);
                    if (candCvs == null) continue;

                    ProjectSamplesOntoBSpline(
                        samples, segCount, candCvs, deg, m, isPeriodic: false, tFull,
                        workU, basis0, basis1, basis2, leftBuf, rightBuf, out double candDev);

                    if (candDev < bestDev - 1e-10)
                    {
                        Point3d[] polishedCvs = SolveLinearG2Dofs(na0, na1, workU);
                        if (polishedCvs != null)
                        {
                            ProjectSamplesOntoBSpline(
                                samples, segCount, polishedCvs, deg, m, isPeriodic: false, tFull,
                                null, basis0, basis1, basis2, leftBuf, rightBuf, out double polishedDev);
                            if (polishedDev <= candDev)
                            {
                                candCvs = polishedCvs;
                                candDev = polishedDev;
                            }
                        }

                        bestDev = candDev;
                        bestCvs = candCvs;
                        bestA0 = na0;
                        bestA1 = na1;
                        Array.Copy(workU, bestU, segCount + 1);
                        improved = true;
                        break;
                    }
                }

                if (!improved)
                {
                    stepA *= 0.5;
                    if (stepA < 1e-4 * aArc)
                        break;
                }
            }

            return CreateUniformNurbsFromControlPoints(bestCvs, deg, isPeriodic: false);
        }

        // =====================================================================
        // B-SPLINE EVALUATION, PROJECTION & CHOLESKY / SCHUR LINEAR ALGEBRA
        // =====================================================================

        private static NurbsCurve CreateUniformNurbsFromControlPoints(Point3d[] cvs, int deg, bool isPeriodic)
        {
            if (cvs == null || cvs.Length < deg + 1)
                return null;

            var nc = new NurbsCurve(3, false, deg + 1, cvs.Length);
            if (isPeriodic)
                nc.Knots.CreatePeriodicKnots(1.0);
            else
                nc.Knots.CreateUniformKnots(1.0);

            for (int i = 0; i < cvs.Length; i++)
                nc.Points.SetPoint(i, cvs[i]);

            if (!nc.IsValid)
            {
                nc.Dispose();
                return null;
            }
            return nc;
        }

        private static double[] BuildFullUniformKnots(int m, int deg, bool isPeriodic)
        {
            var t = new double[m + 2 * deg + 1];
            if (isPeriodic)
            {
                for (int k = 0; k < t.Length; k++)
                    t[k] = k - deg;
            }
            else
            {
                for (int k = 0; k <= deg; k++)
                    t[k] = 0.0;
                for (int k = 1; k < m; k++)
                    t[deg + k] = k;
                for (int k = m + deg; k < t.Length; k++)
                    t[k] = m;
            }
            return t;
        }

        private static double[] BuildSpanMappedSeed(double[] tSamples, double[] inSpanVec, int targetSpans)
        {
            if (tSamples == null || inSpanVec == null || inSpanVec.Length < 3)
                return null;

            int inSpans = inSpanVec.Length - 1;
            var uOut = new double[tSamples.Length];
            int sCursor = 0;

            for (int i = 0; i < tSamples.Length; i++)
            {
                double t = tSamples[i];
                while (sCursor < inSpans - 1 && t > inSpanVec[sCursor + 1])
                    sCursor++;

                double a = inSpanVec[sCursor];
                double b = inSpanVec[sCursor + 1];
                double local = (b > a + RhinoMath.ZeroTolerance) ? Math.Max(0.0, Math.Min(1.0, (t - a) / (b - a))) : 0.0;
                uOut[i] = targetSpans * ((sCursor + local) / inSpans);
            }

            uOut[0] = 0.0;
            uOut[tSamples.Length - 1] = targetSpans;
            return uOut;
        }

        private static void FillBasisFunctions(
            int mu,
            double u,
            int deg,
            double[] tFull,
            double[] nOut,
            double[] left,
            double[] right)
        {
            nOut[0] = 1.0;
            for (int j = 1; j <= deg; j++)
            {
                left[j] = u - tFull[mu + 1 - j];
                right[j] = tFull[mu + j] - u;
                double saved = 0.0;

                for (int r = 0; r < j; r++)
                {
                    double denom = right[r + 1] + left[j - r];
                    double temp = denom > 0.0 ? nOut[r] / denom : 0.0;
                    nOut[r] = saved + right[r + 1] * temp;
                    saved = left[j - r] * temp;
                }
                nOut[j] = saved;
            }
        }

        private static Point3d EvalBSplinePoint(
            Point3d[] cvs,
            int deg,
            int m,
            bool isPeriodic,
            double[] tFull,
            double u,
            double[] basis0,
            double[] left,
            double[] right)
        {
            double uEval = isPeriodic ? WrapPeriod(u, m) : Math.Max(0.0, Math.Min(m, u));
            int s = Math.Min(m - 1, Math.Max(0, (int)Math.Floor(uEval)));
            FillBasisFunctions(deg + s, uEval, deg, tFull, basis0, left, right);

            double x = 0.0, y = 0.0, z = 0.0;
            for (int r = 0; r <= deg; r++)
            {
                double b = basis0[r];
                Point3d pt = cvs[s + r];
                x += b * pt.X;
                y += b * pt.Y;
                z += b * pt.Z;
            }
            return new Point3d(x, y, z);
        }

        private static void ProjectSamplesOntoBSpline(
            Point3d[] samples,
            int segCount,
            Point3d[] cvs,
            int deg,
            int m,
            bool isPeriodic,
            double[] tFull,
            double[] uInOut,
            double[] basis0,
            double[] basis1,
            double[] basis2,
            double[] left,
            double[] right,
            out double bidirectionalSampleDev)
        {
            int n = m + deg;
            var q1 = new Vector3d[n - 1];
            for (int i = 0; i < n - 1; i++)
            {
                double den = tFull[i + deg + 1] - tFull[i + 1];
                q1[i] = den > 0.0 ? (deg / den) * (cvs[i + 1] - cvs[i]) : Vector3d.Zero;
            }

            Vector3d[] r2 = null;
            if (deg >= 2)
            {
                r2 = new Vector3d[n - 2];
                for (int i = 0; i < n - 2; i++)
                {
                    double den = tFull[i + deg + 1] - tFull[i + 2];
                    r2[i] = den > 0.0 ? ((deg - 1) / den) * (q1[i + 1] - q1[i]) : Vector3d.Zero;
                }
            }

            int gridCount = isPeriodic ? (m * CoarseGridPerSpan) : (m * CoarseGridPerSpan + 1);
            var gridPts = new Point3d[gridCount];
            for (int g = 0; g < gridCount; g++)
            {
                double ug = g / (double)CoarseGridPerSpan;
                gridPts[g] = EvalBSplinePoint(cvs, deg, m, isPeriodic, tFull, ug, basis0, left, right);
            }

            double winSpans = Math.Max(1.5, 0.35 * m);
            int winGrid = Math.Min(gridCount / 2, (int)Math.Ceiling(winSpans * CoarseGridPerSpan));

            int kStart = isPeriodic ? 0 : 1;
            int kEnd = segCount;
            double fwdMaxSq = 0.0;

            for (int k = kStart; k < kEnd; k++)
            {
                Point3d q = samples[k];
                int bestG = 0;
                double bestSq = double.MaxValue;

                if (uInOut != null)
                {
                    double uHint = uInOut[k];
                    int centerG = (int)Math.Round(uHint * CoarseGridPerSpan);
                    if (isPeriodic)
                    {
                        for (int off = -winGrid; off <= winGrid; off++)
                        {
                            int gi = ((centerG + off) % gridCount + gridCount) % gridCount;
                            double d2 = (gridPts[gi] - q).SquareLength;
                            if (d2 < bestSq)
                            {
                                bestSq = d2;
                                bestG = gi;
                            }
                        }
                    }
                    else
                    {
                        int gMin = Math.Max(0, centerG - winGrid);
                        int gMax = Math.Min(gridCount - 1, centerG + winGrid);
                        for (int gi = gMin; gi <= gMax; gi++)
                        {
                            double d2 = (gridPts[gi] - q).SquareLength;
                            if (d2 < bestSq)
                            {
                                bestSq = d2;
                                bestG = gi;
                            }
                        }
                    }
                }
                else
                {
                    for (int gi = 0; gi < gridCount; gi++)
                    {
                        double d2 = (gridPts[gi] - q).SquareLength;
                        if (d2 < bestSq)
                        {
                            bestSq = d2;
                            bestG = gi;
                        }
                    }
                }

                double uCur = bestG / (double)CoarseGridPerSpan;

                for (int step = 0; step < 3; step++)
                {
                    double uEval = isPeriodic ? WrapPeriod(uCur, m) : Math.Max(0.0, Math.Min(m, uCur));
                    int s = Math.Min(m - 1, Math.Max(0, (int)Math.Floor(uEval)));
                    int mu = deg + s;

                    FillBasisFunctions(mu, uEval, deg, tFull, basis0, left, right);
                    Point3d bu = Point3d.Origin;
                    for (int r = 0; r <= deg; r++)
                        bu += basis0[r] * cvs[s + r];

                    Vector3d diff = bu - q;
                    double curSq = diff.SquareLength;
                    if (curSq < bestSq) bestSq = curSq;

                    FillBasisFunctions(mu, uEval, deg - 1, tFull, basis1, left, right);
                    Vector3d d1 = Vector3d.Zero;
                    for (int r = 0; r <= deg - 1; r++)
                        d1 += basis1[r] * q1[s + r];

                    Vector3d d2 = Vector3d.Zero;
                    if (deg >= 2)
                    {
                        FillBasisFunctions(mu, uEval, deg - 2, tFull, basis2, left, right);
                        for (int r = 0; r <= deg - 2; r++)
                            d2 += basis2[r] * r2[s + r];
                    }

                    double f1 = diff * d1;
                    double f2 = (d1 * d1) + (diff * d2);
                    if (f2 <= 1e-16)
                        break;

                    double rawStep = -(f1 / f2);
                    if (Math.Abs(rawStep) > 0.75)
                        rawStep = Math.Sign(rawStep) * 0.75;

                    double uNext = isPeriodic
                        ? WrapPeriod(uEval + rawStep, m)
                        : Math.Max(0.0, Math.Min(m, uEval + rawStep));

                    if (Math.Abs(rawStep) <= 1e-9)
                    {
                        uCur = uNext;
                        break;
                    }

                    Point3d bNext = EvalBSplinePoint(cvs, deg, m, isPeriodic, tFull, uNext, basis0, left, right);
                    double nextSq = (bNext - q).SquareLength;
                    if (nextSq <= curSq)
                    {
                        uCur = uNext;
                        if (nextSq < bestSq) bestSq = nextSq;
                    }
                    else
                    {
                        double uHalf = isPeriodic
                            ? WrapPeriod(uEval + 0.5 * rawStep, m)
                            : Math.Max(0.0, Math.Min(m, uEval + 0.5 * rawStep));
                        Point3d bHalf = EvalBSplinePoint(cvs, deg, m, isPeriodic, tFull, uHalf, basis0, left, right);
                        double halfSq = (bHalf - q).SquareLength;
                        if (halfSq < bestSq)
                        {
                            uCur = uHalf;
                            bestSq = halfSq;
                        }
                        break;
                    }
                }

                if (uInOut != null)
                    uInOut[k] = uCur;
                if (bestSq > fwdMaxSq)
                    fwdMaxSq = bestSq;
            }

            if (uInOut != null && !isPeriodic)
            {
                uInOut[0] = 0.0;
                uInOut[segCount] = m;
                for (int k = 1; k < segCount; k++)
                {
                    if (uInOut[k] < uInOut[k - 1])
                        uInOut[k] = uInOut[k - 1];
                }
            }

            // Fast reverse-Hausdorff check from coarse B-spline points onto sample polyline
            double revMaxSq = 0.0;
            int revStride = Math.Max(1, gridCount / 64);
            for (int g = 0; g < gridCount; g += revStride)
            {
                Point3d gp = gridPts[g];
                double minSegSq = double.MaxValue;
                for (int s = 0; s < segCount; s++)
                {
                    Vector3d segV = samples[s + 1] - samples[s];
                    double l2 = segV.SquareLength;
                    Vector3d diff = gp - samples[s];
                    double proj = l2 > 1e-24 ? Math.Max(0.0, Math.Min(1.0, (diff * segV) / l2)) : 0.0;
                    double dSq = (diff - proj * segV).SquareLength;
                    if (dSq < minSegSq) minSegSq = dSq;
                }
                if (minSegSq > revMaxSq) revMaxSq = minSegSq;
            }

            bidirectionalSampleDev = Math.Sqrt(Math.Max(fwdMaxSq, revMaxSq));
        }

        private static double WrapPeriod(double u, int period)
        {
            double w = u % period;
            if (w < 0.0) w += period;
            if (w >= period) w = 0.0;
            return w;
        }

        private static void AddRidgeRegularization(double[,] gram, int n)
        {
            double trace = 0.0;
            for (int i = 0; i < n; i++)
                trace += gram[i, i];

            double reg = 1e-12 * (trace / Math.Max(1, n)) + 1e-18;
            for (int i = 0; i < n; i++)
                gram[i, i] += reg;
        }

        private static bool TryCholeskyFactor(double[,] a, int n, double[,] lOut)
        {
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j <= i; j++)
                {
                    double sum = a[i, j];
                    for (int k = 0; k < j; k++)
                        sum -= lOut[i, k] * lOut[j, k];

                    if (i == j)
                    {
                        if (sum <= 1e-30 || double.IsNaN(sum))
                            return false;
                        lOut[i, i] = Math.Sqrt(sum);
                    }
                    else
                    {
                        lOut[i, j] = sum / lOut[j, j];
                    }
                }
            }
            return true;
        }

        private static double[] SolveCholeskyVector(double[,] l, double[] b, int n)
        {
            var y = new double[n];
            for (int i = 0; i < n; i++)
            {
                double sum = b[i];
                for (int k = 0; k < i; k++)
                    sum -= l[i, k] * y[k];
                y[i] = sum / l[i, i];
            }

            var x = new double[n];
            for (int i = n - 1; i >= 0; i--)
            {
                double sum = y[i];
                for (int k = i + 1; k < n; k++)
                    sum -= l[k, i] * x[k];
                x[i] = sum / l[i, i];
            }
            return x;
        }

        private static void SolveBounded2x2(
            double h00, double h01, double h11,
            double g0, double g1,
            double min0, double max0,
            double min1, double max1,
            double fallbackVal,
            out double x0, out double x1)
        {
            double det = h00 * h11 - h01 * h01;
            if (h00 > 1e-20 && h11 > 1e-20 && det > 1e-20 * h00 * h11)
            {
                x0 = (g0 * h11 - g1 * h01) / det;
                x1 = (h00 * g1 - h01 * g0) / det;
            }
            else
            {
                x0 = h00 > 1e-20 ? (g0 / h00) : fallbackVal;
                x1 = h11 > 1e-20 ? (g1 / h11) : fallbackVal;
            }

            bool c0Low = x0 < min0, c0High = x0 > max0;
            bool c1Low = x1 < min1, c1High = x1 > max1;

            if ((c0Low || c0High) && !(c1Low || c1High))
            {
                x0 = c0Low ? min0 : max0;
                if (h11 > 1e-20)
                    x1 = (g1 - h01 * x0) / h11;
                x1 = Math.Max(min1, Math.Min(max1, x1));
            }
            else if ((c1Low || c1High) && !(c0Low || c0High))
            {
                x1 = c1Low ? min1 : max1;
                if (h00 > 1e-20)
                    x0 = (g0 - h01 * x1) / h00;
                x0 = Math.Max(min0, Math.Min(max0, x0));
            }
            else
            {
                x0 = Math.Max(min0, Math.Min(max0, x0));
                x1 = Math.Max(min1, Math.Min(max1, x1));
            }
        }

        // =====================================================================
        // END-CONTINUITY MATCHING & VALIDATION
        // =====================================================================

        private static bool ValidateTopologyAndEnds(
            NurbsCurve cand,
            NurbsCurve refCrv,
            bool refIsPeriodic,
            bool refIsClosed,
            bool checkTangents,
            bool checkCurvature,
            double posTol,
            double angTolRad,
            double curvRelTol)
        {
            if (refIsPeriodic)
                return cand.IsPeriodic && cand.IsClosed;

            if (refIsClosed)
            {
                if (!cand.IsClosed)
                    return false;

                // If Rebuild returned a periodic curve for a closed non-periodic input (e.g. a rational circle),
                // accept it only if refCrv's own seam already satisfies the requested end continuity.
                if (cand.IsPeriodic)
                {
                    if (checkTangents &&
                        Vector3d.VectorAngle(refCrv.TangentAtEnd, refCrv.TangentAtStart) > angTolRad)
                        return false;

                    if (checkCurvature && refCrv.Degree >= 2 &&
                        !CurvatureMatches(refCrv.CurvatureAt(refCrv.Domain.Max), refCrv.CurvatureAt(refCrv.Domain.Min), curvRelTol))
                        return false;

                    return true;
                }
            }
            else if (cand.IsPeriodic)
            {
                return false;
            }

            if (refCrv.PointAtStart.DistanceTo(cand.PointAtStart) > posTol ||
                refCrv.PointAtEnd.DistanceTo(cand.PointAtEnd) > posTol)
                return false;

            return VerifyEndContinuity(
                cand, refCrv,
                checkTangents, checkCurvature && refCrv.Degree >= 2,
                angTolRad, curvRelTol);
        }

        private static bool MatchEndConditions(NurbsCurve toMod, NurbsCurve refCrv, NurbsCurve.NurbsCurveEndConditionType type)
        {
            Vector3d startCurvature = type == NurbsCurve.NurbsCurveEndConditionType.Curvature
                ? refCrv.CurvatureAt(refCrv.Domain.Min)
                : Vector3d.Zero;
            Vector3d endCurvature = type == NurbsCurve.NurbsCurveEndConditionType.Curvature
                ? refCrv.CurvatureAt(refCrv.Domain.Max)
                : Vector3d.Zero;

            bool startSuccess = toMod.SetEndCondition(
                false, type, toMod.PointAtStart, refCrv.TangentAtStart, startCurvature);
            bool endSuccess = toMod.SetEndCondition(
                true, type, toMod.PointAtEnd, refCrv.TangentAtEnd, endCurvature);

            return startSuccess && endSuccess;
        }

        private static bool VerifyEndContinuity(
            NurbsCurve cand, NurbsCurve refCrv,
            bool checkTangents, bool checkCurvature,
            double angTolRad, double curvRelTol)
        {
            if (checkTangents)
            {
                if (Vector3d.VectorAngle(refCrv.TangentAtStart, cand.TangentAtStart) > angTolRad ||
                    Vector3d.VectorAngle(refCrv.TangentAtEnd, cand.TangentAtEnd) > angTolRad)
                    return false;
            }

            if (checkCurvature)
            {
                if (!CurvatureMatches(refCrv.CurvatureAt(refCrv.Domain.Min), cand.CurvatureAt(cand.Domain.Min), curvRelTol) ||
                    !CurvatureMatches(refCrv.CurvatureAt(refCrv.Domain.Max), cand.CurvatureAt(cand.Domain.Max), curvRelTol))
                    return false;
            }

            return true;
        }

        private static bool CurvatureMatches(Vector3d kIn, Vector3d kOut, double relTol)
        {
            double maxLen = Math.Max(kIn.Length, kOut.Length);
            if (maxLen <= 1e-6)
                return (kIn - kOut).Length <= 1e-6;

            return (kIn - kOut).Length / maxLen <= relTol;
        }
    }
}
