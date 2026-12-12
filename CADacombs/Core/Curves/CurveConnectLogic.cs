using System;
using System.Collections.Generic;
using System.Linq;
using Rhino;
using Rhino.Geometry;
using Rhino.Geometry.Intersect;

namespace CADacombs.Core.Curves
{
    public sealed class CurveChainGroup : IDisposable
    {
        public List<int> SourceIndices { get; } = new List<int>();
        public List<Curve> Segments { get; } = new List<Curve>();
        public bool IsClosedLoop { get; set; }
        public bool WasJoinedFromMultiple { get; set; }
        public bool AnyGapConnected { get; set; }

        public void Dispose()
        {
            for (int i = 0; i < Segments.Count; i++)
                Segments[i]?.Dispose();
            Segments.Clear();
        }
    }

    /// <summary>
    /// Primitive-preserving curve end connection (ported and upgraded from spb_ConnectCrv),
    /// single-polycurve self-end connection, multi-curve minimum-gap chaining,
    /// micro-segment absorption, and strict 3D planarity locking.
    /// </summary>
    public static class CurveConnectLogic
    {
        /// <summary>
        /// Determines whether the End (T1) of crv is closer along arc length to pickPt than the Start (T0).
        /// Returns true if T1 (End) is closer, false if T0 (Start) is closer.
        /// </summary>
        public static bool IsEndCloserToPick(Curve crv, Point3d pickPt)
        {
            if (crv == null || !pickPt.IsValid)
                return true;

            if (!crv.ClosestPoint(pickPt, out double t))
                return pickPt.DistanceTo(crv.PointAtEnd) <= pickPt.DistanceTo(crv.PointAtStart);

            double[] midParams = crv.DivideByCount(2, false);
            double tMid = (midParams != null && midParams.Length > 0) ? midParams[0] : crv.Domain.Mid;
            return t >= tMid;
        }

        /// <summary>
        /// Returns the minimum Euclidean distance across all four endpoint pairs between crvA and crvB.
        /// </summary>
        public static double GetMinEndpointDistance(Curve crvA, Curve crvB)
        {
            if (crvA == null || crvB == null)
                return double.MaxValue;

            Point3d a0 = crvA.PointAtStart;
            Point3d a1 = crvA.PointAtEnd;
            Point3d b0 = crvB.PointAtStart;
            Point3d b1 = crvB.PointAtEnd;

            double d00 = a0.DistanceTo(b0);
            double d01 = a0.DistanceTo(b1);
            double d10 = a1.DistanceTo(b0);
            double d11 = a1.DistanceTo(b1);

            return Math.Min(Math.Min(d00, d01), Math.Min(d10, d11));
        }

        /// <summary>
        /// Returns true when an open compound curve (PolyCurve with >= 2 segments, or PolylineCurve
        /// with >= 3 segments) can attempt connecting its own Start (T0) and End (T1) ends.
        /// </summary>
        public static bool CanConnectOwnEnds(Curve crv)
        {
            if (crv == null || crv.IsClosed)
                return false;

            if (crv is PolylineCurve plc)
                return plc.PointCount >= 4;

            if (crv is PolyCurve pc)
            {
                List<Curve> leaves = CurveConvertUtils.CollectUnnestedSegments(pc);
                try
                {
                    int atomicCount = 0;
                    for (int i = 0; i < leaves.Count; i++)
                    {
                        if (leaves[i] is PolylineCurve subPlc && subPlc.PointCount >= 3)
                            atomicCount += subPlc.PointCount - 1;
                        else
                            atomicCount += 1;
                    }
                    return atomicCount >= 2;
                }
                finally
                {
                    CurveConvertUtils.DisposeAll(leaves);
                }
            }

            return false;
        }

        /// <summary>
        /// Returns the segment index containing the closest point to pickPt on a PolyCurve or PolylineCurve,
        /// or -1 if crv is not a compound curve.
        /// </summary>
        public static int GetCompoundSegmentIndexNearPick(Curve crv, Point3d pickPt)
        {
            if (crv == null || !pickPt.IsValid || !crv.ClosestPoint(pickPt, out double t))
                return -1;

            if (crv is PolyCurve pc)
                return pc.SegmentIndex(t);

            if (crv is PolylineCurve plc && plc.PointCount >= 2)
            {
                int seg = (int)Math.Floor(t);
                return Math.Max(0, Math.Min(plc.PointCount - 2, seg));
            }

            return -1;
        }

        // INVARIANT: Keep TryConnectOwnEnds as a single unambiguous overload so reflection callers
        // (such as T34_ConnectCrv_PickTrimSelfCloseAndJoinTol using GetMethod("TryConnectOwnEnds"))
        // never hit AmbiguousMatchException. Put new parameter variants on TryConnectOwnEndsWithFallback.
        /// <summary>
        /// Backward-compatible entry point: connects the two open ends (Start and End) of a single open
        /// PolyCurve or PolylineCurve without converting segment types (with closest-point fallback enabled).
        /// </summary>
        public static bool TryConnectOwnEnds(
            Curve crv,
            double tolerance,
            double maxExcursionLimit,
            Point3d? pickPt1,
            Point3d? pickPt2,
            bool closeIfWithinJoinTol,
            double joinTol,
            out Curve outCurve,
            out double initGap,
            out double residualGap,
            out bool wasClosed,
            out string logMessage,
            bool debug = false)
        {
            return TryConnectOwnEndsWithFallback(
                crv, tolerance, maxExcursionLimit, pickPt1, pickPt2,
                closeIfWithinJoinTol, joinTol,
                allowClosestPointFallback: true,
                out outCurve, out initGap, out residualGap, out wasClosed, out logMessage, debug);
        }

        /// <summary>
        /// Connects the two open ends (Start and End) of a single open PolyCurve or PolylineCurve
        /// without converting segment types. When closeIfWithinJoinTol is true and the connected ends
        /// meet within joinTol, ensures the resulting PolyCurve / PolylineCurve is closed.
        /// When allowClosestPointFallback is false, fails without modifying the curve if the ends do not intersect.
        /// </summary>
        public static bool TryConnectOwnEndsWithFallback(
            Curve crv,
            double tolerance,
            double maxExcursionLimit,
            Point3d? pickPt1,
            Point3d? pickPt2,
            bool closeIfWithinJoinTol,
            double joinTol,
            bool allowClosestPointFallback,
            out Curve outCurve,
            out double initGap,
            out double residualGap,
            out bool wasClosed,
            out string logMessage,
            bool debug = false)
        {
            outCurve = null;
            initGap = 0.0;
            residualGap = double.MaxValue;
            wasClosed = false;
            logMessage = string.Empty;

            if (crv == null || crv.IsClosed)
            {
                logMessage = "An open polycurve is required.";
                return false;
            }

            double docAbsTol = CurveConvertUtils.GetDocAbsTol(RhinoDoc.ActiveDoc);
            double effTol = tolerance > 0.0 ? tolerance : Math.Max(0.1 * docAbsTol, 1e-6);
            double effJoinTol = Math.Max(joinTol, RhinoMath.ZeroTolerance);

            initGap = crv.PointAtStart.DistanceTo(crv.PointAtEnd);

            // Handle open polycurves whose ends already meet within connect tolerance
            if (initGap <= effTol)
            {
                residualGap = initGap;
                if (closeIfWithinJoinTol && initGap <= effJoinTol)
                {
                    Curve dup = crv.DuplicateCurve();
                    if (dup != null && TryCloseCurveWithinTolerance(ref dup, effJoinTol))
                    {
                        outCurve = dup;
                        residualGap = dup.PointAtStart.DistanceTo(dup.PointAtEnd);
                        wasClosed = dup.IsClosed;
                        return true;
                    }
                    dup?.Dispose();
                    logMessage = "Distance between ends is already 0, but the polycurve could not be closed.";
                    return false;
                }

                logMessage = "Distance between ends is already 0.";
                return false;
            }

            bool origIsTopPolyline = crv is PolylineCurve;
            bool lockPlanar = PlanarityLockUtils.TryGetStrictPlane(crv, out Plane strictPlane);

            var segs = new List<Curve>();
            var segGroupIds = new List<int>();

            try
            {
                if (!ExtractOwnEndWorkingSegments(crv, segs, segGroupIds) || segs.Count < 2)
                {
                    logMessage = "Polycurve must contain at least 2 segments to connect its own ends.";
                    return false;
                }

                // Assign pick points to Start (segs[0]) and End (segs[last]) by parameter order along crv
                Point3d? pickStart = null;
                Point3d? pickEnd = null;
                if (pickPt1.HasValue && pickPt1.Value.IsValid && pickPt2.HasValue && pickPt2.Value.IsValid &&
                    crv.ClosestPoint(pickPt1.Value, out double t1) && crv.ClosestPoint(pickPt2.Value, out double t2))
                {
                    if (t1 <= t2)
                    {
                        pickStart = pickPt1;
                        pickEnd = pickPt2;
                    }
                    else
                    {
                        pickStart = pickPt2;
                        pickEnd = pickPt1;
                    }
                }

                int lastIdx = segs.Count - 1;
                Curve firstSeg = segs[0];
                Curve lastSeg = segs[lastIdx];

                // For a 2-segment PolyCurve, exclude the existing shared interior joint so we never collapse to it
                Point3d? excludeSharedJoint = segs.Count == 2
                    ? (Point3d?)firstSeg.PointAtEnd
                    : null;

                // Connect firstSeg (working end = Start/T0, fixed interior joint = End/T1)
                // with lastSeg (working end = End/T1, fixed interior joint = Start/T0).
                // Keep trimByPick = false so interior polycurve joints can never detach!
                bool ok = TryConnectCurveEndsCore(
                    firstSeg, modT1A: false,
                    lastSeg, modT1B: true,
                    tolerance: effTol,
                    maxExcursionLimit: maxExcursionLimit,
                    pickPtA: pickStart,
                    pickPtB: pickEnd,
                    trimByPick: false,
                    excludePoint: excludeSharedJoint,
                    allowClosestPointFallback: allowClosestPointFallback,
                    out Curve newFirst,
                    out Curve newLast,
                    out _,
                    out string connLog,
                    debug: debug);

                logMessage = connLog;
                if (!ok || newFirst == null || newLast == null)
                {
                    if (!allowClosestPointFallback &&
                        string.Equals(logMessage, "Curves do not intersect.", StringComparison.Ordinal))
                    {
                        logMessage = "Polycurve ends do not intersect.";
                    }
                    newFirst?.Dispose();
                    newLast?.Dispose();
                    return false;
                }

                if (!(newFirst is LineCurve)) segGroupIds[0] = -1;
                if (!(newLast is LineCurve)) segGroupIds[lastIdx] = -1;

                segs[0].Dispose();
                segs[lastIdx].Dispose();
                segs[0] = newFirst;
                segs[lastIdx] = newLast;

                residualGap = segs[0].PointAtStart.DistanceTo(segs[lastIdx].PointAtEnd);
                bool shouldClose = closeIfWithinJoinTol && residualGap <= effJoinTol;

                Curve assembled = ReassembleOwnEndCurve(segs, segGroupIds, origIsTopPolyline, shouldClose, effJoinTol, docAbsTol);
                if (assembled == null || !assembled.IsValid)
                {
                    assembled?.Dispose();
                    logMessage = "Failed to reassemble connected polycurve.";
                    return false;
                }

                if (lockPlanar)
                {
                    assembled = PlanarityLockUtils.EnforceStrictPlanarity(assembled, strictPlane);
                    if (shouldClose && !assembled.IsClosed)
                        TryCloseCurveWithinTolerance(ref assembled, effJoinTol);
                }

                outCurve = assembled;
                residualGap = assembled.PointAtStart.DistanceTo(assembled.PointAtEnd);
                wasClosed = assembled.IsClosed;
                return true;
            }
            finally
            {
                CurveConvertUtils.DisposeAll(segs);
            }
        }

        private static bool ExtractOwnEndWorkingSegments(Curve crv, List<Curve> segs, List<int> groupIds)
        {
            int nextGroup = 0;

            if (crv is PolylineCurve topPlc)
            {
                if (topPlc.PointCount < 4)
                    return false;
                int grp = nextGroup++;
                for (int k = 0; k < topPlc.PointCount - 1; k++)
                {
                    Point3d p0 = topPlc.Point(k);
                    Point3d p1 = topPlc.Point(k + 1);
                    if (p0.DistanceTo(p1) <= RhinoMath.ZeroTolerance) continue;
                    segs.Add(new LineCurve(p0, p1));
                    groupIds.Add(grp);
                }
                return segs.Count >= 2;
            }

            if (crv is PolyCurve pc)
            {
                List<Curve> leaves = CurveConvertUtils.CollectUnnestedSegments(pc);
                try
                {
                    for (int i = 0; i < leaves.Count; i++)
                    {
                        Curve leaf = leaves[i];
                        if (leaf is PolylineCurve subPlc && subPlc.PointCount >= 3)
                        {
                            int grp = nextGroup++;
                            for (int k = 0; k < subPlc.PointCount - 1; k++)
                            {
                                Point3d p0 = subPlc.Point(k);
                                Point3d p1 = subPlc.Point(k + 1);
                                if (p0.DistanceTo(p1) <= RhinoMath.ZeroTolerance) continue;
                                segs.Add(new LineCurve(p0, p1));
                                groupIds.Add(grp);
                            }
                        }
                        else if (leaf != null && leaf.IsValid)
                        {
                            segs.Add(leaf.DuplicateCurve());
                            groupIds.Add(-1);
                        }
                    }
                    return segs.Count >= 2;
                }
                finally
                {
                    CurveConvertUtils.DisposeAll(leaves);
                }
            }

            return false;
        }

        private static Curve ReassembleOwnEndCurve(
            List<Curve> segs,
            List<int> groupIds,
            bool origIsTopPolyline,
            bool shouldClose,
            double effJoinTol,
            double docAbsTol)
        {
            if (segs == null || segs.Count == 0)
                return null;

            // Preserve top-level PolylineCurve when all segments remained LineCurves
            if (origIsTopPolyline && segs.All(s => s is LineCurve))
            {
                var pts = new Point3d[segs.Count + 1];
                pts[0] = segs[0].PointAtStart;
                for (int i = 0; i < segs.Count; i++)
                    pts[i + 1] = segs[i].PointAtEnd;

                if (shouldClose && pts[0].DistanceTo(pts[pts.Length - 1]) <= effJoinTol)
                {
                    Point3d seam = 0.5 * (pts[0] + pts[pts.Length - 1]);
                    pts[0] = seam;
                    pts[pts.Length - 1] = seam;
                }

                var plOut = new PolylineCurve(pts);
                if (plOut.IsValid)
                    return plOut;
                plOut.Dispose();
                return null;
            }

            // If closing a tiny non-zero gap within effJoinTol, snap both outer endpoints to their midpoint
            if (shouldClose)
            {
                Point3d pStart = segs[0].PointAtStart;
                Point3d pEnd = segs[segs.Count - 1].PointAtEnd;
                double gap = pStart.DistanceTo(pEnd);
                if (gap > RhinoMath.ZeroTolerance && gap <= effJoinTol)
                {
                    Point3d mid = 0.5 * (pStart + pEnd);
                    segs[0].SetStartPoint(mid);
                    segs[segs.Count - 1].SetEndPoint(mid);
                }
            }

            var finalSegs = new List<Curve>(segs.Count);
            try
            {
                int i = 0;
                while (i < segs.Count)
                {
                    int grp = groupIds[i];
                    if (grp >= 0 && segs[i] is LineCurve firstLc)
                    {
                        var pts = new List<Point3d> { firstLc.PointAtStart, firstLc.PointAtEnd };
                        int j = i + 1;
                        while (j < segs.Count &&
                               groupIds[j] == grp &&
                               segs[j] is LineCurve nextLc &&
                               pts[pts.Count - 1].DistanceTo(nextLc.PointAtStart) <= Math.Max(docAbsTol * 2.0, 1e-5))
                        {
                            pts.Add(nextLc.PointAtEnd);
                            j++;
                        }

                        finalSegs.Add(pts.Count == 2
                            ? (Curve)new LineCurve(pts[0], pts[1])
                            : new PolylineCurve(pts));
                        i = j;
                    }
                    else
                    {
                        finalSegs.Add(segs[i].DuplicateCurve());
                        i++;
                    }
                }

                PolyCurve outPc = CurveConvertUtils.BuildFlatPolyCurve(finalSegs, ensureClosed: shouldClose, closeTolerance: effJoinTol);
                if (outPc == null)
                    return null;

                Curve result = outPc;
                if (shouldClose && !result.IsClosed)
                    TryCloseCurveWithinTolerance(ref result, effJoinTol);

                return result;
            }
            finally
            {
                CurveConvertUtils.DisposeAll(finalSegs);
            }
        }

        private static bool TryCloseCurveWithinTolerance(ref Curve crv, double joinTol)
        {
            if (crv == null) return false;
            if (crv.IsClosed) return true;

            double gap = crv.PointAtStart.DistanceTo(crv.PointAtEnd);
            if (gap > joinTol) return false;

            if (crv is PolylineCurve plc && plc.PointCount >= 3)
            {
                var pts = new Point3d[plc.PointCount];
                for (int i = 0; i < pts.Length; i++) pts[i] = plc.Point(i);
                Point3d mid = 0.5 * (pts[0] + pts[pts.Length - 1]);
                pts[0] = mid;
                pts[pts.Length - 1] = mid;
                var closedPl = new PolylineCurve(pts);
                if (closedPl.IsValid && closedPl.IsClosed)
                {
                    crv.Dispose();
                    crv = closedPl;
                    return true;
                }
                closedPl.Dispose();
            }

            if (crv.MakeClosed(Math.Max(joinTol, RhinoMath.ZeroTolerance)) && crv.IsClosed)
                return true;

            Point3d seamMid = 0.5 * (crv.PointAtStart + crv.PointAtEnd);
            crv.SetStartPoint(seamMid);
            crv.SetEndPoint(seamMid);
            return crv.IsClosed;
        }

        /// <summary>
        /// Backward-compatible headless overload: extends and/or trims crvA (at modT1A) and crvB (at modT1B)
        /// to their intersection or 3D closest approach without converting curve types.
        /// </summary>
        public static bool TryConnectCurveEnds(
            Curve crvA,
            bool modT1A,
            Curve crvB,
            bool modT1B,
            double tolerance,
            double maxExcursionLimit,
            out Curve outA,
            out Curve outB,
            out double residualGap)
        {
            return TryConnectCurveEndsCore(
                crvA, modT1A, crvB, modT1B,
                tolerance, maxExcursionLimit,
                pickPtA: null, pickPtB: null,
                trimByPick: false,
                excludePoint: null,
                allowClosestPointFallback: true,
                out outA, out outB, out residualGap, out _, debug: false);
        }

        /// <summary>
        /// Backward-compatible overload: extends and/or trims crvA (at modT1A) and crvB (at modT1B)
        /// to their intersection or 3D closest approach without converting curve types (closest-point fallback enabled).
        /// </summary>
        public static bool TryConnectCurveEnds(
            Curve crvA,
            bool modT1A,
            Curve crvB,
            bool modT1B,
            double tolerance,
            double maxExcursionLimit,
            Point3d? pickPtA,
            Point3d? pickPtB,
            out Curve outA,
            out Curve outB,
            out double residualGap,
            out string logMessage,
            bool debug = false)
        {
            return TryConnectCurveEndsCore(
                crvA, modT1A, crvB, modT1B,
                tolerance, maxExcursionLimit,
                pickPtA, pickPtB,
                trimByPick: true,
                excludePoint: null,
                allowClosestPointFallback: true,
                out outA, out outB, out residualGap, out logMessage, debug);
        }

        /// <summary>
        /// Extends and/or trims crvA (at modT1A) and crvB (at modT1B) to their intersection (or, when
        /// allowClosestPointFallback is true, 3D closest approach) without converting curve types.
        /// When allowClosestPointFallback is false, fails without extending or trimming if no intersection is found.
        /// </summary>
        public static bool TryConnectCurveEndsWithFallback(
            Curve crvA,
            bool modT1A,
            Curve crvB,
            bool modT1B,
            double tolerance,
            double maxExcursionLimit,
            Point3d? pickPtA,
            Point3d? pickPtB,
            bool allowClosestPointFallback,
            out Curve outA,
            out Curve outB,
            out double residualGap,
            out string logMessage,
            bool debug = false)
        {
            return TryConnectCurveEndsCore(
                crvA, modT1A, crvB, modT1B,
                tolerance, maxExcursionLimit,
                pickPtA, pickPtB,
                trimByPick: true,
                excludePoint: null,
                allowClosestPointFallback: allowClosestPointFallback,
                out outA, out outB, out residualGap, out logMessage, debug);
        }

        private static bool TryConnectCurveEndsCore(
            Curve crvA,
            bool modT1A,
            Curve crvB,
            bool modT1B,
            double tolerance,
            double maxExcursionLimit,
            Point3d? pickPtA,
            Point3d? pickPtB,
            bool trimByPick,
            Point3d? excludePoint,
            bool allowClosestPointFallback,
            out Curve outA,
            out Curve outB,
            out double residualGap,
            out string logMessage,
            bool debug)
        {
            outA = null;
            outB = null;
            residualGap = double.MaxValue;
            logMessage = string.Empty;

            if (crvA == null || crvB == null || crvA.IsClosed || crvB.IsClosed)
            {
                logMessage = "Open wire curves are required.";
                return false;
            }

            double docAbsTol = CurveConvertUtils.GetDocAbsTol(RhinoDoc.ActiveDoc);
            double effTol = tolerance > 0.0 ? tolerance : Math.Max(0.1 * docAbsTol, 1e-6);
            double excludeTol = Math.Max(effTol * 5.0, 1e-5);

            Point3d pWorkA = modT1A ? crvA.PointAtEnd : crvA.PointAtStart;
            Point3d pWorkB = modT1B ? crvB.PointAtEnd : crvB.PointAtStart;
            Point3d pFixA = modT1A ? crvA.PointAtStart : crvA.PointAtEnd;
            Point3d pFixB = modT1B ? crvB.PointAtStart : crvB.PointAtEnd;

            double initGap = pWorkA.DistanceTo(pWorkB);
            if (initGap <= effTol)
            {
                residualGap = initGap;
                logMessage = "Distance between ends is already 0.";
                return false;
            }

            bool lockPlanar = PlanarityLockUtils.TryGetSharedStrictPlane(crvA, crvB, out Plane sharedPlane);

            Point3d gapMid = 0.5 * (pWorkA + pWorkB);
            CurveEnd sideA = modT1A ? CurveEnd.End : CurveEnd.Start;
            CurveEnd sideB = modT1B ? CurveEnd.End : CurveEnd.Start;

            bool hasPickA = pickPtA.HasValue && pickPtA.Value.IsValid;
            bool hasPickB = pickPtB.HasValue && pickPtB.Value.IsValid;

            // Use user pick points for arc-length scoring when provided; otherwise anchor 25% away from the fixed end
            Point3d anchorA = hasPickA
                ? pickPtA.Value
                : crvA.PointAt(crvA.Domain.ParameterAt(modT1A ? 0.25 : 0.75));
            Point3d anchorB = hasPickB
                ? pickPtB.Value
                : crvB.PointAt(crvB.Domain.ParameterAt(modT1B ? 0.25 : 0.75));

            double baseExt = Math.Max(initGap * 1.5, Math.Min(0.25 * Math.Min(crvA.GetLength(), crvB.GetLength()), effTol * 25.0));
            if (baseExt <= effTol) baseExt = Math.Max(initGap * 1.5, effTol * 10.0);

            Curve probeA = ExtendSmoothSafe(crvA, sideA, baseExt);
            Curve probeB = ExtendSmoothSafe(crvB, sideB, baseExt);
            double extUsedA = baseExt;
            double extUsedB = baseExt;

            Point3d targetA = Point3d.Unset;
            Point3d targetB = Point3d.Unset;
            bool foundTarget = false;
            bool foundIntersection = false;

            try
            {
                using (CurveIntersections ix = Intersection.CurveCurve(probeA, probeB, effTol, 0.0))
                {
                    if (ix != null && ix.Count > 0 &&
                        TrySelectBestIntersection(probeA, probeB, anchorA, anchorB, ix, excludePoint, excludeTol, out targetA, out targetB))
                    {
                        foundTarget = true;
                        foundIntersection = true;
                    }
                }

                if (!foundTarget)
                {
                    double prevClosest = double.MaxValue;
                    int patience = 0;
                    const int patienceLimit = 12;
                    double stepLen = Math.Max(initGap * 0.5, effTol * 5.0);

                    for (int iter = 0; iter < 40; iter++)
                    {
                        using (CurveIntersections ixLoop = Intersection.CurveCurve(probeA, probeB, effTol, 0.0))
                        {
                            if (ixLoop != null && ixLoop.Count > 0 &&
                                TrySelectBestIntersection(probeA, probeB, anchorA, anchorB, ixLoop, excludePoint, excludeTol, out targetA, out targetB))
                            {
                                foundTarget = true;
                                foundIntersection = true;
                                break;
                            }
                        }

                        bool gotClosest;
                        Point3d cA, cB;
                        if (excludePoint.HasValue)
                        {
                            gotClosest = TryClosestPointsAwayFromFixedJoint(
                                probeA, modT1A, crvA.Domain,
                                probeB, modT1B, crvB.Domain,
                                out cA, out cB);
                        }
                        else
                        {
                            gotClosest = probeA.ClosestPoints(probeB, out cA, out cB);
                        }

                        if (!gotClosest)
                        {
                            if (!excludePoint.HasValue)
                            {
                                logMessage = "Closest points evaluation failed.";
                                break;
                            }
                            patience++;
                            if (patience > patienceLimit)
                                break;
                        }
                        else
                        {
                            double curDist = cA.DistanceTo(cB);
                            if (curDist < prevClosest - 1e-12)
                            {
                                targetA = cA;
                                targetB = cB;
                                prevClosest = curDist;
                                foundTarget = true;
                                patience = 0;
                            }
                            else
                            {
                                patience++;
                                if (patience > patienceLimit)
                                    break;
                            }
                        }

                        Curve nextA = TryStepExtend(probeA, sideA, stepLen);
                        if (nextA != null)
                        {
                            probeA.Dispose();
                            probeA = nextA;
                            extUsedA += stepLen;
                        }

                        Curve nextB = TryStepExtend(probeB, sideB, stepLen);
                        if (nextB != null)
                        {
                            probeB.Dispose();
                            probeB = nextB;
                            extUsedB += stepLen;
                        }
                    }
                }

                if (debug)
                {
                    RhinoApp.WriteLine(
                        $"[ConnectCrv] Found={foundTarget} (Intersection={foundIntersection}, Fallback={allowClosestPointFallback}) | InitGap={initGap:G6} | ExtUsed=({extUsedA:G5}, {extUsedB:G5})");
                }

                if (!allowClosestPointFallback && !foundIntersection)
                {
                    logMessage = "Curves do not intersect.";
                    return false;
                }

                if (!foundTarget || !targetA.IsValid || !targetB.IsValid)
                    return false;

                if (maxExcursionLimit < double.MaxValue)
                {
                    if (targetA.DistanceTo(gapMid) > maxExcursionLimit ||
                        targetB.DistanceTo(gapMid) > maxExcursionLimit)
                    {
                        logMessage = "Intersection exceeded maximum excursion limit.";
                        return false;
                    }
                }

                double safeExtA = Math.Max(extUsedA + Math.Max(0.25 * baseExt, effTol * 10.0), pWorkA.DistanceTo(targetA) * 1.5 + effTol * 10.0);
                double safeExtB = Math.Max(extUsedB + Math.Max(0.25 * baseExt, effTol * 10.0), pWorkB.DistanceTo(targetB) * 1.5 + effTol * 10.0);

                string noticeA = null;
                string noticeB = null;

                bool usePickTrimA = trimByPick && hasPickA;
                bool usePickTrimB = trimByPick && hasPickB;

                Curve candA = usePickTrimA
                    ? BuildTrimmedToTargetByPick(crvA, probeA, sideA, pickPtA.Value, targetA, safeExtA, effTol, docAbsTol, 1, out noticeA)
                    : BuildTrimmedToTarget(crvA, probeA, modT1A, sideA, pFixA, targetA, safeExtA, effTol);

                Curve candB = usePickTrimB
                    ? BuildTrimmedToTargetByPick(crvB, probeB, sideB, pickPtB.Value, targetB, safeExtB, effTol, docAbsTol, 2, out noticeB)
                    : BuildTrimmedToTarget(crvB, probeB, modT1B, sideB, pFixB, targetB, safeExtB, effTol);

                if (candA == null || candB == null || !candA.IsValid || !candB.IsValid)
                {
                    candA?.Dispose();
                    candB?.Dispose();
                    logMessage = "Failed to trim or extend curves to target point.";
                    return false;
                }

                if (lockPlanar)
                {
                    candA = PlanarityLockUtils.EnforceStrictPlanarity(candA, sharedPlane);
                    candB = PlanarityLockUtils.EnforceStrictPlanarity(candB, sharedPlane);
                }

                // INVARIANT: Reject no-op closest-point results where neither curve actually changed
                // (for example, diverging curves whose ClosestPoints clamp to the untouched opposite ends,
                // which would otherwise trick GetMinEndpointDistance into seeing the fixed-end distance < initGap).
                bool DidCurveChange(Curve orig, Curve cand)
                {
                    if (orig.PointAtStart.DistanceTo(cand.PointAtStart) > RhinoMath.ZeroTolerance) return true;
                    if (orig.PointAtEnd.DistanceTo(cand.PointAtEnd) > RhinoMath.ZeroTolerance) return true;
                    if (Math.Abs(orig.GetLength() - cand.GetLength()) > RhinoMath.ZeroTolerance) return true;
                    return false;
                }

                if (!DidCurveChange(crvA, candA) && !DidCurveChange(crvB, candB))
                {
                    candA.Dispose();
                    candB.Dispose();
                    logMessage = "Curves could not be brought closer (they may be parallel or diverging).";
                    return false;
                }

                double finalGap;
                if (usePickTrimA || usePickTrimB)
                {
                    finalGap = GetMinEndpointDistance(candA, candB);
                }
                else
                {
                    Point3d newWorkA = modT1A ? candA.PointAtEnd : candA.PointAtStart;
                    Point3d newWorkB = modT1B ? candB.PointAtEnd : candB.PointAtStart;
                    finalGap = newWorkA.DistanceTo(newWorkB);
                }

                if (finalGap >= initGap - RhinoMath.ZeroTolerance)
                {
                    candA.Dispose();
                    candB.Dispose();
                    logMessage = "Curves could not be brought closer (they may be parallel or diverging).";
                    return false;
                }

                if (!string.IsNullOrEmpty(noticeA) && !string.IsNullOrEmpty(noticeB))
                    logMessage = noticeA + "\n" + noticeB;
                else if (!string.IsNullOrEmpty(noticeA))
                    logMessage = noticeA;
                else if (!string.IsNullOrEmpty(noticeB))
                    logMessage = noticeB;

                outA = candA;
                outB = candB;
                residualGap = finalGap;
                return true;
            }
            finally
            {
                probeA?.Dispose();
                probeB?.Dispose();
            }
        }

        /// <summary>
        /// Evaluates ClosestPoints on two curves that share an existing fixed joint (e.g., 2-segment PolyCurve),
        /// trimming away a 5% stub next to the shared joint and rejecting solutions clamped to that cut boundary
        /// (which indicate the two curves are diverging away from the shared joint).
        /// </summary>
        private static bool TryClosestPointsAwayFromFixedJoint(
            Curve probeA, bool modT1A, Interval origDomA,
            Curve probeB, bool modT1B, Interval origDomB,
            out Point3d ptA, out Point3d ptB)
        {
            ptA = Point3d.Unset;
            ptB = Point3d.Unset;

            double cutA = modT1A ? origDomA.ParameterAt(0.05) : origDomA.ParameterAt(0.95);
            double cutB = modT1B ? origDomB.ParameterAt(0.05) : origDomB.ParameterAt(0.95);

            Curve subA = modT1A ? probeA.Trim(cutA, probeA.Domain.T1) : probeA.Trim(probeA.Domain.T0, cutA);
            Curve subB = modT1B ? probeB.Trim(cutB, probeB.Domain.T1) : probeB.Trim(probeB.Domain.T0, cutB);
            if (subA == null || subB == null)
            {
                subA?.Dispose();
                subB?.Dispose();
                return false;
            }

            try
            {
                if (!subA.ClosestPoints(subB, out Point3d cA, out Point3d cB))
                    return false;

                Point3d cutPtA = modT1A ? subA.PointAtStart : subA.PointAtEnd;
                Point3d cutPtB = modT1B ? subB.PointAtStart : subB.PointAtEnd;
                double stubTolA = Math.Max(1e-5, 1e-4 * subA.GetLength());
                double stubTolB = Math.Max(1e-5, 1e-4 * subB.GetLength());

                if (cA.DistanceTo(cutPtA) <= stubTolA || cB.DistanceTo(cutPtB) <= stubTolB)
                    return false;

                ptA = cA;
                ptB = cB;
                return true;
            }
            finally
            {
                subA.Dispose();
                subB.Dispose();
            }
        }

        private static bool TrySelectBestIntersection(
            Curve probeA,
            Curve probeB,
            Point3d anchorA,
            Point3d anchorB,
            CurveIntersections events,
            Point3d? excludePoint,
            double excludeTol,
            out Point3d bestPtA,
            out Point3d bestPtB)
        {
            bestPtA = Point3d.Unset;
            bestPtB = Point3d.Unset;
            double bestScore = double.MaxValue;

            if (!probeA.ClosestPoint(anchorA, out double tAnchorA) ||
                !probeB.ClosestPoint(anchorB, out double tAnchorB))
            {
                return false;
            }

            for (int idx = 0; idx < events.Count; idx++)
            {
                IntersectionEvent ev = events[idx];
                double tA = ev.IsOverlap ? ev.OverlapA.Mid : ev.ParameterA;
                double tB = ev.IsOverlap ? ev.OverlapB.Mid : ev.ParameterB;

                Point3d candPtA = ev.IsOverlap ? probeA.PointAt(tA) : ev.PointA;
                Point3d candPtB = ev.IsOverlap ? probeB.PointAt(tB) : ev.PointB;

                if (excludePoint.HasValue &&
                    (candPtA.DistanceTo(excludePoint.Value) <= excludeTol ||
                     candPtB.DistanceTo(excludePoint.Value) <= excludeTol))
                {
                    continue;
                }

                var ivA = new Interval(tAnchorA, tA);
                ivA.MakeIncreasing();
                var ivB = new Interval(tAnchorB, tB);
                ivB.MakeIncreasing();

                double score = probeA.GetLength(ivA) + probeB.GetLength(ivB);
                if (score < bestScore)
                {
                    bestScore = score;
                    bestPtA = candPtA;
                    bestPtB = candPtB;
                }
            }

            return bestScore < double.MaxValue && bestPtA.IsValid && bestPtB.IsValid;
        }

        private static Curve ExtendSmoothSafe(Curve crv, CurveEnd side, double length)
        {
            Curve ext = TryStepExtend(crv, side, length);
            return ext ?? crv.DuplicateCurve();
        }

        private static Curve TryStepExtend(Curve crv, CurveEnd side, double length)
        {
            if (crv == null || length <= RhinoMath.ZeroTolerance)
                return null;

            double safeLen = length;
            if (crv is ArcCurve ac)
            {
                double maxAddAngle = Math.Max(0.0, 1.96 * Math.PI - ac.AngleRadians);
                double maxAddLen = maxAddAngle * ac.Radius;
                if (maxAddLen <= RhinoMath.ZeroTolerance)
                    return null;
                safeLen = Math.Min(length, maxAddLen);
            }

            Curve ext = crv.Extend(side, safeLen, CurveExtensionStyle.Smooth);
            if (ext != null && ext.IsValid)
                return ext;

            ext?.Dispose();
            return null;
        }

        private static Curve BuildTrimmedToTargetByPick(
            Curve origCrv,
            Curve probeCrv,
            CurveEnd side,
            Point3d pickPt,
            Point3d targetPt,
            double extLength,
            double tol,
            double tieNoticeTol,
            int curveNumber,
            out string tieNotice)
        {
            tieNotice = null;

            bool isOnOrig = origCrv.ClosestPoint(targetPt, out double tOrig) &&
                            origCrv.PointAt(tOrig).DistanceTo(targetPt) <= tol;

            Curve work = isOnOrig
                ? origCrv.DuplicateCurve()
                : ExtendSmoothSafe(origCrv, side, extLength);

            try
            {
                if (!work.ClosestPoint(targetPt, out double tSplit) ||
                    work.PointAt(tSplit).DistanceTo(targetPt) > Math.Max(tol * 10.0, 1e-4))
                {
                    if (!isOnOrig && probeCrv != null && probeCrv.ClosestPoint(targetPt, out double tProbe))
                    {
                        work.Dispose();
                        work = probeCrv.DuplicateCurve();
                        tSplit = tProbe;
                    }
                    else
                    {
                        return null;
                    }
                }

                Interval dom = work.Domain;
                if (Math.Abs(tSplit - dom.T0) <= RhinoMath.ZeroTolerance ||
                    Math.Abs(tSplit - dom.T1) <= RhinoMath.ZeroTolerance)
                {
                    return work.DuplicateCurve();
                }

                Curve[] pieces = work.Split(tSplit);
                if (pieces != null && pieces.Length > 0)
                {
                    Curve bestPiece = null;
                    double bestDist = double.MaxValue;
                    double secondBestDist = double.MaxValue;

                    for (int i = 0; i < pieces.Length; i++)
                    {
                        Curve p = pieces[i];
                        if (p == null || !p.IsValid || p.GetLength() <= RhinoMath.ZeroTolerance)
                        {
                            p?.Dispose();
                            continue;
                        }

                        double d = p.ClosestPoint(pickPt, out double tP)
                            ? p.PointAt(tP).DistanceTo(pickPt)
                            : double.MaxValue;

                        if (d < bestDist)
                        {
                            secondBestDist = bestDist;
                            bestPiece?.Dispose();
                            bestDist = d;
                            bestPiece = p;
                        }
                        else
                        {
                            if (d < secondBestDist) secondBestDist = d;
                            p.Dispose();
                        }
                    }

                    if (bestPiece != null)
                    {
                        if (secondBestDist < double.MaxValue && Math.Abs(secondBestDist - bestDist) <= tieNoticeTol)
                        {
                            tieNotice = $"Notice: Curve {curveNumber} was picked within {tieNoticeTol:G} of the intersection. Therefore, an arbitrary segment may be the result.";
                        }
                        return bestPiece;
                    }
                }

                return work.DuplicateCurve();
            }
            finally
            {
                work.Dispose();
            }
        }

        private static Curve BuildTrimmedToTarget(
            Curve origCrv,
            Curve probeCrv,
            bool modT1,
            CurveEnd side,
            Point3d fixedEndPt,
            Point3d targetPt,
            double extLength,
            double tol)
        {
            bool isOnOrig = origCrv.ClosestPoint(targetPt, out double tOrig) &&
                            origCrv.PointAt(tOrig).DistanceTo(targetPt) <= tol;

            Curve work = isOnOrig
                ? origCrv.DuplicateCurve()
                : ExtendSmoothSafe(origCrv, side, extLength);

            try
            {
                if (!work.ClosestPoint(targetPt, out double tSplit) ||
                    work.PointAt(tSplit).DistanceTo(targetPt) > Math.Max(tol * 10.0, 1e-4))
                {
                    if (!isOnOrig && probeCrv != null && probeCrv.ClosestPoint(targetPt, out double tProbe))
                    {
                        work.Dispose();
                        work = probeCrv.DuplicateCurve();
                        tSplit = tProbe;
                    }
                    else
                    {
                        return null;
                    }
                }

                Interval dom = work.Domain;
                Curve trimmed = null;
                if (modT1)
                {
                    if (tSplit > dom.T0 + RhinoMath.ZeroTolerance)
                    {
                        trimmed = Math.Abs(tSplit - dom.T1) <= RhinoMath.ZeroTolerance
                            ? work.DuplicateCurve()
                            : work.Trim(dom.T0, tSplit);
                    }
                }
                else
                {
                    if (tSplit < dom.T1 - RhinoMath.ZeroTolerance)
                    {
                        trimmed = Math.Abs(tSplit - dom.T0) <= RhinoMath.ZeroTolerance
                            ? work.DuplicateCurve()
                            : work.Trim(tSplit, dom.T1);
                    }
                }

                if (trimmed != null && trimmed.IsValid && trimmed.GetLength() > RhinoMath.ZeroTolerance)
                {
                    Point3d checkFix = modT1 ? trimmed.PointAtStart : trimmed.PointAtEnd;
                    if (checkFix.DistanceTo(fixedEndPt) <= Math.Max(tol * 10.0, 1e-5))
                        return trimmed;
                    trimmed.Dispose();
                }

                // Split fallback anchored strictly to fixedEndPt
                Curve[] pieces = work.Split(tSplit);
                if (pieces != null && pieces.Length > 0)
                {
                    Curve bestPiece = null;
                    double minDist = double.MaxValue;
                    for (int i = 0; i < pieces.Length; i++)
                    {
                        Curve p = pieces[i];
                        if (p == null || !p.IsValid) { p?.Dispose(); continue; }
                        Point3d candFix = modT1 ? p.PointAtStart : p.PointAtEnd;
                        double d = candFix.DistanceTo(fixedEndPt);
                        if (d < minDist)
                        {
                            bestPiece?.Dispose();
                            minDist = d;
                            bestPiece = p;
                        }
                        else
                        {
                            p.Dispose();
                        }
                    }
                    return bestPiece;
                }

                return null;
            }
            finally
            {
                work.Dispose();
            }
        }

        // ==============================================================================
        // MULTI-CURVE GREEDY MINIMUM-GAP CHAINING FOR ccSmoothPolycrvJoints
        // ==============================================================================

        private sealed class WorkingChain
        {
            public List<int> SourceIndices = new List<int>();
            public List<Curve> MemberCurves = new List<Curve>();

            public Point3d StartPt => MemberCurves[0].PointAtStart;
            public Point3d EndPt => MemberCurves[MemberCurves.Count - 1].PointAtEnd;

            public void ReverseAll()
            {
                SourceIndices.Reverse();
                MemberCurves.Reverse();
                for (int i = 0; i < MemberCurves.Count; i++)
                    MemberCurves[i].Reverse();
            }
        }

        public static List<CurveChainGroup> BuildChainedCurveGroups(
            IReadOnlyList<Curve> inputCurves,
            bool joinSeparateCurves,
            double maxJoinGap,
            double minKinkAngleDeg,
            double docAbsTol)
        {
            var groups = new List<CurveChainGroup>();
            if (inputCurves == null || inputCurves.Count == 0)
                return groups;

            double effGap = joinSeparateCurves ? Math.Max(0.0, maxJoinGap) : -1.0;
            double ixTol = Math.Max(0.1 * docAbsTol, 1e-6);

            if (!joinSeparateCurves)
            {
                for (int i = 0; i < inputCurves.Count; i++)
                {
                    Curve c = inputCurves[i];
                    if (c == null) continue;
                    var grp = BuildGroupFromOrderedMembers(
                        new List<int> { i },
                        new List<Curve> { c.DuplicateCurve() },
                        c.IsClosed,
                        wasJoined: false,
                        effGap: -1.0,
                        minKinkAngleDeg: minKinkAngleDeg,
                        ixTol: ixTol);
                    if (grp != null) groups.Add(grp);
                }
                return groups;
            }

            var closedIndices = new List<int>();
            var openChains = new List<WorkingChain>();

            for (int i = 0; i < inputCurves.Count; i++)
            {
                Curve c = inputCurves[i];
                if (c == null) continue;

                if (c.IsClosed)
                {
                    closedIndices.Add(i);
                }
                else
                {
                    var wc = new WorkingChain();
                    wc.SourceIndices.Add(i);
                    wc.MemberCurves.Add(c.DuplicateCurve());
                    openChains.Add(wc);
                }
            }

            // Greedy minimum-distance endpoint pairing across open chains
            while (openChains.Count >= 2)
            {
                int bestA = -1, bestB = -1;
                bool aAtEnd = true, bAtStart = true;
                double bestDist = effGap;
                double bestTanScore = double.MaxValue;

                for (int i = 0; i < openChains.Count; i++)
                {
                    WorkingChain cA = openChains[i];
                    Point3d a0 = cA.StartPt;
                    Point3d a1 = cA.EndPt;

                    for (int j = i + 1; j < openChains.Count; j++)
                    {
                        WorkingChain cB = openChains[j];
                        Point3d b0 = cB.StartPt;
                        Point3d b1 = cB.EndPt;

                        EvaluateChainPair(cA, true, a1, cB, true, b0, ref bestDist, ref bestTanScore, ref bestA, ref bestB, ref aAtEnd, ref bAtStart, i, j);
                        EvaluateChainPair(cA, true, a1, cB, false, b1, ref bestDist, ref bestTanScore, ref bestA, ref bestB, ref aAtEnd, ref bAtStart, i, j);
                        EvaluateChainPair(cA, false, a0, cB, true, b0, ref bestDist, ref bestTanScore, ref bestA, ref bestB, ref aAtEnd, ref bAtStart, i, j);
                        EvaluateChainPair(cA, false, a0, cB, false, b1, ref bestDist, ref bestTanScore, ref bestA, ref bestB, ref aAtEnd, ref bAtStart, i, j);
                    }
                }

                if (bestA < 0 || bestB < 0)
                    break;

                WorkingChain chainA = openChains[bestA];
                WorkingChain chainB = openChains[bestB];

                if (!aAtEnd)
                    chainA.ReverseAll();
                if (!bAtStart)
                    chainB.ReverseAll();

                chainA.SourceIndices.AddRange(chainB.SourceIndices);
                chainA.MemberCurves.AddRange(chainB.MemberCurves);
                openChains.RemoveAt(bestB);
            }

            // Emit all groups ordered by their primary (first) input index so selection order stays predictable
            var pending = new List<(int SortOrder, CurveChainGroup Group)>();

            foreach (int ci in closedIndices)
            {
                var grp = BuildGroupFromOrderedMembers(
                    new List<int> { ci },
                    new List<Curve> { inputCurves[ci].DuplicateCurve() },
                    isClosedLoop: true,
                    wasJoined: false,
                    effGap: effGap,
                    minKinkAngleDeg: minKinkAngleDeg,
                    ixTol: ixTol);
                if (grp != null)
                    pending.Add((ci, grp));
            }

            foreach (WorkingChain wc in openChains)
            {
                double totalLen = 0.0;
                for (int k = 0; k < wc.MemberCurves.Count; k++)
                    totalLen += wc.MemberCurves[k].GetLength();

                double loopGap = wc.EndPt.DistanceTo(wc.StartPt);
                bool closeLoop = (wc.MemberCurves.Count >= 2 || wc.MemberCurves[0] is PolyCurve ||
                                  (wc.MemberCurves[0] is PolylineCurve plc && plc.PointCount >= 4)) &&
                                 loopGap <= effGap &&
                                 totalLen > Math.Max(4.0 * loopGap, RhinoMath.ZeroTolerance);

                var grp = BuildGroupFromOrderedMembers(
                    wc.SourceIndices,
                    wc.MemberCurves,
                    isClosedLoop: closeLoop,
                    wasJoined: wc.SourceIndices.Count > 1,
                    effGap: effGap,
                    minKinkAngleDeg: minKinkAngleDeg,
                    ixTol: ixTol);

                if (grp != null)
                    pending.Add((wc.SourceIndices[0], grp));
            }

            pending.Sort((x, y) => x.SortOrder.CompareTo(y.SortOrder));
            for (int i = 0; i < pending.Count; i++)
                groups.Add(pending[i].Group);

            return groups;
        }

        private static void EvaluateChainPair(
            WorkingChain cA, bool useEndA, Point3d ptA,
            WorkingChain cB, bool useStartB, Point3d ptB,
            ref double bestDist, ref double bestTanScore,
            ref int bestA, ref int bestB, ref bool outEndA, ref bool outStartB,
            int idxA, int idxB)
        {
            double d = ptA.DistanceTo(ptB);
            if (d > bestDist + 1e-12)
                return;

            Curve segA = useEndA ? cA.MemberCurves[cA.MemberCurves.Count - 1] : cA.MemberCurves[0];
            Curve segB = useStartB ? cB.MemberCurves[0] : cB.MemberCurves[cB.MemberCurves.Count - 1];

            Vector3d tA = useEndA ? segA.TangentAtEnd : -segA.TangentAtStart;
            Vector3d tB = useStartB ? segB.TangentAtStart : -segB.TangentAtEnd;
            double ang = (!tA.IsTiny() && !tB.IsTiny()) ? Vector3d.VectorAngle(tA, tB) : Math.PI;

            if (d < bestDist - 1e-9 || (Math.Abs(d - bestDist) <= 1e-9 && ang < bestTanScore))
            {
                bestDist = d;
                bestTanScore = ang;
                bestA = idxA;
                bestB = idxB;
                outEndA = useEndA;
                outStartB = useStartB;
            }
        }

        private static CurveChainGroup BuildGroupFromOrderedMembers(
            List<int> sourceIndices,
            List<Curve> memberCurves,
            bool isClosedLoop,
            bool wasJoined,
            double effGap,
            double minKinkAngleDeg,
            double ixTol)
        {
            var leafSegs = new List<Curve>();
            var crossCurveJointAfterSeg = new HashSet<int>();

            for (int m = 0; m < memberCurves.Count; m++)
            {
                Curve mc = memberCurves[m];
                if (mc == null) continue;

                if (mc is PolyCurve pc)
                {
                    List<Curve> sub = CurveConvertUtils.CollectUnnestedSegments(pc);
                    leafSegs.AddRange(sub);
                    mc.Dispose();
                }
                else if (mc.IsClosed && !(mc is PolylineCurve))
                {
                    // If a single closed curve (e.g. a closed NurbsCurve with a kinked seam or interior kinks)
                    // is selected, split it into two halves at its midpoint so its seam becomes an explicit joint
                    Interval dom = mc.Domain;
                    Curve h1 = mc.Trim(dom.T0, dom.Mid);
                    Curve h2 = mc.Trim(dom.Mid, dom.T1);
                    if (h1 != null && h2 != null && h1.IsValid && h2.IsValid)
                    {
                        leafSegs.Add(h1);
                        leafSegs.Add(h2);
                        mc.Dispose();
                    }
                    else
                    {
                        h1?.Dispose();
                        h2?.Dispose();
                        leafSegs.Add(mc);
                    }
                }
                else
                {
                    leafSegs.Add(mc);
                }

                if (m < memberCurves.Count - 1 && leafSegs.Count > 0)
                    crossCurveJointAfterSeg.Add(leafSegs.Count - 1);
            }

            if (isClosedLoop && leafSegs.Count >= 2)
                crossCurveJointAfterSeg.Add(leafSegs.Count - 1);

            bool anyGapConnected = false;

            // Pre-connect intentional sharp corners (>= minKinkAngleDeg) that have micro-gaps within effGap
            // using primitive-preserving TryConnectCurveEnds so sharp corners close cleanly without bending.
            if (effGap > 0.0 && leafSegs.Count >= 2)
            {
                int jointTotal = isClosedLoop ? leafSegs.Count : leafSegs.Count - 1;
                for (int j = 0; j < jointTotal; j++)
                {
                    if (!crossCurveJointAfterSeg.Contains(j))
                        continue;

                    int idxA = j;
                    int idxB = isClosedLoop ? (j + 1) % leafSegs.Count : j + 1;
                    if (idxA == idxB) continue;

                    Curve sA = leafSegs[idxA];
                    Curve sB = leafSegs[idxB];
                    double gap = sA.PointAtEnd.DistanceTo(sB.PointAtStart);
                    if (gap <= ixTol || gap > effGap)
                        continue;

                    Vector3d tA = sA.TangentAtEnd;
                    Vector3d tB = sB.TangentAtStart;
                    double kinkDeg = (!tA.IsTiny() && !tB.IsTiny())
                        ? RhinoMath.ToDegrees(Vector3d.VectorAngle(tA, tB))
                        : 180.0;

                    if (kinkDeg >= minKinkAngleDeg)
                    {
                        double maxExcur = Math.Max(12.0 * gap, 4.0 * effGap);
                        if (TryConnectCurveEnds(sA, true, sB, false, ixTol, maxExcur, out Curve cA, out Curve cB, out double resGap))
                        {
                            sA.Dispose();
                            sB.Dispose();
                            leafSegs[idxA] = cA;
                            leafSegs[idxB] = cB;
                            anyGapConnected = true;

                            // Close any tiny remaining 3D skew gap at the corner
                            if (resGap > ixTol && resGap <= effGap)
                            {
                                var g0 = CurveMatchMath.MatchBothCurves(
                                    leafSegs[idxA], leafSegs[idxB], true, false,
                                    0, 1, 1, 1, 2, 0, effGap * 2.0, false, true, 2,
                                    ixTol, 1.0, 5.0, false);
                                if (g0.ResultA != null || g0.ResultB != null)
                                {
                                    if (g0.ResultA != null) { leafSegs[idxA].Dispose(); leafSegs[idxA] = g0.ResultA; }
                                    if (g0.ResultB != null) { leafSegs[idxB].Dispose(); leafSegs[idxB] = g0.ResultB; }
                                }
                            }
                        }
                    }
                }
            }

            var group = new CurveChainGroup
            {
                IsClosedLoop = isClosedLoop,
                WasJoinedFromMultiple = wasJoined,
                AnyGapConnected = anyGapConnected
            };
            group.SourceIndices.AddRange(sourceIndices);
            group.Segments.AddRange(leafSegs);
            return group;
        }
    }

    // ==============================================================================
    // MICRO-SLIVER ABSORPTION PRE-PASS FOR ccSimplifyCrv (< MinSegmentLength)
    // ==============================================================================

    public static class MicroSegmentAbsorber
    {
        public static Curve AbsorbMicroSegments(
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
            if (currentCurve == null || minSegLen <= RhinoMath.ZeroTolerance)
                return currentCurve;

            if (currentCurve.GetLength() < minSegLen)
                return currentCurve;

            List<Curve> segs = ExtractEditableSegments(currentCurve);
            if (segs == null || segs.Count < 2)
            {
                CurveConvertUtils.DisposeAll(segs);
                return currentCurve;
            }

            bool isClosed = currentCurve.IsClosed;
            bool anyChanged = false;
            double ixTol = Math.Max(0.1 * docAbsTol, 1e-6);
            List<int> fitDegrees = (bezierDegrees != null && bezierDegrees.Count > 0)
                ? bezierDegrees
                : new List<int> { 2, 3, 5 };

            try
            {
                // Stage 1: Consolidate contiguous runs of smooth micro-segments (e.g., dense short facets)
                if (segs.Count >= 3)
                {
                    int i = 0;
                    while (i < segs.Count)
                    {
                        if (segs[i].GetLength() >= minSegLen)
                        {
                            i++;
                            continue;
                        }

                        int runEnd = i;
                        while (runEnd + 1 < segs.Count &&
                               segs[runEnd + 1].GetLength() < minSegLen &&
                               !IsSharpCorner(segs[runEnd], segs[runEnd + 1], minKinkAngleDeg))
                        {
                            runEnd++;
                        }

                        int runCount = runEnd - i + 1;
                        if (runCount >= 2)
                        {
                            Curve mergedRun = TryFitBestSingleSegment(
                                segs, i, runCount, distTol, lineTol, fitDegrees, convertToNonrational, docAbsTol);
                            if (mergedRun != null)
                            {
                                PolyCurve candFull = BuildCandidatePoly(segs, i, runCount, new[] { mergedRun }, isClosed, docAbsTol);
                                if (candFull != null && CurveMatchMath.GetMaximumDeviation(inputRefCurve, candFull) <= distTol)
                                {
                                    candFull.Dispose();
                                    for (int r = i; r <= runEnd; r++)
                                        segs[r].Dispose();
                                    segs.RemoveRange(i, runCount);
                                    segs.Insert(i, mergedRun);
                                    anyChanged = true;
                                    continue;
                                }
                                candFull?.Dispose();
                                mergedRun.Dispose();
                            }
                        }

                        i = runEnd + 1;
                    }
                }

                // Stage 2: Iteratively absorb shortest remaining micro-segment (< minSegLen) into neighbors
                int maxPasses = segs.Count * 2 + 4;
                for (int pass = 0; pass < maxPasses && segs.Count >= 2; pass++)
                {
                    int shortestIdx = -1;
                    double shortestLen = minSegLen;

                    for (int i = 0; i < segs.Count; i++)
                    {
                        double len = segs[i].GetLength();
                        if (len < shortestLen)
                        {
                            shortestLen = len;
                            shortestIdx = i;
                        }
                    }

                    if (shortestIdx < 0)
                        break;

                    if (!TryAbsorbSingleSliver(
                            segs, shortestIdx, isClosed, inputRefCurve,
                            distTol, lineTol, minKinkAngleDeg, fitDegrees,
                            convertToNonrational, ixTol, docAbsTol))
                    {
                        // Mark unabsorbable sliver as visited by trying next shortest if any
                        bool anyOtherAbsorbed = false;
                        for (int i = 0; i < segs.Count; i++)
                        {
                            if (i == shortestIdx || segs[i].GetLength() >= minSegLen)
                                continue;
                            if (TryAbsorbSingleSliver(
                                    segs, i, isClosed, inputRefCurve,
                                    distTol, lineTol, minKinkAngleDeg, fitDegrees,
                                    convertToNonrational, ixTol, docAbsTol))
                            {
                                anyChanged = true;
                                anyOtherAbsorbed = true;
                                break;
                            }
                        }
                        if (!anyOtherAbsorbed)
                            break;
                    }
                    else
                    {
                        anyChanged = true;
                    }
                }

                if (!anyChanged)
                    return currentCurve;

                if (segs.Count == 1)
                {
                    Curve single = segs[0];
                    segs[0] = null;
                    return single;
                }

                PolyCurve outPc = CurveConvertUtils.BuildFlatPolyCurve(segs, isClosed, Math.Max(docAbsTol * 2.1, 1e-5));
                return outPc != null && outPc.IsValid ? (Curve)outPc : currentCurve;
            }
            finally
            {
                CurveConvertUtils.DisposeAll(segs);
            }
        }

        private static bool TryAbsorbSingleSliver(
            List<Curve> segs,
            int idx,
            bool isClosed,
            Curve inputRefCurve,
            double distTol,
            double lineTol,
            double minKinkAngleDeg,
            List<int> fitDegrees,
            bool convertToNonrational,
            double ixTol,
            double docAbsTol)
        {
            int n = segs.Count;
            if (n < 2) return false;

            int idxPrev = isClosed ? (idx - 1 + n) % n : idx - 1;
            int idxNext = isClosed ? (idx + 1) % n : idx + 1;

            List<Curve> bestList = null;
            double bestDev = double.MaxValue;

            void ConsiderFullList(List<Curve> candidateList)
            {
                if (candidateList == null || candidateList.Count == 0)
                    return;

                Curve testFull = candidateList.Count == 1
                    ? candidateList[0].DuplicateCurve()
                    : (Curve)CurveConvertUtils.BuildFlatPolyCurve(candidateList, isClosed, Math.Max(docAbsTol * 2.1, 1e-5));

                if (testFull == null || !testFull.IsValid)
                {
                    testFull?.Dispose();
                    CurveConvertUtils.DisposeAll(candidateList);
                    return;
                }

                // Preserve open endpoints strictly
                if (!isClosed)
                {
                    double endTol = Math.Max(ixTol, 1e-6);
                    if (testFull.PointAtStart.DistanceTo(inputRefCurve.PointAtStart) > endTol ||
                        testFull.PointAtEnd.DistanceTo(inputRefCurve.PointAtEnd) > endTol)
                    {
                        testFull.Dispose();
                        CurveConvertUtils.DisposeAll(candidateList);
                        return;
                    }
                }

                double dev = CurveMatchMath.GetMaximumDeviation(inputRefCurve, testFull);
                testFull.Dispose();

                if (dev <= distTol && dev < bestDev)
                {
                    CurveConvertUtils.DisposeAll(bestList);
                    bestList = candidateList;
                    bestDev = dev;
                }
                else
                {
                    CurveConvertUtils.DisposeAll(candidateList);
                }
            }

            // Candidate A: Interior sliver (has both prev and next) -> primitive-preserving Connect bridge (ideal for corner chamfers & inline steps)
            if (idxPrev >= 0 && idxNext >= 0 && idxNext < n && idxPrev != idxNext)
            {
                double gap = segs[idxPrev].PointAtEnd.DistanceTo(segs[idxNext].PointAtStart);
                double maxExcur = Math.Max(segs[idx].GetLength() * 8.0, Math.Max(distTol * 6.0, gap * 6.0));

                if (CurveConnectLogic.TryConnectCurveEnds(
                        segs[idxPrev], true, segs[idxNext], false,
                        ixTol, maxExcur, out Curve connPrev, out Curve connNext, out double resGap) &&
                    resGap <= Math.Max(ixTol * 5.0, 1e-5))
                {
                    var candList = CloneReplacingBridge(segs, idxPrev, idx, idxNext, connPrev, connNext);
                    connPrev.Dispose();
                    connNext.Dispose();
                    ConsiderFullList(candList);
                }
                else
                {
                    connPrev?.Dispose();
                    connNext?.Dispose();
                }
            }

            // Candidate B: Merge [prev + sliver] into a single primitive or Bezier (when joint between prev & sliver is not an intentional sharp corner)
            if (idxPrev >= 0 && (!IsSharpCorner(segs[idxPrev], segs[idx], minKinkAngleDeg) || (!isClosed && idx == n - 1)))
            {
                Curve mergedLeft = TryFitPairToSingleSegment(
                    segs[idxPrev], segs[idx], distTol, lineTol, fitDegrees, convertToNonrational, docAbsTol);
                if (mergedLeft != null)
                {
                    var candList = CloneReplacingAdjacentPair(segs, idxPrev, idx, mergedLeft);
                    mergedLeft.Dispose();
                    ConsiderFullList(candList);
                }
            }

            // Candidate C: Merge [sliver + next] into a single primitive or Bezier (when joint between sliver & next is not an intentional sharp corner)
            if (idxNext >= 0 && idxNext < n && (!IsSharpCorner(segs[idx], segs[idxNext], minKinkAngleDeg) || (!isClosed && idx == 0)))
            {
                Curve mergedRight = TryFitPairToSingleSegment(
                    segs[idx], segs[idxNext], distTol, lineTol, fitDegrees, convertToNonrational, docAbsTol);
                if (mergedRight != null)
                {
                    var candList = CloneReplacingAdjacentPair(segs, idx, idxNext, mergedRight);
                    mergedRight.Dispose();
                    ConsiderFullList(candList);
                }
            }

            if (bestList == null)
                return false;

            CurveConvertUtils.DisposeAll(segs);
            segs.AddRange(bestList);
            bestList.Clear();
            return true;
        }

        private static List<Curve> ExtractEditableSegments(Curve crv)
        {
            if (crv is PolyCurve pc)
            {
                var raw = CurveConvertUtils.CollectUnnestedSegments(pc);
                var expanded = new List<Curve>(raw.Count);
                for (int i = 0; i < raw.Count; i++)
                {
                    if (raw[i] is PolylineCurve subPlc && subPlc.PointCount >= 3)
                    {
                        for (int k = 0; k < subPlc.PointCount - 1; k++)
                        {
                            Point3d p0 = subPlc.Point(k);
                            Point3d p1 = subPlc.Point(k + 1);
                            if (p0.DistanceTo(p1) > RhinoMath.ZeroTolerance)
                                expanded.Add(new LineCurve(p0, p1));
                        }
                        raw[i].Dispose();
                    }
                    else
                    {
                        expanded.Add(raw[i]);
                    }
                }
                return expanded;
            }

            if (crv is PolylineCurve plc && plc.PointCount >= 3)
            {
                var list = new List<Curve>(plc.PointCount - 1);
                for (int k = 0; k < plc.PointCount - 1; k++)
                {
                    Point3d p0 = plc.Point(k);
                    Point3d p1 = plc.Point(k + 1);
                    if (p0.DistanceTo(p1) > RhinoMath.ZeroTolerance)
                        list.Add(new LineCurve(p0, p1));
                }
                return list;
            }

            return null;
        }

        private static bool IsSharpCorner(Curve segA, Curve segB, double minKinkAngleDeg)
        {
            if (segA == null || segB == null || minKinkAngleDeg <= 0.0)
                return false;
            Vector3d tA = segA.TangentAtEnd;
            Vector3d tB = segB.TangentAtStart;
            if (tA.IsTiny() || tB.IsTiny())
                return true;
            return RhinoMath.ToDegrees(Vector3d.VectorAngle(tA, tB)) >= minKinkAngleDeg;
        }

        private static Curve TryFitPairToSingleSegment(
            Curve first,
            Curve second,
            double distTol,
            double lineTol,
            List<int> fitDegrees,
            bool convertToNonrational,
            double docAbsTol)
        {
            return TryFitBestSingleSegment(
                new List<Curve> { first, second }, 0, 2,
                distTol, lineTol, fitDegrees, convertToNonrational, docAbsTol);
        }

        private static Curve TryFitBestSingleSegment(
            IReadOnlyList<Curve> segs,
            int startIdx,
            int count,
            double distTol,
            double lineTol,
            List<int> fitDegrees,
            bool convertToNonrational,
            double docAbsTol)
        {
            var subPc = new PolyCurve();
            bool hasArcSegment = false;
            double arcCheckTol = Math.Max(docAbsTol, 1e-6);
            for (int i = 0; i < count; i++)
            {
                Curve s = segs[startIdx + i];
                if (s == null || !subPc.AppendSegment(s))
                {
                    subPc.Dispose();
                    return null;
                }
                if (s is ArcCurve || (!s.IsLinear(arcCheckTol) && s.IsArc(arcCheckTol)))
                    hasArcSegment = true;
            }

            try
            {
                // INVARIANT: Never read static ConvertToLineOptions (TolByRatio / ProcessArcs) from micro-sliver
                // absorption, and skip loose-distTol line collapse whenever any merged segment is already an arc
                // so Arc/Bezier fitting preserves curvature instead of flattening shallow arcs into lines.
                if (!hasArcSegment)
                {
                    double effLineTol = Math.Max(lineTol, distTol);
                    var lineRes = ConvertToLineLogic.GetLineCurve(
                        subPc,
                        Math.Min(docAbsTol, effLineTol),
                        overrideDevTol: effLineTol,
                        overrideMinLen: 0.0,
                        overrideTolByRatio: false,
                        overrideProcessArcs: false);
                    if (lineRes.lineCurve != null && lineRes.deviation <= distTol)
                        return lineRes.lineCurve;
                    lineRes.lineCurve?.Dispose();
                }

                // 2. Arc fit
                var arcRes = ConvertToArcLogic.GetArcCurve(
                    subPc,
                    docTol: Math.Min(Math.Max(1e-6, 0.1 * docAbsTol), Math.Max(1e-6, distTol)),
                    overrideDevTol: distTol,
                    overrideMinLen: 0.0,
                    bypassMaxRadius: true,
                    overrideTanTol: 35.0,
                    overrideTolByRatio: false);
                if (arcRes.arcCurve != null && arcRes.deviation <= distTol)
                    return arcRes.arcCurve;
                arcRes.arcCurve?.Dispose();

                // 3. Bezier fit (preserving outer endpoints and tangents of the pair)
                using (NurbsCurve subNc = subPc.ToNurbsCurve())
                {
                    if (subNc != null)
                    {
                        var bezRes = ConvertToBezierLogic.TryConvert(
                            subNc, fitDegrees, true, distTol,
                            KnotRemovalUtils.PreserveEndType.Tangency, convertToNonrational,
                            true, true, true, true, true, false);
                        if (bezRes.Bezier != null && bezRes.Deviation <= distTol)
                            return bezRes.Bezier;
                        bezRes.Bezier?.Dispose();
                    }
                }

                return null;
            }
            finally
            {
                subPc.Dispose();
            }
        }

        private static PolyCurve BuildCandidatePoly(
            IReadOnlyList<Curve> segs,
            int replaceStart,
            int removeCount,
            IReadOnlyList<Curve> replacements,
            bool isClosed,
            double docAbsTol)
        {
            var list = new List<Curve>(segs.Count - removeCount + replacements.Count);
            for (int i = 0; i < replaceStart; i++) list.Add(segs[i]);
            for (int i = 0; i < replacements.Count; i++) list.Add(replacements[i]);
            for (int i = replaceStart + removeCount; i < segs.Count; i++) list.Add(segs[i]);
            return CurveConvertUtils.BuildFlatPolyCurve(list, isClosed, Math.Max(docAbsTol * 2.1, 1e-5));
        }

        private static List<Curve> CloneReplacingBridge(
            IReadOnlyList<Curve> segs,
            int idxPrev,
            int idxSliver,
            int idxNext,
            Curve newPrev,
            Curve newNext)
        {
            var outList = new List<Curve>(segs.Count - 1);
            for (int i = 0; i < segs.Count; i++)
            {
                if (i == idxSliver) continue;
                if (i == idxPrev) outList.Add(newPrev.DuplicateCurve());
                else if (i == idxNext) outList.Add(newNext.DuplicateCurve());
                else outList.Add(segs[i].DuplicateCurve());
            }
            return outList;
        }

        private static List<Curve> CloneReplacingAdjacentPair(
            IReadOnlyList<Curve> segs,
            int firstIdx,
            int secondIdx,
            Curve merged)
        {
            var outList = new List<Curve>(segs.Count - 1);
            for (int i = 0; i < segs.Count; i++)
            {
                if (i == secondIdx) continue;
                if (i == firstIdx) outList.Add(merged.DuplicateCurve());
                else outList.Add(segs[i].DuplicateCurve());
            }
            return outList;
        }
    }

    // ==============================================================================
    // STRICT 3D PLANARITY LOCK ON ARBITRARY TILTED PLANES
    // ==============================================================================

    public static class PlanarityLockUtils
    {
        /// <summary>
        /// Extracts an exact plane only when crv is non-collinear and planar within RhinoMath.ZeroTolerance.
        /// </summary>
        public static bool TryGetStrictPlane(Curve crv, out Plane plane)
        {
            plane = Plane.Unset;
            if (crv == null || crv.IsLinear(1e-6))
                return false;

            if (!crv.TryGetPlane(out plane, RhinoMath.ZeroTolerance) || !plane.IsValid)
            {
                plane = Plane.Unset;
                return false;
            }

            return IsCurveWithinPlane(crv, plane, RhinoMath.ZeroTolerance);
        }

        /// <summary>
        /// Extracts a shared plane when two curves (or a curve list) lie strictly in the same 3D plane
        /// within RhinoMath.ZeroTolerance and are not mutually collinear.
        /// </summary>
        public static bool TryGetSharedStrictPlane(Curve crvA, Curve crvB, out Plane sharedPlane)
        {
            sharedPlane = Plane.Unset;
            if (crvA == null || crvB == null)
                return false;

            if (TryGetStrictPlane(crvA, out Plane pA))
            {
                if (IsCurveWithinPlane(crvB, pA, RhinoMath.ZeroTolerance))
                {
                    sharedPlane = pA;
                    return true;
                }
                return false;
            }

            if (TryGetStrictPlane(crvB, out Plane pB))
            {
                if (IsCurveWithinPlane(crvA, pB, RhinoMath.ZeroTolerance))
                {
                    sharedPlane = pB;
                    return true;
                }
                return false;
            }

            // Both crvA and crvB are linear: check if they form a unique coplanar pair
            Vector3d dA = crvA.PointAtEnd - crvA.PointAtStart;
            Vector3d dB = crvB.PointAtEnd - crvB.PointAtStart;
            if (!dA.Unitize() || !dB.Unitize())
                return false;

            Vector3d n = Vector3d.CrossProduct(dA, dB);
            if (n.Length <= 1e-6)
            {
                Vector3d span = crvB.PointAtStart - crvA.PointAtStart;
                span -= (span * dA) * dA;
                if (span.Length <= 1e-6)
                    return false; // Collinear lines do not define a unique plane
                var candParallel = new Plane(crvA.PointAtStart, dA, span);
                if (candParallel.IsValid && IsCurveWithinPlane(crvB, candParallel, RhinoMath.ZeroTolerance))
                {
                    sharedPlane = candParallel;
                    return true;
                }
                return false;
            }

            var cand = new Plane(crvA.PointAtStart, dA, dB);
            if (cand.IsValid &&
                IsCurveWithinPlane(crvA, cand, RhinoMath.ZeroTolerance) &&
                IsCurveWithinPlane(crvB, cand, RhinoMath.ZeroTolerance))
            {
                sharedPlane = cand;
                return true;
            }

            return false;
        }

        public static bool TryGetGroupStrictPlane(IReadOnlyList<Curve> curves, out Plane sharedPlane)
        {
            sharedPlane = Plane.Unset;
            if (curves == null || curves.Count == 0)
                return false;

            if (curves.Count == 1)
                return TryGetStrictPlane(curves[0], out sharedPlane);

            Plane candidate = Plane.Unset;
            for (int i = 0; i < curves.Count; i++)
            {
                if (TryGetStrictPlane(curves[i], out candidate))
                    break;
            }

            if (!candidate.IsValid)
            {
                for (int i = 0; i < curves.Count && !candidate.IsValid; i++)
                {
                    for (int j = i + 1; j < curves.Count; j++)
                    {
                        if (TryGetSharedStrictPlane(curves[i], curves[j], out candidate))
                            break;
                    }
                }
            }

            if (!candidate.IsValid)
                return false;

            for (int i = 0; i < curves.Count; i++)
            {
                if (curves[i] != null && !IsCurveWithinPlane(curves[i], candidate, RhinoMath.ZeroTolerance))
                    return false;
            }

            sharedPlane = candidate;
            return true;
        }

        private static bool IsCurveWithinPlane(Curve crv, Plane plane, double tol)
        {
            if (crv == null || !plane.IsValid)
                return false;

            if (crv is LineCurve lc)
            {
                return Math.Abs(plane.DistanceTo(lc.PointAtStart)) <= tol &&
                       Math.Abs(plane.DistanceTo(lc.PointAtEnd)) <= tol;
            }

            if (crv is PolylineCurve plc)
            {
                for (int i = 0; i < plc.PointCount; i++)
                {
                    if (Math.Abs(plane.DistanceTo(plc.Point(i))) > tol)
                        return false;
                }
                return true;
            }

            if (crv is PolyCurve pc)
            {
                for (int i = 0; i < pc.SegmentCount; i++)
                {
                    if (!IsCurveWithinPlane(pc.SegmentCurve(i), plane, tol))
                        return false;
                }
                return true;
            }

            if (crv is NurbsCurve nc)
            {
                for (int i = 0; i < nc.Points.Count; i++)
                {
                    if (Math.Abs(plane.DistanceTo(nc.Points[i].Location)) > tol)
                        return false;
                }
                return true;
            }

            Interval dom = crv.Domain;
            for (int i = 0; i <= 8; i++)
            {
                if (Math.Abs(plane.DistanceTo(crv.PointAt(dom.ParameterAt(i / 8.0)))) > tol)
                    return false;
            }
            return true;
        }

        /// <summary>
        /// Projects a Curve (preserving LineCurve, PolylineCurve, ArcCurve, NurbsCurve, and PolyCurve types)
        /// strictly onto plane so zero out-of-plane floating-point drift remains.
        /// </summary>
        public static Curve EnforceStrictPlanarity(Curve crv, Plane plane)
        {
            if (crv == null || !plane.IsValid)
                return crv;

            // Fast check: if already 0.0 out-of-plane to machine precision, return untouched
            if (IsCurveWithinPlane(crv, plane, 1e-14))
                return crv;

            Curve projected = ProjectCurveToPlaneCore(crv, plane);
            if (projected != null && projected.IsValid)
            {
                if (!ReferenceEquals(projected, crv))
                    crv.Dispose();
                return projected;
            }

            if (!ReferenceEquals(projected, crv))
                projected?.Dispose();
            return crv;
        }

        public static void ProjectNurbsInPlace(NurbsCurve nc, Plane plane)
        {
            if (nc == null || !plane.IsValid) return;

            if (nc.IsPeriodic)
            {
                int m = nc.Points.Count - nc.Degree;
                for (int i = 0; i < m; i++)
                {
                    Point3d p = plane.ClosestPoint(nc.Points[i].Location);
                    nc.Points.SetPoint(i, p, nc.Points.GetWeight(i));
                }
                for (int j = 0; j < nc.Degree; j++)
                {
                    nc.Points.SetPoint(m + j, nc.Points[j].Location, nc.Points.GetWeight(j));
                }
                return;
            }

            for (int i = 0; i < nc.Points.Count; i++)
            {
                Point3d loc = nc.Points[i].Location;
                Point3d proj = plane.ClosestPoint(loc);
                if (loc != proj)
                    nc.Points.SetPoint(i, proj, nc.Points.GetWeight(i));
            }
        }

        private static Curve ProjectCurveToPlaneCore(Curve crv, Plane plane)
        {
            if (crv is LineCurve lc)
            {
                return new LineCurve(
                    plane.ClosestPoint(lc.PointAtStart),
                    plane.ClosestPoint(lc.PointAtEnd));
            }

            if (crv is PolylineCurve plc)
            {
                var pts = new Point3d[plc.PointCount];
                for (int i = 0; i < pts.Length; i++)
                    pts[i] = plane.ClosestPoint(plc.Point(i));
                if (plc.IsClosed && pts.Length >= 2)
                    pts[pts.Length - 1] = pts[0];
                return new PolylineCurve(pts);
            }

            if (crv is ArcCurve ac)
            {
                if (ac.IsClosed)
                {
                    Circle cir = ac.Arc.IsCircle ? new Circle(ac.Arc.Plane, ac.Radius) : new Circle(ac.Arc.Plane, ac.Radius);
                    Point3d cProj = plane.ClosestPoint(cir.Center);
                    Vector3d xProj = cir.Plane.XAxis - (cir.Plane.XAxis * plane.ZAxis) * plane.ZAxis;
                    Vector3d yProj = cir.Plane.YAxis - (cir.Plane.YAxis * plane.ZAxis) * plane.ZAxis;
                    if (xProj.Unitize() && yProj.Unitize())
                    {
                        var pCir = new Plane(cProj, xProj, yProj);
                        return new ArcCurve(new Circle(pCir, ac.Radius));
                    }
                }
                else
                {
                    Arc a = ac.Arc;
                    Point3d p0 = plane.ClosestPoint(ac.PointAtStart);
                    Point3d pm = plane.ClosestPoint(a.MidPoint);
                    Point3d p1 = plane.ClosestPoint(ac.PointAtEnd);
                    Arc projArc = new Arc(p0, pm, p1);
                    if (projArc.IsValid)
                        return new ArcCurve(projArc);
                }
                return ac.DuplicateCurve();
            }

            if (crv is NurbsCurve nc)
            {
                NurbsCurve dup = (NurbsCurve)nc.DuplicateCurve();
                ProjectNurbsInPlace(dup, plane);
                return dup;
            }

            if (crv is PolyCurve pc)
            {
                List<Curve> leaves = CurveConvertUtils.CollectUnnestedSegments(pc);
                var projSegs = new List<Curve>(leaves.Count);
                try
                {
                    for (int i = 0; i < leaves.Count; i++)
                    {
                        Curve ps = ProjectCurveToPlaneCore(leaves[i], plane) ?? leaves[i].DuplicateCurve();
                        projSegs.Add(ps);
                    }

                    // Ensure adjacent segment endpoints share the exact same projected Point3d bit-for-bit
                    for (int i = 1; i < projSegs.Count; i++)
                    {
                        Point3d shared = projSegs[i - 1].PointAtEnd;
                        if (projSegs[i].PointAtStart.DistanceTo(shared) <= 1e-6)
                            projSegs[i].SetStartPoint(shared);
                    }
                    if (pc.IsClosed && projSegs.Count >= 2)
                    {
                        Point3d seam = projSegs[0].PointAtStart;
                        if (projSegs[projSegs.Count - 1].PointAtEnd.DistanceTo(seam) <= 1e-6)
                            projSegs[projSegs.Count - 1].SetEndPoint(seam);
                    }

                    double docTol = CurveConvertUtils.GetDocAbsTol(RhinoDoc.ActiveDoc);
                    return CurveConvertUtils.BuildFlatPolyCurve(projSegs, pc.IsClosed, Math.Max(docTol * 2.1, 1e-5));
                }
                finally
                {
                    CurveConvertUtils.DisposeAll(leaves);
                    CurveConvertUtils.DisposeAll(projSegs);
                }
            }

            return crv.DuplicateCurve();
        }
    }
}
