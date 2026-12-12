using System;
using System.Collections.Generic;
using Rhino;
using Rhino.Geometry;

namespace CADacombs.Core.Curves
{
    public static class PolyCurveSmoothingSolver
    {
        private sealed class WorkingSegment
        {
            public Curve Curve;
            public int SourcePolylineGroupId; // >= 0 when expanded from a child PolylineCurve; -1 otherwise
        }

        private enum CarrierKind
        {
            None,
            Line,
            Arc,
            Nurbs
        }

        private sealed class PlanarCarrier : IDisposable
        {
            public CarrierKind Kind;
            public bool IsPrevSide; // true = trimmed at T1 (into arc); false = trimmed at T0 (out of arc)
            public Curve OrigCurve;

            // Line carrier data (3D + 2D in workPlane)
            public Line OrigLine3d;
            public Point3d Anchor3d; // Fixed outer endpoint (StartPoint for prev, EndPoint for next)
            public Vector3d ForwardDir3d;
            public double LineX0, LineY0;
            public double DirX, DirY;
            public double LeftNormX, LeftNormY; // Z x ForwardDir in 2D = (-DirY, DirX)
            public double OrigLength;

            // Arc carrier data (3D + 2D in workPlane)
            public Arc OrigArc3d;
            public Point3d FixedEndPt3d;
            public Vector3d FixedIntoTangent3d; // Tangent pointing from FixedEndPt into the arc
            public double ArcCenterX, ArcCenterY;
            public double ArcRadius;
            public int ArcTurnSign; // +1 = CCW in workPlane, -1 = CW in workPlane

            // NURBS carrier data (smooth probe extension)
            public NurbsCurve OrigNurbs;
            public bool OwnsOrigNurbs;
            public NurbsCurve ProbeExt;
            public BoundingBox RefBounds;
            public double InitParam;

            public void Dispose()
            {
                ProbeExt?.Dispose();
                ProbeExt = null;
                if (OwnsOrigNurbs)
                {
                    OrigNurbs?.Dispose();
                }
                OrigNurbs = null;
            }
        }

        // ==============================================================================
        // BACKWARD-COMPATIBLE OVERLOAD (DEFAULTS TO 0.2.12-alpha PRIMITIVE MODES)
        // ==============================================================================

        public static Curve Solve(
            PolyCurve polyCurve,
            int continuityMode, // 0 = G1, 1 = G2WithG1Fallback, 2 = G2Only
            double minKinkAngle,
            double skipAngleTolDeg,
            double skipCurvTolPct,
            double devTol,
            bool skipIfAlreadyAtContinuity,
            bool limitCrvDev,
            bool debug = false)
        {
            return Solve(
                polyCurve,
                continuityMode: continuityMode,
                minKinkAngle: minKinkAngle,
                skipAngleTolDeg: skipAngleTolDeg,
                skipCurvTolPct: skipCurvTolPct,
                devTol: devTol,
                skipIfAlreadyAtContinuity: skipIfAlreadyAtContinuity,
                limitCrvDev: limitCrvDev,
                lineMode: 1,                  // Keep as line
                arcMode: 1,                   // Keep as arc
                nurbsMode: 2,                 // Deform NURBS
                incrAsNeeded: 0,              // Increase degree as needed
                preventExtraInflections: true,
                preserveInternalContinuity: true,
                maxInternalContinuity: 2,
                preserveOpenEnds: 2,          // Preserve Tangency on open polycurve ends
                posTol: RhinoMath.ZeroTolerance,
                globalRefCurve: null,
                globalDevTol: double.MaxValue,
                debug: debug);
        }

        // ==============================================================================
        // PRIMARY POLYMORPHIC SOLVER ENTRY POINTS (G1 / G2 / G3 + MULTI-CURVE CHAINS)
        // continuityMode:
        //   0 = G1 only
        //   1 = G2 w/ G1 fallback
        //   2 = G2 only
        //   3 = G3 w/ G2, G1 fallback
        //   4 = G3 only
        // preserveOpenEnds:
        //   0 = None, 1 = Position, 2 = Tangency, 3 = Curvature (G2), 4 = G3
        // ==============================================================================

        public static Curve Solve(
            PolyCurve polyCurve,
            int continuityMode,
            double minKinkAngle,
            double skipAngleTolDeg,
            double skipCurvTolPct,
            double devTol,
            bool skipIfAlreadyAtContinuity,
            bool limitCrvDev,
            int lineMode,       // 0 = Lock, 1 = KeepAsLine, 2 = ConvertToNURBS
            int arcMode,        // 0 = Lock, 1 = KeepAsArc,  2 = ConvertToNURBS
            int nurbsMode,      // 0 = Lock, 1 = ExtendTrim, 2 = Deform
            int incrAsNeeded,   // 0 = Deg,  1 = SpanCt,     2 = None
            bool preventExtraInflections,
            bool preserveInternalContinuity,
            int maxInternalContinuity = 2,
            int preserveOpenEnds = 2,
            double posTol = -1.0,
            Curve globalRefCurve = null,
            double globalDevTol = double.MaxValue,
            bool debug = false)
        {
            if (polyCurve == null) return null;

            if (!TryExtractWorkingSegments(polyCurve, out List<WorkingSegment> workList) || workList.Count < 2)
            {
                if (workList != null)
                {
                    foreach (var ws in workList) ws?.Curve?.Dispose();
                }
                return polyCurve;
            }

            double docTol = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelAbsoluteTolerance : 1e-3;
            if (docTol <= RhinoMath.ZeroTolerance) docTol = 1e-3;

            int n = workList.Count;
            bool isClosed = polyCurve.IsClosed &&
                            workList[n - 1].Curve.PointAtEnd.DistanceTo(workList[0].Curve.PointAtStart) <= Math.Max(docTol * 2.1, 1e-4);

            bool hasStrictPlane = PlanarityLockUtils.TryGetStrictPlane(polyCurve, out Plane strictPlane);

            using (Curve origPolySnapshot = polyCurve.DuplicateCurve())
            {
                Curve solved = SolveWorkingListCore(
                    workList, isClosed, forceAssembleEvenIfUnchanged: false,
                    hasStrictPlane, strictPlane, origPolySnapshot,
                    continuityMode, minKinkAngle, skipAngleTolDeg, skipCurvTolPct,
                    devTol, skipIfAlreadyAtContinuity, limitCrvDev,
                    lineMode, arcMode, nurbsMode, incrAsNeeded,
                    preventExtraInflections, preserveInternalContinuity, maxInternalContinuity,
                    preserveOpenEnds, posTol, globalRefCurve, globalDevTol, debug,
                    out bool modified);

                if (!modified || solved == null)
                {
                    solved?.Dispose();
                    return polyCurve;
                }

                return solved;
            }
        }

        /// <summary>
        /// Solves joint smoothing across an ordered chain of segments (supporting multi-curve selection,
        /// micro-gap closure, single closed curves split at their seam, and strict 3D planarity locking).
        /// </summary>
        public static (Curve Result, bool Modified) SolveSegmentChain(
            IReadOnlyList<Curve> rawSegments,
            bool isClosedLoop,
            bool forceAssembleResult,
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
            int maxInternalContinuity = 2,
            int preserveOpenEnds = 2,
            double posTol = -1.0,
            bool debug = false)
        {
            if (rawSegments == null || rawSegments.Count == 0)
                return (null, false);

            if (!TryExtractWorkingSegmentsFromList(rawSegments, out List<WorkingSegment> workList) || workList.Count < 2)
            {
                if (workList != null)
                {
                    foreach (var ws in workList) ws?.Curve?.Dispose();
                }
                return (rawSegments.Count == 1 ? rawSegments[0]?.DuplicateCurve() : null, false);
            }

            bool hasStrictPlane = PlanarityLockUtils.TryGetGroupStrictPlane(rawSegments, out Plane strictPlane);

            Curve solved = SolveWorkingListCore(
                workList, isClosedLoop, forceAssembleResult,
                hasStrictPlane, strictPlane, origPolySnapshot: null,
                continuityMode, minKinkAngle, skipAngleTolDeg, skipCurvTolPct,
                devTol, skipIfAlreadyAtContinuity, limitCrvDev,
                lineMode, arcMode, nurbsMode, incrAsNeeded,
                preventExtraInflections, preserveInternalContinuity, maxInternalContinuity,
                preserveOpenEnds, posTol, globalRefCurve: null, globalDevTol: double.MaxValue, debug: debug,
                out bool modified);

            return (solved, modified);
        }

        private static Curve SolveWorkingListCore(
            List<WorkingSegment> workList,
            bool isClosed,
            bool forceAssembleEvenIfUnchanged,
            bool hasStrictPlane,
            Plane strictPlane,
            Curve origPolySnapshot,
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
            bool debug,
            out bool wasModified)
        {
            wasModified = false;
            double docTol = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelAbsoluteTolerance : 1e-3;
            if (docTol <= RhinoMath.ZeroTolerance) docTol = 1e-3;

            double effPosTol = posTol > 0.0 ? posTol : RhinoMath.ZeroTolerance;
            double effAngleTolDeg = skipAngleTolDeg > 0.0 ? skipAngleTolDeg : MatchCrvOptions.DefaultAngleTolDeg;
            double effAngleTolRad = Math.Max(RhinoMath.ToRadians(effAngleTolDeg), RhinoMath.SqrtEpsilon);
            double effCurvTolPct = skipCurvTolPct > 0.0 ? skipCurvTolPct : MatchCrvOptions.DefaultCurvatureMagTolPct;
            double currentDevTol = (limitCrvDev && devTol > 0.0) ? devTol : double.MaxValue;

            List<Curve> origSegs = null;

            try
            {
                int n = workList.Count;
                origSegs = new List<Curve>(n);
                for (int i = 0; i < n; i++)
                    origSegs.Add(workList[i].Curve.DuplicateCurve());

                int jointCount = isClosed ? n : n - 1;
                bool[] origIsKink = new bool[jointCount];
                bool[] origUnresolvable = new bool[jointCount];
                double[] initJointAngleDeg = new double[jointCount];

                NurbsCurve refNurbs = null;
                bool ownsRefNurbs = false;
                if (globalRefCurve != null)
                {
                    refNurbs = globalRefCurve as NurbsCurve ?? globalRefCurve.ToNurbsCurve();
                    ownsRefNurbs = refNurbs != null && !ReferenceEquals(refNurbs, globalRefCurve);
                }

                try
                {
                    double[] refSpans = refNurbs?.SpanVector();

                    for (int j = 0; j < jointCount; j++)
                    {
                        CurveProgressScope.ThrowIfAborted();
                        CurveProgressScope.Report(0.05 * (j / (double)Math.Max(1, jointCount)));
                        int idxA = j;
                        int idxB = isClosed ? (j + 1) % n : j + 1;

                        var vA = ContinuityUtils.GetContinuityVectorsAt(workList[idxA].Curve, workList[idxA].Curve.Domain.T1, CurveEvaluationSide.Below);
                        var vB = ContinuityUtils.GetContinuityVectorsAt(workList[idxB].Curve, workList[idxB].Curve.Domain.T0, CurveEvaluationSide.Above);

                        if (vA.Tangent.IsTiny() || vB.Tangent.IsTiny())
                        {
                            origUnresolvable[j] = true;
                            continue;
                        }

                        double angleDeg = RhinoMath.ToDegrees(Vector3d.VectorAngle(vA.Tangent, vB.Tangent));
                        initJointAngleDeg[j] = angleDeg;

                        if (angleDeg >= minKinkAngle)
                        {
                            bool isTrueDesignKink = true;

                            if (refNurbs != null && angleDeg < 60.0)
                            {
                                Point3d jointPt = 0.5 * (vA.Pt + vB.Pt);
                                double minAdjLen = Math.Min(workList[idxA].Curve.GetLength(), workList[idxB].Curve.GetLength());
                                double baseRad = Math.Max(docTol * 10.0, globalDevTol < double.MaxValue ? 1.5 * globalDevTol : docTol * 10.0);
                                double searchRad = Math.Min(0.35 * minAdjLen, baseRad);

                                if (refNurbs.ClosestPoint(jointPt, out double tNear) &&
                                    jointPt.DistanceTo(refNurbs.PointAt(tNear)) <= searchRad)
                                {
                                    double maxRefKinkDeg = 0.0;

                                    if (refSpans != null && refSpans.Length > 2)
                                    {
                                        for (int k = 1; k < refSpans.Length - 1; k++)
                                        {
                                            double tk = refSpans[k];
                                            if (jointPt.DistanceTo(refNurbs.PointAt(tk)) <= searchRad)
                                            {
                                                var rvA = ContinuityUtils.GetContinuityVectorsAt(refNurbs, tk, CurveEvaluationSide.Below);
                                                var rvB = ContinuityUtils.GetContinuityVectorsAt(refNurbs, tk, CurveEvaluationSide.Above);
                                                if (!rvA.Tangent.IsTiny() && !rvB.Tangent.IsTiny())
                                                {
                                                    double rk = RhinoMath.ToDegrees(Vector3d.VectorAngle(rvA.Tangent, rvB.Tangent));
                                                    if (rk > maxRefKinkDeg) maxRefKinkDeg = rk;
                                                }
                                            }
                                        }
                                    }

                                    if (refNurbs.IsClosed && jointPt.DistanceTo(refNurbs.PointAtStart) <= searchRad)
                                    {
                                        var rvA = ContinuityUtils.GetContinuityVectorsAt(refNurbs, refNurbs.Domain.T1, CurveEvaluationSide.Below);
                                        var rvB = ContinuityUtils.GetContinuityVectorsAt(refNurbs, refNurbs.Domain.T0, CurveEvaluationSide.Above);
                                        if (!rvA.Tangent.IsTiny() && !rvB.Tangent.IsTiny())
                                        {
                                            double rk = RhinoMath.ToDegrees(Vector3d.VectorAngle(rvA.Tangent, rvB.Tangent));
                                            if (rk > maxRefKinkDeg) maxRefKinkDeg = rk;
                                        }
                                    }

                                    isTrueDesignKink = maxRefKinkDeg >= minKinkAngle;
                                }
                            }

                            origIsKink[j] = isTrueDesignKink;
                        }
                    }
                }
                finally
                {
                    if (ownsRefNurbs) refNurbs.Dispose();
                }

                bool tryG3 = continuityMode == 3 || continuityMode == 4;
                bool tryG2 = continuityMode == 1 || continuityMode == 2 || continuityMode == 3;
                bool tryG1 = continuityMode == 0 || continuityMode == 1 || continuityMode == 3;
                bool anyReplaced = false;

                // ----------------------------------------------------------------------
                // PASS 1: Coupled 3-Segment Analytical Arc Refilleting (ArcMode == 1)
                // ----------------------------------------------------------------------
                var deferredArcIndices = new List<int>();
                if (arcMode == 1 && n >= 3 && tryG1)
                {
                    for (int s = 0; s < n; s++)
                    {
                        CurveProgressScope.ThrowIfAborted();
                        CurveProgressScope.Report(0.05 + 0.20 * (s / (double)Math.Max(1, n)));
                        int jLeft = GetLeftJoint(s, n, isClosed);
                        int jRight = GetRightJoint(s, n, isClosed);
                        if (jLeft < 0 || jRight < 0 || jLeft == jRight) continue;
                        if (origUnresolvable[jLeft] || origUnresolvable[jRight]) continue;
                        if (origIsKink[jLeft] || origIsKink[jRight]) continue;

                        Arc segArc;
                        if (!TryGetOrientedArc(workList[s].Curve, out segArc))
                            continue;

                        int idxPrev = isClosed ? (s - 1 + n) % n : s - 1;
                        int idxNext = isClosed ? (s + 1) % n : s + 1;
                        if (idxPrev == idxNext) continue;

                        if ((tryG2 || tryG3) &&
                            CanNeighborReachArcG2(workList[idxPrev].Curve, true, segArc, lineMode, arcMode, nurbsMode, effPosTol, effCurvTolPct) &&
                            CanNeighborReachArcG2(workList[idxNext].Curve, false, segArc, lineMode, arcMode, nurbsMode, effPosTol, effCurvTolPct))
                        {
                            deferredArcIndices.Add(s);
                            continue;
                        }

                        if (TryRefilletArcTriplet(
                            workList, idxPrev, s, idxNext, jLeft, jRight,
                            n, isClosed, origIsKink, minKinkAngle,
                            lineMode, arcMode, nurbsMode,
                            skipIfAlreadyAtContinuity,
                            effPosTol, effAngleTolDeg, effAngleTolRad, effCurvTolPct,
                            currentDevTol, origPolySnapshot, origSegs,
                            globalRefCurve, globalDevTol, debug))
                        {
                            anyReplaced = true;
                        }
                    }
                }

                // ----------------------------------------------------------------------
                // PASS 2: Polymorphic Pairwise Joint Smoothing (G3 -> G2 -> G1)
                // ----------------------------------------------------------------------
                for (int j = 0; j < jointCount; j++)
                {
                    CurveProgressScope.ThrowIfAborted();
                    CurveProgressScope.Report(0.25 + 0.65 * (j / (double)Math.Max(1, jointCount)));
                    int idxA = j;
                    int idxB = isClosed ? (j + 1) % n : j + 1;
                    int jointLabel = j + 1;

                    if (origUnresolvable[j])
                    {
                        if (debug) RhinoApp.WriteLine($"Skipping Joint {jointLabel}: Degenerate zero-length tangent.");
                        continue;
                    }

                    if (origIsKink[j])
                    {
                        if (debug) RhinoApp.WriteLine($"Skipping Joint {jointLabel}: Intentional design kink (>= {minKinkAngle}°).");
                        continue;
                    }

                    Curve segA = workList[idxA].Curve;
                    Curve segB = workList[idxB].Curve;

                    bool canModA = IsSegmentUnlocked(segA, lineMode, arcMode, nurbsMode);
                    bool canModB = IsSegmentUnlocked(segB, lineMode, arcMode, nurbsMode);

                    if (!canModA && !canModB)
                    {
                        if (debug) RhinoApp.WriteLine($"Skipping Joint {jointLabel}: Both segments are locked.");
                        continue;
                    }

                    var vA = ContinuityUtils.GetContinuityVectorsAt(segA, segA.Domain.T1, CurveEvaluationSide.Below);
                    var vB = ContinuityUtils.GetContinuityVectorsAt(segB, segB.Domain.T0, CurveEvaluationSide.Above);
                    if (vA.Tangent.IsTiny() || vB.Tangent.IsTiny()) continue;

                    double curAngleDeg = RhinoMath.ToDegrees(Vector3d.VectorAngle(vA.Tangent, vB.Tangent));
                    double maxAllowedAngleDeg = origIsKink[j]
                        ? minKinkAngle
                        : Math.Max(minKinkAngle, initJointAngleDeg[j] + 1.0);
                    if (curAngleDeg >= maxAllowedAngleDeg)
                    {
                        if (debug) RhinoApp.WriteLine($"Skipping Joint {jointLabel}: Current angle ({curAngleDeg:F3}°) >= MaxAllowed ({maxAllowedAngleDeg:F3}°).");
                        continue;
                    }

                    int currentCont = -1;
                    if (skipIfAlreadyAtContinuity)
                    {
                        int? perfectLevel = ContinuityUtils.GetContinuityLevel(
                            vB, vA, effPosTol, effAngleTolDeg, effAngleTolDeg, effCurvTolPct);
                        currentCont = perfectLevel ?? -1;
                    }

                    int presA = GetOppositeEndPreservation(
                        workList, idxA, true, n, isClosed, origIsKink,
                        preserveOpenEnds, effPosTol, effAngleTolDeg, effCurvTolPct);
                    int presB = GetOppositeEndPreservation(
                        workList, idxB, false, n, isClosed, origIsKink,
                        preserveOpenEnds, effPosTol, effAngleTolDeg, effCurvTolPct);

                    bool resolved = false;

                    if (tryG3)
                    {
                        Curve g3A, g3B;
                        if (skipIfAlreadyAtContinuity && currentCont >= 3)
                        {
                            if (debug) RhinoApp.WriteLine($"Skipping Joint {jointLabel}: Already at G3 perfection.");
                            resolved = true;
                        }
                        else if (TrySolvePairwiseJoint(
                            workList, idxA, idxB, n, isClosed, origIsKink, minKinkAngle,
                            canModA, canModB, 3, presA, presB,
                            lineMode, arcMode, nurbsMode, incrAsNeeded,
                            currentDevTol, preventExtraInflections, preserveInternalContinuity, maxInternalContinuity,
                            effPosTol, effAngleTolDeg, effAngleTolRad, effCurvTolPct,
                            origPolySnapshot, origSegs, globalRefCurve, globalDevTol, debug,
                            out g3A, out g3B))
                        {
                            ApplyJointUpdate(workList, idxA, idxB, g3A, g3B);
                            anyReplaced = true;
                            resolved = true;
                            if (debug) RhinoApp.WriteLine($"Joint {jointLabel}: G3 smoothing successful.");
                        }
                    }

                    if (!resolved && tryG2)
                    {
                        Curve g2A, g2B;
                        if (skipIfAlreadyAtContinuity && currentCont >= 2)
                        {
                            if (debug) RhinoApp.WriteLine($"Skipping Joint {jointLabel}: Already at G2 perfection.");
                            resolved = true;
                        }
                        else if (TrySolvePairwiseJoint(
                            workList, idxA, idxB, n, isClosed, origIsKink, minKinkAngle,
                            canModA, canModB, 2, presA, presB,
                            lineMode, arcMode, nurbsMode, incrAsNeeded,
                            currentDevTol, preventExtraInflections, preserveInternalContinuity, maxInternalContinuity,
                            effPosTol, effAngleTolDeg, effAngleTolRad, effCurvTolPct,
                            origPolySnapshot, origSegs, globalRefCurve, globalDevTol, debug,
                            out g2A, out g2B))
                        {
                            ApplyJointUpdate(workList, idxA, idxB, g2A, g2B);
                            anyReplaced = true;
                            resolved = true;
                            if (debug) RhinoApp.WriteLine($"Joint {jointLabel}: G2 smoothing successful.");
                        }
                    }

                    if (!resolved && tryG1)
                    {
                        Curve g1A, g1B;
                        if (skipIfAlreadyAtContinuity && currentCont >= 1)
                        {
                            if (debug) RhinoApp.WriteLine($"Skipping Joint {jointLabel}: Already at G1 perfection.");
                            resolved = true;
                        }
                        else if (TrySolvePairwiseJoint(
                            workList, idxA, idxB, n, isClosed, origIsKink, minKinkAngle,
                            canModA, canModB, 1, presA, presB,
                            lineMode, arcMode, nurbsMode, incrAsNeeded,
                            currentDevTol, preventExtraInflections, preserveInternalContinuity, maxInternalContinuity,
                            effPosTol, effAngleTolDeg, effAngleTolRad, effCurvTolPct,
                            origPolySnapshot, origSegs, globalRefCurve, globalDevTol, debug,
                            out g1A, out g1B))
                        {
                            ApplyJointUpdate(workList, idxA, idxB, g1A, g1B);
                            anyReplaced = true;
                            resolved = true;
                            if (debug) RhinoApp.WriteLine($"Joint {jointLabel}: G1 smoothing successful.");
                        }
                    }

                    if (!resolved && debug)
                    {
                        RhinoApp.WriteLine($"Joint {jointLabel}: All pairwise smoothing attempts failed. Skipping.");
                    }
                }

                // ----------------------------------------------------------------------
                // PASS 3: Deferred Arc Refilleting Rescue (when G1 fallback is enabled)
                // ----------------------------------------------------------------------
                if (tryG1 && (tryG2 || tryG3) && arcMode == 1 && deferredArcIndices.Count > 0)
                {
                    int defIdx = 0;
                    foreach (int s in deferredArcIndices)
                    {
                        CurveProgressScope.ThrowIfAborted();
                        CurveProgressScope.Report(0.90 + 0.08 * (defIdx++ / (double)Math.Max(1, deferredArcIndices.Count)));
                        int jLeft = GetLeftJoint(s, n, isClosed);
                        int jRight = GetRightJoint(s, n, isClosed);
                        int idxPrev = isClosed ? (s - 1 + n) % n : s - 1;
                        int idxNext = isClosed ? (s + 1) % n : s + 1;

                        bool leftOk = CurveMatchMath.AreCurvesAtContinuity(
                            workList[idxPrev].Curve, true, workList[s].Curve, false, 1, effPosTol, effAngleTolDeg, effCurvTolPct);
                        bool rightOk = CurveMatchMath.AreCurvesAtContinuity(
                            workList[s].Curve, true, workList[idxNext].Curve, false, 1, effPosTol, effAngleTolDeg, effCurvTolPct);

                        if (!leftOk || !rightOk)
                        {
                            if (TryRefilletArcTriplet(
                                workList, idxPrev, s, idxNext, jLeft, jRight,
                                n, isClosed, origIsKink, minKinkAngle,
                                lineMode, arcMode, nurbsMode,
                                false,
                                effPosTol, effAngleTolDeg, effAngleTolRad, effCurvTolPct,
                                currentDevTol, origPolySnapshot, origSegs,
                                globalRefCurve, globalDevTol, debug))
                            {
                                anyReplaced = true;
                            }
                        }
                    }
                }

                if (!anyReplaced && !forceAssembleEvenIfUnchanged)
                    return null;

                Curve assembled = ReassemblePolyCurve(workList, isClosed, effPosTol, docTol);
                if (assembled == null || !assembled.IsValid)
                {
                    assembled?.Dispose();
                    return null;
                }

                if (hasStrictPlane)
                {
                    assembled = PlanarityLockUtils.EnforceStrictPlanarity(assembled, strictPlane);
                }

                CurveProgressScope.Report(1.0);
                wasModified = true;
                return assembled;
            }
            finally
            {
                if (workList != null)
                {
                    foreach (var ws in workList) ws?.Curve?.Dispose();
                }
                if (origSegs != null)
                {
                    foreach (var os in origSegs) os?.Dispose();
                }
            }
        }

        // ==============================================================================
        // SEGMENT EXTRACTION, PROVENANCE & DETERMINISTIC REASSEMBLY
        // ==============================================================================

        private static bool TryExtractWorkingSegments(PolyCurve polyCurve, out List<WorkingSegment> segments)
        {
            segments = new List<WorkingSegment>();
            PolyCurve flat = (PolyCurve)polyCurve.DuplicateCurve();
            if (flat == null) return false;

            try
            {
                flat.RemoveNesting();
                int count = flat.SegmentCount;
                if (count <= 0) return false;

                var rawList = new List<Curve>(count);
                try
                {
                    for (int i = 0; i < count; i++)
                    {
                        Curve s = flat.SegmentCurve(i)?.DuplicateCurve();
                        if (s == null || !s.IsValid)
                        {
                            s?.Dispose();
                            return false;
                        }
                        rawList.Add(s);
                    }
                    return TryExtractWorkingSegmentsFromList(rawList, out segments);
                }
                finally
                {
                    CurveConvertUtils.DisposeAll(rawList);
                }
            }
            finally
            {
                flat.Dispose();
            }
        }

        private static bool TryExtractWorkingSegmentsFromList(IReadOnlyList<Curve> rawSegments, out List<WorkingSegment> segments)
        {
            segments = new List<WorkingSegment>();
            if (rawSegments == null || rawSegments.Count == 0)
                return false;

            int nextPlGroup = 0;
            for (int i = 0; i < rawSegments.Count; i++)
            {
                Curve rawSeg = rawSegments[i];
                if (rawSeg == null || !rawSeg.IsValid)
                {
                    foreach (var ws in segments) ws.Curve?.Dispose();
                    segments.Clear();
                    return false;
                }

                if (rawSeg is PolylineCurve plc && plc.PointCount >= 3)
                {
                    int groupId = nextPlGroup++;
                    int ptCount = plc.PointCount;
                    for (int p = 0; p < ptCount - 1; p++)
                    {
                        Point3d p0 = plc.Point(p);
                        Point3d p1 = plc.Point(p + 1);
                        if (p0.DistanceTo(p1) <= RhinoMath.ZeroTolerance) continue;
                        segments.Add(new WorkingSegment
                        {
                            Curve = new LineCurve(p0, p1),
                            SourcePolylineGroupId = groupId
                        });
                    }
                }
                else
                {
                    Curve standaloneSeg = rawSeg.DuplicateCurve();
                    if (standaloneSeg == null || !standaloneSeg.IsValid)
                    {
                        standaloneSeg?.Dispose();
                        foreach (var ws in segments) ws.Curve?.Dispose();
                        segments.Clear();
                        return false;
                    }

                    segments.Add(new WorkingSegment
                    {
                        Curve = standaloneSeg,
                        SourcePolylineGroupId = -1
                    });
                }
            }

            return segments.Count > 0;
        }

        private static Curve ReassemblePolyCurve(List<WorkingSegment> workList, bool isClosed, double effPosTol, double docTol)
        {
            var finalSegs = new List<Curve>(workList.Count);
            try
            {
                int i = 0;
                while (i < workList.Count)
                {
                    int grp = workList[i].SourcePolylineGroupId;
                    if (grp >= 0 && workList[i].Curve is LineCurve firstLc)
                    {
                        var pts = new List<Point3d> { firstLc.PointAtStart, firstLc.PointAtEnd };
                        int j = i + 1;
                        while (j < workList.Count &&
                               workList[j].SourcePolylineGroupId == grp &&
                               workList[j].Curve is LineCurve nextLc &&
                               pts[pts.Count - 1].DistanceTo(nextLc.PointAtStart) <= Math.Max(effPosTol * 10.0, 1e-6))
                        {
                            pts.Add(nextLc.PointAtEnd);
                            j++;
                        }

                        if (pts.Count == 2)
                            finalSegs.Add(new LineCurve(pts[0], pts[1]));
                        else
                            finalSegs.Add(new PolylineCurve(pts));

                        i = j;
                    }
                    else
                    {
                        finalSegs.Add(workList[i].Curve.DuplicateCurve());
                        i++;
                    }
                }

                if (finalSegs.Count == 0) return null;
                if (finalSegs.Count == 1)
                {
                    Curve single = finalSegs[0];
                    finalSegs.Clear();
                    return single;
                }

                var pc = new PolyCurve();
                bool allAppended = true;
                for (int k = 0; k < finalSegs.Count; k++)
                {
                    if (finalSegs[k] == null || !finalSegs[k].IsValid || !pc.AppendSegment(finalSegs[k]))
                    {
                        allAppended = false;
                        break;
                    }
                }

                if (!allAppended)
                {
                    pc.Dispose();
                    pc = new PolyCurve();
                    for (int k = 0; k < finalSegs.Count; k++)
                    {
                        if (finalSegs[k] == null || !finalSegs[k].IsValid || !pc.Append(finalSegs[k]))
                        {
                            pc.Dispose();
                            pc = null;
                            break;
                        }
                    }
                }

                if (pc != null)
                {
                    pc.RemoveNesting();
                    if (isClosed && !pc.IsClosed)
                    {
                        pc.MakeClosed(Math.Max(docTol * 2.1, 1e-5));
                    }
                    if (pc.IsValid && (!isClosed || pc.IsClosed))
                    {
                        return pc;
                    }
                    pc.Dispose();
                }

                var joined = Curve.JoinCurves(finalSegs, Math.Max(docTol * 2.1, 1e-5), true);
                if (joined != null && joined.Length == 1 && joined[0].IsValid)
                    return joined[0];

                if (joined != null)
                {
                    foreach (var jc in joined) jc?.Dispose();
                }
                return null;
            }
            finally
            {
                foreach (var fs in finalSegs) fs?.Dispose();
            }
        }

        // ==============================================================================
        // TOPOLOGY, LOCK CLASSIFICATION & OPPOSITE-END PRESERVATION
        // ==============================================================================

        private static int GetLeftJoint(int segIdx, int n, bool isClosed)
        {
            if (isClosed) return (segIdx - 1 + n) % n;
            return segIdx > 0 ? segIdx - 1 : -1;
        }

        private static int GetRightJoint(int segIdx, int n, bool isClosed)
        {
            if (isClosed) return segIdx;
            return segIdx < n - 1 ? segIdx : -1;
        }

        private static bool TryGetOrientedArc(Curve crv, out Arc arc)
        {
            arc = Arc.Unset;
            if (crv == null || crv.IsClosed) return false;

            if (crv is ArcCurve ac)
            {
                arc = ac.Arc;
                if (!arc.IsValid || arc.IsCircle) return false;
                if (arc.StartPoint.DistanceTo(crv.PointAtEnd) < arc.StartPoint.DistanceTo(crv.PointAtStart))
                    arc.Reverse();
                return true;
            }

            if ((!(crv is NurbsCurve nc) || nc.IsRational) &&
                crv.TryGetArc(out arc, RhinoMath.ZeroTolerance))
            {
                if (!arc.IsValid || arc.IsCircle) return false;
                if (arc.StartPoint.DistanceTo(crv.PointAtEnd) < arc.StartPoint.DistanceTo(crv.PointAtStart))
                    arc.Reverse();
                return true;
            }
            return false;
        }

        private static bool TryGetOrientedLine(Curve crv, out Line line)
        {
            line = Line.Unset;
            if (crv == null || crv.IsClosed) return false;

            if (crv is LineCurve lc)
            {
                line = lc.Line;
                return line.IsValid && line.Length > RhinoMath.ZeroTolerance;
            }

            if (crv.IsLinear(RhinoMath.ZeroTolerance))
            {
                line = new Line(crv.PointAtStart, crv.PointAtEnd);
                return line.IsValid && line.Length > RhinoMath.ZeroTolerance;
            }
            return false;
        }

        private static bool IsSegmentUnlocked(Curve seg, int lineMode, int arcMode, int nurbsMode)
        {
            Arc dummyArc;
            if (TryGetOrientedArc(seg, out dummyArc)) return arcMode > 0;
            Line dummyLine;
            if (TryGetOrientedLine(seg, out dummyLine)) return lineMode > 0;
            return nurbsMode > 0;
        }

        private static bool CanNeighborReachArcG2(
            Curve neighbor, bool neighborAtT1, Arc targetArc,
            int lineMode, int arcMode, int nurbsMode,
            double effPosTol, double effCurvTolPct)
        {
            Arc nbArc;
            if (TryGetOrientedArc(neighbor, out nbArc))
            {
                if (arcMode == 2) return true;
                if (arcMode == 0) return false;
                double rMax = Math.Max(nbArc.Radius, targetArc.Radius);
                return rMax > RhinoMath.ZeroTolerance &&
                       Math.Abs(nbArc.Radius - targetArc.Radius) / rMax <= Math.Max(effCurvTolPct / 100.0, 1e-4) &&
                       nbArc.Center.DistanceTo(targetArc.Center) <= Math.Max(effPosTol * 10.0, 1e-5);
            }

            Line dummyLine;
            if (TryGetOrientedLine(neighbor, out dummyLine))
            {
                return lineMode == 2;
            }

            if (nurbsMode == 2) return true;
            if (nurbsMode == 1)
            {
                double tEnd = neighborAtT1 ? neighbor.Domain.T1 : neighbor.Domain.T0;
                double kNb = neighbor.CurvatureAt(tEnd).Length;
                double kArc = 1.0 / targetArc.Radius;
                double kMax = Math.Max(kNb, kArc);
                return kMax > RhinoMath.ZeroTolerance && Math.Abs(kNb - kArc) / kMax <= 0.05;
            }
            return false;
        }

        private static int GetOppositeEndPreservation(
            List<WorkingSegment> workList,
            int segIdx,
            bool workIsT1,
            int n,
            bool isClosed,
            bool[] origIsKink,
            int preserveOpenEnds,
            double effPosTol,
            double effAngleTolDeg,
            double effCurvTolPct)
        {
            int otherJoint = workIsT1 ? GetLeftJoint(segIdx, n, isClosed) : GetRightJoint(segIdx, n, isClosed);
            if (otherJoint < 0)
                return Math.Max(0, Math.Min(4, preserveOpenEnds));

            if (origIsKink[otherJoint])
                return 1; // Position only at intentional design kinks

            int leftSeg = otherJoint;
            int rightSeg = isClosed ? (otherJoint + 1) % n : otherJoint + 1;

            var vLeft = ContinuityUtils.GetContinuityVectorsAt(
                workList[leftSeg].Curve, workList[leftSeg].Curve.Domain.T1, CurveEvaluationSide.Below);
            var vRight = ContinuityUtils.GetContinuityVectorsAt(
                workList[rightSeg].Curve, workList[rightSeg].Curve.Domain.T0, CurveEvaluationSide.Above);

            int? level = ContinuityUtils.GetContinuityLevel(
                vRight, vLeft,
                Math.Max(effPosTol, 1e-8),
                effAngleTolDeg,
                effAngleTolDeg,
                effCurvTolPct);

            if (level.HasValue && level.Value >= 3)
                return 4; // Lock G3 so existing/previously smoothed G3 joints never degrade
            if (level.HasValue && level.Value >= 2)
                return 3; // Lock Curvature so existing/previously smoothed G2 joints never degrade

            return 2; // Lock Tangency for smooth/near-smooth neighbor joints
        }

        private static bool VerifyOppositeEndPreserved(
            List<WorkingSegment> workList,
            int segIdx,
            Curve origWorkSeg,
            Curve candSeg,
            bool workIsT1,
            int requiredPres,
            int n,
            bool isClosed,
            bool[] origIsKink,
            double minKinkAngle,
            double effPosTol,
            double effAngleTolDeg,
            double effAngleTolRad,
            double effCurvTolPct)
        {
            if (candSeg == null || requiredPres <= 0) return true;

            Point3d pOrig = workIsT1 ? origWorkSeg.PointAtStart : origWorkSeg.PointAtEnd;
            Point3d pCand = workIsT1 ? candSeg.PointAtStart : candSeg.PointAtEnd;
            double ptTol = Math.Max(effPosTol, 1e-7);

            if (pOrig.DistanceTo(pCand) > ptTol)
                return false;

            int otherJoint = workIsT1 ? GetLeftJoint(segIdx, n, isClosed) : GetRightJoint(segIdx, n, isClosed);

            if (requiredPres == 1)
            {
                if (otherJoint >= 0 && origIsKink[otherJoint])
                {
                    if (workIsT1)
                    {
                        int prevIdx = isClosed ? (segIdx - 1 + n) % n : segIdx - 1;
                        if (prevIdx != segIdx)
                        {
                            Vector3d tPrev = workList[prevIdx].Curve.TangentAtEnd;
                            Vector3d tCand = candSeg.TangentAtStart;
                            if (!tPrev.IsTiny() && !tCand.IsTiny() &&
                                RhinoMath.ToDegrees(Vector3d.VectorAngle(tPrev, tCand)) < minKinkAngle)
                                return false;
                        }
                    }
                    else
                    {
                        int nextIdx = isClosed ? (segIdx + 1) % n : segIdx + 1;
                        if (nextIdx != segIdx)
                        {
                            Vector3d tCand = candSeg.TangentAtEnd;
                            Vector3d tNext = workList[nextIdx].Curve.TangentAtStart;
                            if (!tCand.IsTiny() && !tNext.IsTiny() &&
                                RhinoMath.ToDegrees(Vector3d.VectorAngle(tCand, tNext)) < minKinkAngle)
                                return false;
                        }
                    }
                }
                return true;
            }

            Vector3d tanOrig = workIsT1 ? origWorkSeg.TangentAtStart : origWorkSeg.TangentAtEnd;
            Vector3d tanCand = workIsT1 ? candSeg.TangentAtStart : candSeg.TangentAtEnd;
            if (tanOrig.IsTiny() || tanCand.IsTiny()) return false;

            if (Vector3d.VectorAngle(tanOrig, tanCand) > effAngleTolRad)
                return false;

            if (requiredPres >= 3)
            {
                double tOrigOther = workIsT1 ? origWorkSeg.Domain.T0 : origWorkSeg.Domain.T1;
                double tCandOther = workIsT1 ? candSeg.Domain.T0 : candSeg.Domain.T1;
                CurveEvaluationSide sideOther = workIsT1 ? CurveEvaluationSide.Above : CurveEvaluationSide.Below;

                var vOrig = ContinuityUtils.GetContinuityVectorsAt(origWorkSeg, tOrigOther, sideOther);
                var vCand = ContinuityUtils.GetContinuityVectorsAt(candSeg, tCandOther, sideOther);

                int? otherLevel = ContinuityUtils.GetContinuityLevel(
                    vCand, vOrig, ptTol, effAngleTolDeg, effAngleTolDeg, effCurvTolPct);

                int minReqLevel = requiredPres >= 4 ? 3 : 2;
                if (!otherLevel.HasValue || otherLevel.Value < minReqLevel)
                {
                    return false;
                }
            }

            return true;
        }

        // ==============================================================================
        // PASS 2: PAIRWISE MINIMIZE-DEVIATION COMPETITION & SANDBOXING
        // ==============================================================================

        private static bool TrySolvePairwiseJoint(
            List<WorkingSegment> workList,
            int idxA,
            int idxB,
            int n,
            bool isClosed,
            bool[] origIsKink,
            double minKinkAngle,
            bool canModA,
            bool canModB,
            int targetContinuity,
            int presA,
            int presB,
            int lineMode,
            int arcMode,
            int nurbsMode,
            int incrAsNeeded,
            double currentDevTol,
            bool preventExtraInflections,
            bool preserveInternalContinuity,
            int maxInternalContinuity,
            double effPosTol,
            double effAngleTolDeg,
            double effAngleTolRad,
            double effCurvTolPct,
            Curve origPolySnapshot,
            List<Curve> origSegs,
            Curve globalRefCurve,
            double globalDevTol,
            bool debug,
            out Curve bestA,
            out Curve bestB)
        {
            bestA = null;
            bestB = null;

            Curve localBestA = null;
            Curve localBestB = null;
            double bestScore = double.MaxValue;

            Curve segA = workList[idxA].Curve;
            Curve segB = workList[idxB].Curve;
            bool isTwoSegLoop = isClosed && n == 2;

            void ConsiderCandidate(Curve candA, Curve candB)
            {
                if (candA == null && candB == null) return;
                if (ReferenceEquals(candA, segA)) candA = segA.DuplicateCurve();
                if (ReferenceEquals(candB, segB)) candB = segB.DuplicateCurve();

                Curve effA = candA ?? segA;
                Curve effB = candB ?? segB;

                if (!effA.IsValid || !effB.IsValid ||
                    effA.GetLength() <= RhinoMath.ZeroTolerance ||
                    effB.GetLength() <= RhinoMath.ZeroTolerance)
                {
                    candA?.Dispose();
                    candB?.Dispose();
                    return;
                }

                if (!CurveMatchMath.AreCurvesAtContinuity(
                    effA, true, effB, false, targetContinuity,
                    Math.Max(effPosTol, 1e-8), effAngleTolDeg, effCurvTolPct))
                {
                    candA?.Dispose();
                    candB?.Dispose();
                    return;
                }

                if (isTwoSegLoop && candA != null && candB != null)
                {
                    int otherMinCont = Math.Max(0, Math.Min(presA, presB) - 1);
                    if (otherMinCont >= 1 && !CurveMatchMath.AreCurvesAtContinuity(
                        effB, true, effA, false, otherMinCont,
                        Math.Max(effPosTol, 1e-8), effAngleTolDeg, effCurvTolPct))
                    {
                        candA.Dispose();
                        candB.Dispose();
                        return;
                    }
                }
                else
                {
                    if (candA != null && !VerifyOppositeEndPreserved(
                        workList, idxA, segA, candA, true, presA, n, isClosed, origIsKink, minKinkAngle,
                        effPosTol, effAngleTolDeg, effAngleTolRad, effCurvTolPct))
                    {
                        candA.Dispose();
                        candB?.Dispose();
                        return;
                    }

                    if (candB != null && !VerifyOppositeEndPreserved(
                        workList, idxB, segB, candB, false, presB, n, isClosed, origIsKink, minKinkAngle,
                        effPosTol, effAngleTolDeg, effAngleTolRad, effCurvTolPct))
                    {
                        candA?.Dispose();
                        candB.Dispose();
                        return;
                    }
                }

                if (!PassesGroundTruthDeviationGate(
                    workList, idxA, effA, idxB, effB, -1, null,
                    n, isClosed, currentDevTol, origPolySnapshot, origSegs, globalRefCurve, globalDevTol))
                {
                    candA?.Dispose();
                    candB?.Dispose();
                    return;
                }

                double score;
                if (candA != null && candB != null)
                    score = 0.5 * (CurveMatchMath.GetAverageDeviation(segA, candA) + CurveMatchMath.GetAverageDeviation(segB, candB));
                else if (candA != null)
                    score = CurveMatchMath.GetAverageDeviation(segA, candA);
                else
                    score = CurveMatchMath.GetAverageDeviation(segB, candB);

                if (score < bestScore)
                {
                    bestScore = score;
                    localBestA?.Dispose();
                    localBestB?.Dispose();
                    localBestA = candA;
                    localBestB = candB;
                }
                else
                {
                    candA?.Dispose();
                    candB?.Dispose();
                }
            }

            try
            {
                if (canModA)
                {
                    CurveProgressScope.ThrowIfAborted();
                    var rFirst = CurveMatchMath.MatchOneCurve(
                        segA, segB, true, false, targetContinuity, presA,
                        lineMode, arcMode, nurbsMode, incrAsNeeded, currentDevTol,
                        preventExtraInflections, preserveInternalContinuity, maxInternalContinuity,
                        effPosTol, effAngleTolDeg, effCurvTolPct, debug);
                    ConsiderCandidate(rFirst.Result, null);
                }

                if (canModB)
                {
                    CurveProgressScope.ThrowIfAborted();
                    var rSecond = CurveMatchMath.MatchOneCurve(
                        segB, segA, false, true, targetContinuity, presB,
                        lineMode, arcMode, nurbsMode, incrAsNeeded, currentDevTol,
                        preventExtraInflections, preserveInternalContinuity, maxInternalContinuity,
                        effPosTol, effAngleTolDeg, effCurvTolPct, debug);
                    ConsiderCandidate(null, rSecond.Result);
                }

                if (canModA && canModB)
                {
                    CurveProgressScope.ThrowIfAborted();
                    int presStrict = Math.Max(presA, presB);
                    var rBothStrict = CurveMatchMath.MatchBothCurves(
                        segA, segB, true, false, targetContinuity, presStrict,
                        lineMode, arcMode, nurbsMode, incrAsNeeded, currentDevTol,
                        preventExtraInflections, preserveInternalContinuity, maxInternalContinuity,
                        effPosTol, effAngleTolDeg, effCurvTolPct, debug);
                    ConsiderCandidate(rBothStrict.ResultA, rBothStrict.ResultB);

                    // Asymmetric far-end unlock (e.g., Line at G0 corner + Arc at smooth joint)
                    int presLoose = Math.Min(presA, presB);
                    if (presLoose < presStrict)
                    {
                        CurveProgressScope.ThrowIfAborted();
                        var rBothLoose = CurveMatchMath.MatchBothCurves(
                            segA, segB, true, false, targetContinuity, presLoose,
                            lineMode, arcMode, nurbsMode, incrAsNeeded, currentDevTol,
                            preventExtraInflections, preserveInternalContinuity, maxInternalContinuity,
                            effPosTol, effAngleTolDeg, effCurvTolPct, debug);
                        ConsiderCandidate(rBothLoose.ResultA, rBothLoose.ResultB);
                    }
                }

                bestA = localBestA;
                bestB = localBestB;
                localBestA = null;
                localBestB = null;
                return bestA != null || bestB != null;
            }
            finally
            {
                localBestA?.Dispose();
                localBestB?.Dispose();
            }
        }

        private static void ApplyJointUpdate(List<WorkingSegment> workList, int idxA, int idxB, Curve newA, Curve newB)
        {
            if (newA != null)
            {
                if (!(newA is LineCurve)) workList[idxA].SourcePolylineGroupId = -1;
                workList[idxA].Curve.Dispose();
                workList[idxA].Curve = newA;
            }
            if (newB != null)
            {
                if (!(newB is LineCurve)) workList[idxB].SourcePolylineGroupId = -1;
                workList[idxB].Curve.Dispose();
                workList[idxB].Curve = newB;
            }
        }

        // ==============================================================================
        // GROUND-TRUTH DEVIATION GATE (PREVENTS CUMULATIVE 2x DEVTOL DRIFT)
        // ==============================================================================

        private static bool PassesGroundTruthDeviationGate(
            List<WorkingSegment> workList,
            int idx0, Curve cand0,
            int idx1, Curve cand1,
            int idx2, Curve cand2,
            int n, bool isClosed,
            double currentDevTol,
            Curve origPolySnapshot,
            List<Curve> origSegs,
            Curve globalRefCurve,
            double globalDevTol)
        {
            bool checkLocal = currentDevTol < double.MaxValue;
            bool checkGlobal = globalRefCurve != null && globalDevTol < double.MaxValue;
            if (!checkLocal && !checkGlobal) return true;

            Curve[] modCurves = idx2 >= 0 ? new[] { cand0, cand1, cand2 } : new[] { cand0, cand1 };
            int[] modIndices = idx2 >= 0 ? new[] { idx0, idx1, idx2 } : new[] { idx0, idx1 };

            if (checkLocal)
            {
                foreach (Curve mc in modCurves)
                {
                    double fwdDev = origPolySnapshot != null
                        ? SampleMaxDistanceOneWay(mc, origPolySnapshot, 64)
                        : SampleMaxDistanceToCurveSet(mc, origSegs, 64);
                    if (fwdDev > currentDevTol)
                        return false;
                }

                // Reverse Hausdorff check against local neighborhood (accounts cleanly for tangential joint slides)
                var neighborhood = new List<Curve>(6);
                int prevOuter = GetLeftNeighborSegIndex(idx0, n, isClosed);
                if (prevOuter >= 0 && prevOuter != idx1 && prevOuter != idx2)
                    neighborhood.Add(workList[prevOuter].Curve);

                foreach (Curve mc in modCurves)
                    neighborhood.Add(mc);

                int tailIdx = idx2 >= 0 ? idx2 : idx1;
                int nextOuter = GetRightNeighborSegIndex(tailIdx, n, isClosed);
                if (nextOuter >= 0 && nextOuter != idx0 && nextOuter != idx1)
                    neighborhood.Add(workList[nextOuter].Curve);

                foreach (int origIdx in modIndices)
                {
                    if (SampleMaxDistanceToCurveSet(origSegs[origIdx], neighborhood, 64) > currentDevTol)
                        return false;
                }
            }

            if (checkGlobal)
            {
                foreach (Curve mc in modCurves)
                {
                    if (SampleMaxDistanceOneWay(mc, globalRefCurve, 64) > globalDevTol)
                        return false;
                }
            }

            return true;
        }

        private static int GetLeftNeighborSegIndex(int segIdx, int n, bool isClosed)
        {
            if (isClosed) return (segIdx - 1 + n) % n;
            return segIdx > 0 ? segIdx - 1 : -1;
        }

        private static int GetRightNeighborSegIndex(int segIdx, int n, bool isClosed)
        {
            if (isClosed) return (segIdx + 1) % n;
            return segIdx < n - 1 ? segIdx + 1 : -1;
        }

        private static double EvalDistToCurve(Curve from, double tFrom, Curve to)
        {
            Point3d pt = from.PointAt(tFrom);
            double tTo;
            if (!to.ClosestPoint(pt, out tTo))
                return 0.0;
            return pt.DistanceTo(to.PointAt(tTo));
        }

        private static double SampleMaxDistanceOneWay(Curve from, Curve to, int count)
        {
            double maxD = 0.0;
            var ts = from.DivideByCount(count, true);
            if (ts != null && ts.Length > 0)
            {
                int bestIdx = 0;
                for (int i = 0; i < ts.Length; i++)
                {
                    double d = EvalDistToCurve(from, ts[i], to);
                    if (d > maxD)
                    {
                        maxD = d;
                        bestIdx = i;
                    }
                }

                if (ts.Length >= 2)
                {
                    double lo = ts[Math.Max(0, bestIdx - 1)];
                    double hi = ts[Math.Min(ts.Length - 1, bestIdx + 1)];
                    for (int iter = 0; iter < 10; iter++)
                    {
                        double m1 = lo + (hi - lo) / 3.0;
                        double m2 = hi - (hi - lo) / 3.0;
                        double d1 = EvalDistToCurve(from, m1, to);
                        double d2 = EvalDistToCurve(from, m2, to);
                        if (d1 > maxD) maxD = d1;
                        if (d2 > maxD) maxD = d2;
                        if (d1 >= d2) hi = m2;
                        else lo = m1;
                    }
                }

                return maxD;
            }

            double ts0;
            if (to.ClosestPoint(from.PointAtStart, out ts0))
                maxD = Math.Max(maxD, from.PointAtStart.DistanceTo(to.PointAt(ts0)));
            double ts1;
            if (to.ClosestPoint(from.PointAtEnd, out ts1))
                maxD = Math.Max(maxD, from.PointAtEnd.DistanceTo(to.PointAt(ts1)));
            return maxD;
        }

        private static double SampleMaxDistanceToCurveSet(Curve from, List<Curve> targets, int count)
        {
            double maxD = 0.0;
            var ts = from.DivideByCount(count, true);
            if (ts == null || ts.Length == 0)
                ts = new[] { from.Domain.T0, from.Domain.Mid, from.Domain.T1 };

            foreach (double t in ts)
            {
                Point3d pt = from.PointAt(t);
                double minDist = double.MaxValue;
                foreach (Curve tc in targets)
                {
                    double tNear;
                    if (tc.ClosestPoint(pt, out tNear))
                    {
                        double d = pt.DistanceTo(tc.PointAt(tNear));
                        if (d < minDist) minDist = d;
                    }
                }
                if (minDist < double.MaxValue && minDist > maxD)
                    maxD = minDist;
            }
            return maxD;
        }

        // ==============================================================================
        // PASS 1: COUPLED 3-SEGMENT ANALYTICAL ARC REFILLETING (MINIMUM DEVIATION)
        // ==============================================================================

        private static bool TryRefilletArcTriplet(
            List<WorkingSegment> workList,
            int idxPrev, int idxArc, int idxNext,
            int jLeft, int jRight,
            int n, bool isClosed,
            bool[] origIsKink, double minKinkAngle,
            int lineMode, int arcMode, int nurbsMode,
            bool skipIfAlreadyAtContinuity,
            double effPosTol, double effAngleTolDeg, double effAngleTolRad, double effCurvTolPct,
            double currentDevTol,
            Curve origPolySnapshot, List<Curve> origSegs,
            Curve globalRefCurve, double globalDevTol,
            bool debug)
        {
            Curve crvPrev = workList[idxPrev].Curve;
            Curve crvArc = workList[idxArc].Curve;
            Curve crvNext = workList[idxNext].Curve;

            Arc origArc;
            if (!TryGetOrientedArc(crvArc, out origArc))
                return false;

            if (skipIfAlreadyAtContinuity)
            {
                bool leftG1 = CurveMatchMath.AreCurvesAtContinuity(
                    crvPrev, true, crvArc, false, 1, effPosTol, effAngleTolDeg, effCurvTolPct);
                bool rightG1 = CurveMatchMath.AreCurvesAtContinuity(
                    crvArc, true, crvNext, false, 1, effPosTol, effAngleTolDeg, effCurvTolPct);
                if (leftG1 && rightG1)
                {
                    if (debug) RhinoApp.WriteLine($"Arc Triplet ({idxPrev + 1}-{idxArc + 1}-{idxNext + 1}): Both joints already at G1 perfection.");
                    return false;
                }
            }

            Plane workPlane;
            if (!TryDetermineCoplanarFilletPlane(
                crvPrev, crvArc, origArc, crvNext, effPosTol, currentDevTol, out workPlane))
            {
                return false;
            }

            PlanarCarrier cPrev = null;
            PlanarCarrier cNext = null;
            PolyCurve refTripletPc = null;

            try
            {
                if (!TryBuildPlanarCarrier(crvPrev, true, workPlane, lineMode, arcMode, nurbsMode, effPosTol, effAngleTolRad, out cPrev))
                    return false;
                if (!TryBuildPlanarCarrier(crvNext, false, workPlane, lineMode, arcMode, nurbsMode, effPosTol, effAngleTolRad, out cNext))
                    return false;

                refTripletPc = new PolyCurve();
                refTripletPc.AppendSegment(crvPrev.DuplicateCurve());
                refTripletPc.AppendSegment(crvArc.DuplicateCurve());
                refTripletPc.AppendSegment(crvNext.DuplicateCurve());

                double r0 = origArc.Radius;
                var radiusSeeds = new List<double> { r0 };

                // Closed-form exact slot & corner-bisector radii for Line-Arc-Line
                if (cPrev.Kind == CarrierKind.Line && cNext.Kind == CarrierKind.Line)
                {
                    double det = cPrev.DirX * cNext.DirY - cPrev.DirY * cNext.DirX;
                    double dot = cPrev.DirX * cNext.DirX + cPrev.DirY * cNext.DirY;

                    if (Math.Abs(det) <= 1e-7 && dot < -0.999)
                    {
                        // 180-deg parallel U-turn slot: exact half-width radius
                        double perpSpan = (cNext.LineX0 - cPrev.LineX0) * cPrev.LeftNormX +
                                          (cNext.LineY0 - cPrev.LineY0) * cPrev.LeftNormY;
                        if (perpSpan > RhinoMath.ZeroTolerance)
                            radiusSeeds.Insert(0, 0.5 * perpSpan);
                    }
                    else if (Math.Abs(det) > 1e-7)
                    {
                        // Intersecting lines: analytical radius passing directly through origArc.MidPoint
                        double dx = cNext.LineX0 - cPrev.LineX0;
                        double dy = cNext.LineY0 - cPrev.LineY0;
                        double tV = (dx * cNext.DirY - dy * cNext.DirX) / det;
                        Point3d vertex = workPlane.PointAt(cPrev.LineX0 + tV * cPrev.DirX, cPrev.LineY0 + tV * cPrev.DirY);
                        double distMid = vertex.DistanceTo(origArc.MidPoint);
                        double interiorCos = -(cPrev.DirX * cNext.DirX + cPrev.DirY * cNext.DirY);
                        interiorCos = Math.Max(-1.0, Math.Min(1.0, interiorCos));
                        double halfAng = 0.5 * Math.Acos(interiorCos);
                        double sinHalf = Math.Sin(halfAng);
                        if (sinHalf > 1e-4 && sinHalf < 1.0 - 1e-4 && distMid > RhinoMath.ZeroTolerance)
                        {
                            double rMid = distMid * sinHalf / (1.0 - sinHalf);
                            if (rMid > 0.25 * r0 && rMid < 4.0 * r0)
                                radiusSeeds.Add(rMid);
                        }
                    }
                }

                for (int k = -8; k <= 8; k++)
                {
                    if (k == 0) continue;
                    double factor = Math.Pow(1.8, k / 8.0);
                    radiusSeeds.Add(r0 * factor);
                }

                Curve winPrev = null, winArc = null, winNext = null;
                double bestAvgDev = double.MaxValue;
                double bestMaxDev = double.MaxValue;
                double bestRadius = r0;
                double outerPtTol = Math.Max(effPosTol, 1e-7);

                double EvaluateRadius(double rTest, bool storeWinner)
                {
                    if (rTest <= RhinoMath.ZeroTolerance) return double.MaxValue;

                    var centers = SolveCarrierOffsetCenters(cPrev, cNext, workPlane, origArc, rTest);
                    if (centers.Count == 0) return double.MaxValue;

                    double localBestAvg = double.MaxValue;

                    foreach (var centerInfo in centers)
                    {
                        Curve candPrev = null, candArc = null, candNext = null;
                        PolyCurve candTriplet = null;

                        try
                        {
                            Point3d p1, p2;
                            if (!TryTrimCarrierToCenter(cPrev, centerInfo.Center3d, centerInfo.ParamPrev, rTest, out candPrev, out p1))
                                continue;
                            if (!TryTrimCarrierToCenter(cNext, centerInfo.Center3d, centerInfo.ParamNext, rTest, out candNext, out p2))
                                continue;

                            if (candPrev.PointAtStart.DistanceTo(crvPrev.PointAtStart) > outerPtTol ||
                                candNext.PointAtEnd.DistanceTo(crvNext.PointAtEnd) > outerPtTol)
                                continue;

                            Vector3d tIn = candPrev.TangentAtEnd;
                            if (!tIn.Unitize() || p1.DistanceTo(p2) <= RhinoMath.ZeroTolerance)
                                continue;

                            Arc fillet = new Arc(p1, tIn, p2);
                            if (!fillet.IsValid ||
                                fillet.Angle <= 1e-5 ||
                                fillet.Angle >= 1.92 * Math.PI ||
                                fillet.Angle > origArc.Angle + 0.65 * Math.PI)
                            {
                                continue;
                            }

                            candArc = new ArcCurve(fillet);
                            double chkPosTol = Math.Max(effPosTol, 1e-8);

                            if (!CurveMatchMath.AreCurvesAtContinuity(candPrev, true, candArc, false, 1, chkPosTol, effAngleTolDeg, effCurvTolPct) ||
                                !CurveMatchMath.AreCurvesAtContinuity(candArc, true, candNext, false, 1, chkPosTol, effAngleTolDeg, effCurvTolPct))
                            {
                                continue;
                            }

                            if (!PassesGroundTruthDeviationGate(
                                workList, idxPrev, candPrev, idxArc, candArc, idxNext, candNext,
                                n, isClosed, currentDevTol, origPolySnapshot, origSegs, globalRefCurve, globalDevTol))
                            {
                                continue;
                            }

                            candTriplet = new PolyCurve();
                            candTriplet.AppendSegment(candPrev.DuplicateCurve());
                            candTriplet.AppendSegment(candArc.DuplicateCurve());
                            candTriplet.AppendSegment(candNext.DuplicateCurve());

                            double maxDev = CurveMatchMath.GetMaximumDeviation(refTripletPc, candTriplet);
                            if (maxDev > currentDevTol)
                            {
                                continue;
                            }

                            double avgDev = CurveMatchMath.GetAverageDeviation(refTripletPc, candTriplet, 60);
                            if (avgDev < localBestAvg)
                                localBestAvg = avgDev;

                            bool isBetter = Math.Abs(avgDev - bestAvgDev) <= RhinoMath.ZeroTolerance
                                ? (maxDev < bestMaxDev)
                                : (avgDev < bestAvgDev);

                            if (storeWinner && isBetter)
                            {
                                bestAvgDev = avgDev;
                                bestMaxDev = maxDev;
                                bestRadius = fillet.Radius;
                                winPrev?.Dispose(); winArc?.Dispose(); winNext?.Dispose();
                                winPrev = candPrev; winArc = candArc; winNext = candNext;
                                candPrev = null; candArc = null; candNext = null;
                            }
                        }
                        finally
                        {
                            candPrev?.Dispose();
                            candArc?.Dispose();
                            candNext?.Dispose();
                            candTriplet?.Dispose();
                        }
                    }

                    return localBestAvg;
                }

                try
                {
                    double seedBestR = r0;
                    double seedBestScore = double.MaxValue;
                    foreach (double rSeed in radiusSeeds)
                    {
                        CurveProgressScope.ThrowIfAborted();
                        double sc = EvaluateRadius(rSeed, true);
                        if (sc < seedBestScore)
                        {
                            seedBestScore = sc;
                            seedBestR = rSeed;
                        }
                    }

                    // 1D bounded coordinate refinement around best radius for minimum geometric deviation
                    if (seedBestScore < double.MaxValue)
                    {
                        double curR = seedBestR;
                        double curScore = seedBestScore;
                        double stepR = 0.08 * curR;

                        for (int iter = 0; iter < 18; iter++)
                        {
                            CurveProgressScope.ThrowIfAborted();
                            bool improved = false;
                            foreach (double sgn in new[] { 1.0, -1.0 })
                            {
                                double testR = curR + sgn * stepR;
                                if (testR <= RhinoMath.ZeroTolerance) continue;
                                double sc = EvaluateRadius(testR, true);
                                if (sc < curScore - 1e-14)
                                {
                                    curScore = sc;
                                    curR = testR;
                                    improved = true;
                                    break;
                                }
                            }
                            if (!improved)
                            {
                                stepR *= 0.5;
                                if (stepR < 1e-7 * r0) break;
                            }
                        }
                    }
                }
                catch (OperationCanceledException)
                {
                    winPrev?.Dispose(); winArc?.Dispose(); winNext?.Dispose();
                    throw;
                }

                if (winPrev == null || winArc == null || winNext == null)
                {
                    winPrev?.Dispose(); winArc?.Dispose(); winNext?.Dispose();
                    return false;
                }

                if (debug)
                {
                    RhinoApp.WriteLine(
                        $"Arc Triplet ({idxPrev + 1}-{idxArc + 1}-{idxNext + 1}): Refilleted to exact G1 | R: {r0:g} -> {bestRadius:g} | AvgDev: {bestAvgDev:g} | MaxDev: {bestMaxDev:g}");
                }

                if (!(winPrev is LineCurve)) workList[idxPrev].SourcePolylineGroupId = -1;
                workList[idxArc].SourcePolylineGroupId = -1;
                if (!(winNext is LineCurve)) workList[idxNext].SourcePolylineGroupId = -1;

                workList[idxPrev].Curve.Dispose();
                workList[idxArc].Curve.Dispose();
                workList[idxNext].Curve.Dispose();

                workList[idxPrev].Curve = winPrev;
                workList[idxArc].Curve = winArc;
                workList[idxNext].Curve = winNext;

                return true;
            }
            finally
            {
                cPrev?.Dispose();
                cNext?.Dispose();
                refTripletPc?.Dispose();
            }
        }

        private static bool TryDetermineCoplanarFilletPlane(
            Curve crvPrev, Curve crvArc, Arc origArc, Curve crvNext,
            double effPosTol, double currentDevTol, out Plane workPlane)
        {
            workPlane = Plane.Unset;
            Plane candPlane = origArc.Plane;

            Arc arcPrev = Arc.Unset;
            Arc arcNext = Arc.Unset;
            Line linePrev = Line.Unset;
            Line lineNext = Line.Unset;

            bool prevIsArc = TryGetOrientedArc(crvPrev, out arcPrev);
            bool nextIsArc = TryGetOrientedArc(crvNext, out arcNext);
            bool prevIsLine = !prevIsArc && TryGetOrientedLine(crvPrev, out linePrev);
            bool nextIsLine = !nextIsArc && TryGetOrientedLine(crvNext, out lineNext);

            double strictPlaneTol = Math.Max(effPosTol * 10.0, 1e-6);

            if (prevIsArc)
            {
                candPlane = arcPrev.Plane;
            }
            else if (nextIsArc)
            {
                candPlane = arcNext.Plane;
            }
            else if (prevIsLine && nextIsLine)
            {
                Vector3d d1 = linePrev.Direction; d1.Unitize();
                Vector3d d2 = lineNext.Direction; d2.Unitize();
                Vector3d cross = Vector3d.CrossProduct(d1, d2);
                if (cross.Length > 1e-5)
                {
                    var p = new Plane(linePrev.From, d1, d2);
                    if (p.IsValid && Math.Abs(p.DistanceTo(lineNext.From)) <= strictPlaneTol && Math.Abs(p.DistanceTo(lineNext.To)) <= strictPlaneTol)
                        candPlane = p;
                }
                else
                {
                    Vector3d span = lineNext.To - linePrev.From;
                    span -= (span * d1) * d1;
                    if (span.Length > strictPlaneTol)
                    {
                        var p = new Plane(linePrev.From, d1, span);
                        if (p.IsValid && Math.Abs(p.DistanceTo(lineNext.From)) <= strictPlaneTol)
                            candPlane = p;
                    }
                }
            }

            if (!candPlane.IsValid) return false;

            // Orient workPlane.ZAxis so origArc's interior curvature vector points along Z x Tangent
            double tMid = crvArc.Domain.Mid;
            Point3d pMid = crvArc.PointAt(tMid);
            Vector3d tanMid = crvArc.TangentAt(tMid);
            Vector3d toCenter = origArc.Center - pMid;
            if (!tanMid.Unitize() || toCenter.Length <= RhinoMath.ZeroTolerance)
                return false;

            if ((Vector3d.CrossProduct(candPlane.ZAxis, tanMid) * toCenter) < 0.0)
            {
                candPlane = new Plane(candPlane.Origin, candPlane.YAxis, candPlane.XAxis);
            }

            double arcPlaneAllowed = Math.Min(currentDevTol, Math.Max(strictPlaneTol, 0.02 * origArc.Radius));
            if (Math.Abs(candPlane.DistanceTo(origArc.StartPoint)) > arcPlaneAllowed ||
                Math.Abs(candPlane.DistanceTo(origArc.MidPoint)) > arcPlaneAllowed ||
                Math.Abs(candPlane.DistanceTo(origArc.EndPoint)) > arcPlaneAllowed)
            {
                return false;
            }

            workPlane = candPlane;
            return true;
        }

        private static bool TryBuildPlanarCarrier(
            Curve crv, bool isPrevSide, Plane workPlane,
            int lineMode, int arcMode, int nurbsMode,
            double effPosTol, double effAngleTolRad,
            out PlanarCarrier carrier)
        {
            carrier = null;
            double coplanarTol = Math.Max(effPosTol * 10.0, 1e-6);
            double coplanarAngTol = Math.Max(effAngleTolRad * 10.0, 1e-5);

            Arc arc;
            if (TryGetOrientedArc(crv, out arc))
            {
                if (arcMode == 0) return false;
                if (Math.Abs(workPlane.DistanceTo(arc.Center)) > coplanarTol ||
                    arc.Plane.ZAxis.IsParallelTo(workPlane.ZAxis, coplanarAngTol) == 0)
                    return false;

                double cx, cy;
                workPlane.ClosestParameter(arc.Center, out cx, out cy);
                double tMid = crv.Domain.Mid;
                Vector3d tanMid = crv.TangentAt(tMid);
                tanMid.Unitize();
                Vector3d toC = arc.Center - crv.PointAt(tMid);
                int turnSign = (Vector3d.CrossProduct(workPlane.ZAxis, tanMid) * toC) >= 0.0 ? 1 : -1;

                carrier = new PlanarCarrier
                {
                    Kind = CarrierKind.Arc,
                    IsPrevSide = isPrevSide,
                    OrigCurve = crv,
                    OrigArc3d = arc,
                    FixedEndPt3d = isPrevSide ? crv.PointAtStart : crv.PointAtEnd,
                    FixedIntoTangent3d = isPrevSide ? crv.TangentAtStart : -crv.TangentAtEnd,
                    ArcCenterX = cx,
                    ArcCenterY = cy,
                    ArcRadius = arc.Radius,
                    ArcTurnSign = turnSign,
                    OrigLength = crv.GetLength()
                };
                carrier.FixedIntoTangent3d.Unitize();
                return true;
            }

            Line ln;
            if (TryGetOrientedLine(crv, out ln))
            {
                if (lineMode == 0) return false;
                Point3d pStart = crv.PointAtStart;
                Point3d pEnd = crv.PointAtEnd;
                if (Math.Abs(workPlane.DistanceTo(pStart)) > coplanarTol ||
                    Math.Abs(workPlane.DistanceTo(pEnd)) > coplanarTol)
                    return false;

                Vector3d fwd = pEnd - pStart;
                double len = fwd.Length;
                if (len <= RhinoMath.ZeroTolerance) return false;
                fwd /= len;

                Point3d anchor = isPrevSide ? pStart : pEnd;
                double x0, y0;
                workPlane.ClosestParameter(anchor, out x0, out y0);
                double dx = fwd * workPlane.XAxis;
                double dy = fwd * workPlane.YAxis;
                double dNorm = Math.Sqrt(dx * dx + dy * dy);
                if (dNorm <= 1.0 - 1e-5) return false;
                dx /= dNorm;
                dy /= dNorm;

                carrier = new PlanarCarrier
                {
                    Kind = CarrierKind.Line,
                    IsPrevSide = isPrevSide,
                    OrigCurve = crv,
                    OrigLine3d = new Line(pStart, pEnd),
                    Anchor3d = anchor,
                    ForwardDir3d = fwd,
                    LineX0 = x0,
                    LineY0 = y0,
                    DirX = dx,
                    DirY = dy,
                    LeftNormX = -dy,
                    LeftNormY = dx,
                    OrigLength = len
                };
                return true;
            }

            if (nurbsMode == 0) return false;

            NurbsCurve origNc = crv as NurbsCurve ?? crv.ToNurbsCurve();
            if (origNc == null) return false;
            bool ownsOrig = !ReferenceEquals(origNc, crv);

            // Verify local working span is coplanar with workPlane
            Interval dom = origNc.Domain;
            for (int k = 0; k <= 6; k++)
            {
                double frac = isPrevSide ? (0.5 + 0.5 * (k / 6.0)) : (0.5 * (k / 6.0));
                Point3d pt = origNc.PointAt(dom.ParameterAt(frac));
                if (Math.Abs(workPlane.DistanceTo(pt)) > coplanarTol)
                {
                    if (ownsOrig) origNc.Dispose();
                    return false;
                }
            }

            BoundingBox box = origNc.GetBoundingBox(false);
            double extLen = Math.Max(0.75 * origNc.GetLength(), 0.25 * box.Diagonal.Length);
            CurveEnd extSide = isPrevSide ? CurveEnd.End : CurveEnd.Start;
            NurbsCurve probe = BuildSmoothExtensionPreservingKnots(origNc, extSide, extLen) ?? (NurbsCurve)origNc.Duplicate();

            carrier = new PlanarCarrier
            {
                Kind = CarrierKind.Nurbs,
                IsPrevSide = isPrevSide,
                OrigCurve = crv,
                OrigNurbs = origNc,
                OwnsOrigNurbs = ownsOrig,
                ProbeExt = probe,
                RefBounds = box,
                InitParam = isPrevSide ? dom.T1 : dom.T0,
                OrigLength = crv.GetLength()
            };
            return true;
        }

        private static NurbsCurve BuildSmoothExtensionPreservingKnots(NurbsCurve origNc, CurveEnd side, double desiredLen)
        {
            double tryLen = desiredLen;
            for (int s = 0; s < 6; s++)
            {
                if (tryLen <= RhinoMath.ZeroTolerance) break;
                Curve ext = origNc.Extend(side, tryLen, CurveExtensionStyle.Smooth);
                if (ext is NurbsCurve extNc &&
                    extNc.IsValid &&
                    extNc.Degree == origNc.Degree &&
                    extNc.Points.Count == origNc.Points.Count &&
                    extNc.Knots.Count == origNc.Knots.Count)
                {
                    return extNc;
                }
                ext?.Dispose();
                tryLen *= 0.5;
            }
            return null;
        }

        private static List<(Point3d Center3d, double ParamPrev, double ParamNext)> SolveCarrierOffsetCenters(
            PlanarCarrier cPrev, PlanarCarrier cNext, Plane workPlane, Arc origArc, double r)
        {
            var results = new List<(Point3d, double, double)>();
            double origCx, origCy;
            workPlane.ClosestParameter(origArc.Center, out origCx, out origCy);

            if (cPrev.Kind != CarrierKind.Nurbs && cNext.Kind != CarrierKind.Nurbs)
            {
                var pts2d = new List<(double X, double Y)>();

                if (cPrev.Kind == CarrierKind.Line && cNext.Kind == CarrierKind.Line)
                {
                    double p1x = cPrev.LineX0 + r * cPrev.LeftNormX;
                    double p1y = cPrev.LineY0 + r * cPrev.LeftNormY;
                    double p2x = cNext.LineX0 + r * cNext.LeftNormX;
                    double p2y = cNext.LineY0 + r * cNext.LeftNormY;

                    double det = cPrev.DirX * cNext.DirY - cPrev.DirY * cNext.DirX;
                    double dot = cPrev.DirX * cNext.DirX + cPrev.DirY * cNext.DirY;

                    if (Math.Abs(det) > 1e-8)
                    {
                        double dx = p2x - p1x;
                        double dy = p2y - p1y;
                        double t1 = (dx * cNext.DirY - dy * cNext.DirX) / det;
                        pts2d.Add((p1x + t1 * cPrev.DirX, p1y + t1 * cPrev.DirY));
                    }
                    else if (dot < -0.999)
                    {
                        // Parallel opposite lines (180-deg slot): offset lines coincide when r == half-width
                        double perpGap = (p2x - p1x) * cPrev.LeftNormX + (p2y - p1y) * cPrev.LeftNormY;
                        if (Math.Abs(perpGap) <= 1e-6)
                        {
                            double sProj = (origCx - p1x) * cPrev.DirX + (origCy - p1y) * cPrev.DirY;
                            pts2d.Add((p1x + sProj * cPrev.DirX, p1y + sProj * cPrev.DirY));
                        }
                    }
                }
                else if (cPrev.Kind == CarrierKind.Line && cNext.Kind == CarrierKind.Arc)
                {
                    IntersectOffsetLineAndCircle(cPrev, cNext, r, pts2d);
                }
                else if (cPrev.Kind == CarrierKind.Arc && cNext.Kind == CarrierKind.Line)
                {
                    IntersectOffsetLineAndCircle(cNext, cPrev, r, pts2d);
                }
                else if (cPrev.Kind == CarrierKind.Arc && cNext.Kind == CarrierKind.Arc)
                {
                    double rOff1, rOff2;
                    if (TryGetArcOffsetRadius(cPrev, r, out rOff1) &&
                        TryGetArcOffsetRadius(cNext, r, out rOff2))
                    {
                        IntersectTwoCircles2D(
                            cPrev.ArcCenterX, cPrev.ArcCenterY, rOff1,
                            cNext.ArcCenterX, cNext.ArcCenterY, rOff2, pts2d);
                    }
                }

                // Order closest to origArc.Center first
                pts2d.Sort((a, b) =>
                {
                    double da = (a.X - origCx) * (a.X - origCx) + (a.Y - origCy) * (a.Y - origCy);
                    double db = (b.X - origCx) * (b.X - origCx) + (b.Y - origCy) * (b.Y - origCy);
                    return da.CompareTo(db);
                });

                foreach (var p in pts2d)
                    results.Add((workPlane.PointAt(p.X, p.Y), double.NaN, double.NaN));

                return results;
            }

            // General 2D damped Newton-Raphson solver when either neighbor is a coplanar NURBS curve
            Point3d cSolved;
            double uSolved, vSolved;
            if (TrySolveNurbsCarrierOffsetNewton(cPrev, cNext, workPlane, r, out cSolved, out uSolved, out vSolved))
            {
                results.Add((cSolved, uSolved, vSolved));
            }

            return results;
        }

        private static bool TryGetArcOffsetRadius(PlanarCarrier arcCarrier, double r, out double rOff)
        {
            rOff = arcCarrier.ArcTurnSign > 0
                ? Math.Abs(arcCarrier.ArcRadius - r)
                : (arcCarrier.ArcRadius + r);
            return rOff > 1e-9;
        }

        private static void IntersectOffsetLineAndCircle(
            PlanarCarrier lineC, PlanarCarrier arcC, double r, List<(double X, double Y)> ptsOut)
        {
            double rOff;
            if (!TryGetArcOffsetRadius(arcC, r, out rOff)) return;

            double lx = lineC.LineX0 + r * lineC.LeftNormX;
            double ly = lineC.LineY0 + r * lineC.LeftNormY;
            double vx = arcC.ArcCenterX - lx;
            double vy = arcC.ArcCenterY - ly;

            double proj = vx * lineC.DirX + vy * lineC.DirY;
            double fx = lx + proj * lineC.DirX;
            double fy = ly + proj * lineC.DirY;

            double dx = arcC.ArcCenterX - fx;
            double dy = arcC.ArcCenterY - fy;
            double hSq = dx * dx + dy * dy;
            double rSq = rOff * rOff;

            if (hSq > rSq + 1e-8) return;
            double w = Math.Sqrt(Math.Max(0.0, rSq - hSq));

            ptsOut.Add((fx + w * lineC.DirX, fy + w * lineC.DirY));
            if (w > 1e-9)
                ptsOut.Add((fx - w * lineC.DirX, fy - w * lineC.DirY));
        }

        private static void IntersectTwoCircles2D(
            double c1x, double c1y, double r1,
            double c2x, double c2y, double r2,
            List<(double X, double Y)> ptsOut)
        {
            double dx = c2x - c1x;
            double dy = c2y - c1y;
            double d = Math.Sqrt(dx * dx + dy * dy);
            if (d <= 1e-9 || d > r1 + r2 + 1e-8 || d < Math.Abs(r1 - r2) - 1e-8)
                return;

            double ux = dx / d;
            double uy = dy / d;
            double a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
            double h = Math.Sqrt(Math.Max(0.0, r1 * r1 - a * a));

            double mx = c1x + a * ux;
            double my = c1y + a * uy;

            ptsOut.Add((mx - h * uy, my + h * ux));
            if (h > 1e-9)
                ptsOut.Add((mx + h * uy, my - h * ux));
        }

        private static bool EvalGenericOffset2D(
            PlanarCarrier c, Plane workPlane, double param, double r, out double ox, out double oy)
        {
            ox = 0.0; oy = 0.0;
            if (c.Kind == CarrierKind.Line)
            {
                ox = c.LineX0 + r * c.LeftNormX + param * c.DirX;
                oy = c.LineY0 + r * c.LeftNormY + param * c.DirY;
                return true;
            }

            Curve evalCrv = c.Kind == CarrierKind.Nurbs ? (Curve)c.ProbeExt : c.OrigCurve;
            Interval dom = evalCrv.Domain;
            if (param < dom.T0 || param > dom.T1) return false;

            Point3d pt = evalCrv.PointAt(param);
            Vector3d tan = evalCrv.TangentAt(param);
            if (!tan.Unitize()) return false;

            Point3d offPt = pt + r * Vector3d.CrossProduct(workPlane.ZAxis, tan);
            workPlane.ClosestParameter(offPt, out ox, out oy);
            return true;
        }

        private static bool TrySolveNurbsCarrierOffsetNewton(
            PlanarCarrier cPrev, PlanarCarrier cNext, Plane workPlane, double r,
            out Point3d center3d, out double uOut, out double vOut)
        {
            center3d = Point3d.Unset;
            uOut = cPrev.Kind == CarrierKind.Line ? cPrev.OrigLength :
                   (cPrev.Kind == CarrierKind.Nurbs ? cPrev.InitParam : cPrev.OrigCurve.Domain.T1);
            vOut = cNext.Kind == CarrierKind.Line ? 0.0 :
                   (cNext.Kind == CarrierKind.Nurbs ? cNext.InitParam : cNext.OrigCurve.Domain.T0);

            double stepEpsU = cPrev.Kind == CarrierKind.Line ? 1e-6 * Math.Max(1.0, cPrev.OrigLength) :
                              1e-6 * Math.Max(1e-6, (cPrev.Kind == CarrierKind.Nurbs ? cPrev.ProbeExt.Domain.Length : cPrev.OrigCurve.Domain.Length));
            double stepEpsV = cNext.Kind == CarrierKind.Line ? 1e-6 * Math.Max(1.0, cNext.OrigLength) :
                              1e-6 * Math.Max(1e-6, (cNext.Kind == CarrierKind.Nurbs ? cNext.ProbeExt.Domain.Length : cNext.OrigCurve.Domain.Length));

            for (int iter = 0; iter < 16; iter++)
            {
                double c1x, c1y, c2x, c2y;
                if (!EvalGenericOffset2D(cPrev, workPlane, uOut, r, out c1x, out c1y) ||
                    !EvalGenericOffset2D(cNext, workPlane, vOut, r, out c2x, out c2y))
                    return false;

                double fx = c1x - c2x;
                double fy = c1y - c2y;
                double err = Math.Sqrt(fx * fx + fy * fy);
                if (err <= 1e-11)
                {
                    center3d = workPlane.PointAt(0.5 * (c1x + c2x), 0.5 * (c1y + c2y));
                    return true;
                }

                double uPx, uPy, uMx, uMy, vPx, vPy, vMx, vMy;
                if (!EvalGenericOffset2D(cPrev, workPlane, uOut + stepEpsU, r, out uPx, out uPy) ||
                    !EvalGenericOffset2D(cPrev, workPlane, uOut - stepEpsU, r, out uMx, out uMy) ||
                    !EvalGenericOffset2D(cNext, workPlane, vOut + stepEpsV, r, out vPx, out vPy) ||
                    !EvalGenericOffset2D(cNext, workPlane, vOut - stepEpsV, r, out vMx, out vMy))
                    return false;

                double j11 = (uPx - uMx) / (2.0 * stepEpsU);
                double j21 = (uPy - uMy) / (2.0 * stepEpsU);
                double j12 = -(vPx - vMx) / (2.0 * stepEpsV);
                double j22 = -(vPy - vMy) / (2.0 * stepEpsV);

                double det = j11 * j22 - j12 * j21;
                if (Math.Abs(det) <= 1e-14) return false;

                double du = (-fx * j22 + fy * j12) / det;
                double dv = (-j11 * fy + j21 * fx) / det;

                double alpha = 1.0;
                bool accepted = false;
                for (int ls = 0; ls < 6; ls++)
                {
                    double candU = uOut + alpha * du;
                    double candV = vOut + alpha * dv;
                    double nx1, ny1, nx2, ny2;
                    if (EvalGenericOffset2D(cPrev, workPlane, candU, r, out nx1, out ny1) &&
                        EvalGenericOffset2D(cNext, workPlane, candV, r, out nx2, out ny2))
                    {
                        double nErr = Math.Sqrt((nx1 - nx2) * (nx1 - nx2) + (ny1 - ny2) * (ny1 - ny2));
                        if (nErr < err || ls == 5)
                        {
                            uOut = candU;
                            vOut = candV;
                            accepted = true;
                            break;
                        }
                    }
                    alpha *= 0.5;
                }
                if (!accepted) return false;
            }

            double fx1, fy1, fx2, fy2;
            if (EvalGenericOffset2D(cPrev, workPlane, uOut, r, out fx1, out fy1) &&
                EvalGenericOffset2D(cNext, workPlane, vOut, r, out fx2, out fy2) &&
                Math.Sqrt((fx1 - fx2) * (fx1 - fx2) + (fy1 - fy2) * (fy1 - fy2)) <= 1e-8)
            {
                center3d = workPlane.PointAt(0.5 * (fx1 + fx2), 0.5 * (fy1 + fy2));
                return true;
            }

            return false;
        }

        private static bool TryTrimCarrierToCenter(
            PlanarCarrier c, Point3d center3d, double solvedParam, double r,
            out Curve trimmedCurve, out Point3d kissPt)
        {
            trimmedCurve = null;
            kissPt = Point3d.Unset;
            double minRemain = Math.Max(0.05 * c.OrigLength, 1e-6);

            if (c.Kind == CarrierKind.Line)
            {
                kissPt = c.OrigLine3d.ClosestPoint(center3d, false);
                if (c.IsPrevSide)
                {
                    double rem = (kissPt - c.Anchor3d) * c.ForwardDir3d;
                    if (rem <= minRemain) return false;
                    trimmedCurve = new LineCurve(c.Anchor3d, kissPt);
                }
                else
                {
                    double rem = (c.Anchor3d - kissPt) * c.ForwardDir3d;
                    if (rem <= minRemain) return false;
                    trimmedCurve = new LineCurve(kissPt, c.Anchor3d);
                }
                return trimmedCurve.IsValid;
            }

            if (c.Kind == CarrierKind.Arc)
            {
                double denom = c.ArcRadius - c.ArcTurnSign * r;
                if (Math.Abs(denom) <= 1e-9) return false;

                Vector3d radial = (c.ArcRadius / denom) * (center3d - c.OrigArc3d.Center);
                Vector3d inPlaneRadial = radial - (radial * c.OrigArc3d.Plane.ZAxis) * c.OrigArc3d.Plane.ZAxis;
                if (Math.Abs(inPlaneRadial.Length - c.ArcRadius) > 1e-5)
                {
                    if (!inPlaneRadial.Unitize()) return false;
                    inPlaneRadial *= c.ArcRadius;
                }
                kissPt = c.OrigArc3d.Center + inPlaneRadial;

                Arc newArc = new Arc(c.FixedEndPt3d, c.FixedIntoTangent3d, kissPt);
                if (!newArc.IsValid || newArc.Length <= minRemain || newArc.Angle >= 1.92 * Math.PI)
                    return false;

                var ac = new ArcCurve(newArc);
                if (!c.IsPrevSide) ac.Reverse();
                trimmedCurve = ac;
                return trimmedCurve.IsValid;
            }

            if (c.Kind == CarrierKind.Nurbs)
            {
                double tTarget = solvedParam;
                if (double.IsNaN(tTarget))
                {
                    if (!c.ProbeExt.ClosestPoint(center3d, out tTarget))
                        return false;
                }

                Interval origDom = c.OrigNurbs.Domain;
                Interval probeDom = c.ProbeExt.Domain;
                Curve tr = null;

                if (c.IsPrevSide)
                {
                    if (tTarget <= origDom.T0 + RhinoMath.ZeroTolerance || tTarget > probeDom.T1 + RhinoMath.ZeroTolerance)
                        return false;

                    tr = tTarget <= origDom.T1
                        ? c.OrigNurbs.Trim(origDom.T0, tTarget)
                        : c.ProbeExt.Trim(probeDom.T0, Math.Min(tTarget, probeDom.T1));
                }
                else
                {
                    if (tTarget >= origDom.T1 - RhinoMath.ZeroTolerance || tTarget < probeDom.T0 - RhinoMath.ZeroTolerance)
                        return false;

                    tr = tTarget >= origDom.T0
                        ? c.OrigNurbs.Trim(tTarget, origDom.T1)
                        : c.ProbeExt.Trim(Math.Max(tTarget, probeDom.T0), probeDom.T1);
                }

                if (tr == null || !tr.IsValid || tr.GetLength() <= minRemain)
                {
                    tr?.Dispose();
                    return false;
                }

                kissPt = c.IsPrevSide ? tr.PointAtEnd : tr.PointAtStart;
                trimmedCurve = tr;
                return true;
            }

            return false;
        }
    }
}
