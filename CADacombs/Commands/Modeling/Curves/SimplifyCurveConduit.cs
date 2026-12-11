using System;
using System.Collections.Generic;
using System.Drawing;
using Rhino;
using Rhino.Display;
using Rhino.Geometry;
using CADacombs.Core.Curves;

namespace CADacombs.Commands.Modeling.Curves
{
    public enum ContinuityPinMode
    {
        All = 0,
        UnmetOrFallback = 1,
        Off = 2
    }

    public struct MaxDevCalloutInfo
    {
        public bool IsValid { get; set; }
        public double Deviation { get; set; }
        public Point3d OriginalPoint { get; set; }
        public Point3d PreviewPoint { get; set; }
        public int CurveIndex { get; set; }

        public static MaxDevCalloutInfo None => new MaxDevCalloutInfo
        {
            IsValid = false,
            Deviation = 0.0,
            OriginalPoint = Point3d.Unset,
            PreviewPoint = Point3d.Unset,
            CurveIndex = -1
        };
    }

    internal static class CurvePreviewPalette
    {
        public static readonly Color DefaultLineColor = Color.FromArgb(0xAA, 0xFF, 0x66);     // #AAFF66
        public static readonly Color DefaultPolylineColor = Color.FromArgb(0xCC, 0x44, 0xCC); // #CC44CC
        public static readonly Color DefaultArcColor = Color.FromArgb(0xAA, 0xFF, 0xEE);      // #AAFFEE
        public static readonly Color DefaultBezierColor = Color.FromArgb(0x00, 0x88, 0xFF);   // #0088FF
        public static readonly Color DefaultNurbsColor = Color.FromArgb(0xDD, 0x88, 0x55);    // #DD8855

        public static Color LineColor { get; set; } = DefaultLineColor;
        public static Color PolylineColor { get; set; } = DefaultPolylineColor;
        public static Color ArcColor { get; set; } = DefaultArcColor;
        public static Color BezierColor { get; set; } = DefaultBezierColor;
        public static Color NurbsColor { get; set; } = DefaultNurbsColor;

        public static bool ShowLines { get; set; } = true;
        public static bool ShowPolylines { get; set; } = true;
        public static bool ShowArcs { get; set; } = true;
        public static bool ShowBeziers { get; set; } = true;
        public static bool ShowNurbs { get; set; } = true;
    }

    public static class CurvePreviewOverlayHelper
    {
        /// <summary>
        /// Locates the exact worst-case perpendicular deviation pair (origPt on originalCrv, previewPt on previewCrv)
        /// using Curve.GetDistancesBetweenCurves followed by bidirectional ClosestPoint refinement.
        /// </summary>
        public static bool TryFindPairMaxDeviation(
            Curve originalCrv,
            Curve previewCrv,
            double sampleTol,
            out double maxDev,
            out Point3d origPt,
            out Point3d previewPt)
        {
            maxDev = 0.0;
            origPt = Point3d.Unset;
            previewPt = Point3d.Unset;

            if (originalCrv == null || previewCrv == null || ReferenceEquals(originalCrv, previewCrv))
                return false;

            double effTol = sampleTol > RhinoMath.ZeroTolerance ? sampleTol : 1e-4;
            double bestDist = -1.0;
            Point3d bestOrig = Point3d.Unset;
            Point3d bestPrev = Point3d.Unset;

            void ConsiderFromOrig(Point3d pA)
            {
                if (!pA.IsValid) return;
                if (previewCrv.ClosestPoint(pA, out double tB))
                {
                    Point3d pB = previewCrv.PointAt(tB);
                    double d = pA.DistanceTo(pB);
                    if (d > bestDist)
                    {
                        bestDist = d;
                        bestOrig = pA;
                        bestPrev = pB;
                    }
                }
            }

            void ConsiderFromPrev(Point3d pB)
            {
                if (!pB.IsValid) return;
                if (originalCrv.ClosestPoint(pB, out double tA))
                {
                    Point3d pA = originalCrv.PointAt(tA);
                    double d = pA.DistanceTo(pB);
                    if (d > bestDist)
                    {
                        bestDist = d;
                        bestOrig = pA;
                        bestPrev = pB;
                    }
                }
            }

            if (Curve.GetDistancesBetweenCurves(
                    originalCrv, previewCrv, effTol,
                    out double rawMax, out double rawTA, out double rawTB,
                    out _, out _, out _))
            {
                Point3d pA = originalCrv.PointAt(rawTA);
                Point3d pB = previewCrv.PointAt(rawTB);

                ConsiderFromOrig(pA);
                ConsiderFromPrev(pB);

                if (bestOrig.IsValid && bestPrev.IsValid)
                {
                    ConsiderFromPrev(bestPrev);
                    ConsiderFromOrig(bestOrig);
                }
                else if (pA.IsValid && pB.IsValid)
                {
                    bestDist = rawMax;
                    bestOrig = pA;
                    bestPrev = pB;
                }
            }
            else
            {
                const int fallbackSamples = 32;
                Interval domA = originalCrv.Domain;
                Interval domB = previewCrv.Domain;
                for (int i = 0; i <= fallbackSamples; i++)
                {
                    double frac = i / (double)fallbackSamples;
                    ConsiderFromOrig(originalCrv.PointAt(domA.ParameterAt(frac)));
                    ConsiderFromPrev(previewCrv.PointAt(domB.ParameterAt(frac)));
                }
            }

            ConsiderFromOrig(originalCrv.PointAtStart);
            ConsiderFromOrig(originalCrv.PointAtEnd);
            ConsiderFromPrev(previewCrv.PointAtStart);
            ConsiderFromPrev(previewCrv.PointAtEnd);

            if (bestDist > RhinoMath.ZeroTolerance && bestOrig.IsValid && bestPrev.IsValid)
            {
                maxDev = bestDist;
                origPt = bestOrig;
                previewPt = bestPrev;
                return true;
            }

            return false;
        }

        /// <summary>
        /// Locates the worst-case bidirectional Hausdorff deviation pair (origPt on one of originalGroup,
        /// previewPt on previewCrv) when multiple separate curves are chained/joined into a single preview curve.
        /// </summary>
        public static bool TryFindGroupMaxDeviation(
            IReadOnlyList<Curve> originalGroup,
            Curve previewCrv,
            double sampleTol,
            out double maxDev,
            out Point3d origPt,
            out Point3d previewPt)
        {
            maxDev = 0.0;
            origPt = Point3d.Unset;
            previewPt = Point3d.Unset;

            if (originalGroup == null || originalGroup.Count == 0 || previewCrv == null)
                return false;

            if (originalGroup.Count == 1)
                return TryFindPairMaxDeviation(originalGroup[0], previewCrv, sampleTol, out maxDev, out origPt, out previewPt);

            double bestDist = -1.0;
            Point3d bestOrig = Point3d.Unset;
            Point3d bestPrev = Point3d.Unset;
            Curve bestOrigCurve = null;

            void ConsiderOrigPoint(Curve srcCrv, Point3d pA)
            {
                if (!pA.IsValid || srcCrv == null) return;
                if (previewCrv.ClosestPoint(pA, out double tB))
                {
                    Point3d pB = previewCrv.PointAt(tB);
                    double d = pA.DistanceTo(pB);
                    if (d > bestDist)
                    {
                        bestDist = d;
                        bestOrig = pA;
                        bestPrev = pB;
                        bestOrigCurve = srcCrv;
                    }
                }
            }

            void ConsiderPreviewPoint(Point3d pB)
            {
                if (!pB.IsValid) return;
                double minToGroup = double.MaxValue;
                Point3d nearestOrig = Point3d.Unset;
                Curve nearestCrv = null;

                for (int k = 0; k < originalGroup.Count; k++)
                {
                    Curve c = originalGroup[k];
                    if (c == null) continue;
                    if (c.ClosestPoint(pB, out double tA))
                    {
                        Point3d pA = c.PointAt(tA);
                        double d = pB.DistanceTo(pA);
                        if (d < minToGroup)
                        {
                            minToGroup = d;
                            nearestOrig = pA;
                            nearestCrv = c;
                        }
                    }
                }

                if (minToGroup < double.MaxValue && minToGroup > bestDist)
                {
                    bestDist = minToGroup;
                    bestOrig = nearestOrig;
                    bestPrev = pB;
                    bestOrigCurve = nearestCrv;
                }
            }

            // 1. Forward pass: each original member curve -> joined preview curve
            const int perOrigSamples = 48;
            for (int k = 0; k < originalGroup.Count; k++)
            {
                Curve orig = originalGroup[k];
                if (orig == null) continue;
                var ts = orig.DivideByCount(perOrigSamples, true);
                if (ts != null && ts.Length > 0)
                {
                    for (int s = 0; s < ts.Length; s++)
                        ConsiderOrigPoint(orig, orig.PointAt(ts[s]));
                }
                ConsiderOrigPoint(orig, orig.PointAtStart);
                ConsiderOrigPoint(orig, orig.PointAtEnd);
            }

            // 2. Reverse pass: joined preview curve -> union of originalGroup
            int prevSamples = Math.Max(96, 32 * originalGroup.Count);
            var prevTs = previewCrv.DivideByCount(prevSamples, true);
            if (prevTs != null && prevTs.Length > 0)
            {
                for (int s = 0; s < prevTs.Length; s++)
                    ConsiderPreviewPoint(previewCrv.PointAt(prevTs[s]));
            }
            ConsiderPreviewPoint(previewCrv.PointAtStart);
            ConsiderPreviewPoint(previewCrv.PointAtEnd);

            if (previewCrv is PolyCurve prevPc)
            {
                for (int s = 0; s < prevPc.SegmentCount; s++)
                {
                    Curve seg = prevPc.SegmentCurve(s);
                    if (seg != null)
                    {
                        ConsiderPreviewPoint(seg.PointAtStart);
                        ConsiderPreviewPoint(seg.PointAt(seg.Domain.Mid));
                        ConsiderPreviewPoint(seg.PointAtEnd);
                    }
                }
            }

            // 3. Perpendicular ClosestPoint polish on the winning member curve
            if (bestOrigCurve != null && bestOrig.IsValid && bestPrev.IsValid)
            {
                if (previewCrv.ClosestPoint(bestOrig, out double tB1))
                {
                    Point3d pB1 = previewCrv.PointAt(tB1);
                    if (bestOrigCurve.ClosestPoint(pB1, out double tA1))
                    {
                        Point3d pA1 = bestOrigCurve.PointAt(tA1);
                        double d1 = pA1.DistanceTo(pB1);
                        if (d1 >= bestDist)
                        {
                            bestDist = d1;
                            bestOrig = pA1;
                            bestPrev = pB1;
                        }
                    }
                }
            }

            if (bestDist > RhinoMath.ZeroTolerance && bestOrig.IsValid && bestPrev.IsValid)
            {
                maxDev = bestDist;
                origPt = bestOrig;
                previewPt = bestPrev;
                return true;
            }

            return false;
        }

        /// <summary>
        /// Backward-compatible overload: evaluates joint and interior-knot continuity dots together.
        /// </summary>
        public static List<(Point3d Pt, string Label, Color Color)> CollectContinuityPins(
            IList<Curve> previewCurves,
            ContinuityPinMode pinMode,
            int targetContinuityLevel,
            double minKinkAngleDeg,
            double distTol,
            double docG1AngleTolDeg,
            double g2PlusAngleTolDeg = 2.0,
            double vectMagTolPct = 5.0)
        {
            return CollectContinuityDots(
                previewCurves, pinMode, targetContinuityLevel, minKinkAngleDeg,
                distTol, docG1AngleTolDeg, g2PlusAngleTolDeg, vectMagTolPct,
                showInternalKnots: pinMode != ContinuityPinMode.Off,
                filterInternalKnotsByMode: true);
        }

        /// <summary>
        /// Evaluates true-joint continuity dots (filtered by pinMode) and optional NURBS internal-knot
        /// continuity dots independently across previewCurves.
        /// </summary>
        public static List<(Point3d Pt, string Label, Color Color)> CollectContinuityDots(
            IList<Curve> previewCurves,
            ContinuityPinMode pinMode,
            int targetContinuityLevel,
            double minKinkAngleDeg,
            double distTol,
            double docG1AngleTolDeg,
            double g2PlusAngleTolDeg,
            double vectMagTolPct,
            bool showInternalKnots,
            bool filterInternalKnotsByMode = false)
        {
            var dots = new List<(Point3d Pt, string Label, Color Color)>();
            if (previewCurves == null || previewCurves.Count == 0 ||
                (pinMode == ContinuityPinMode.Off && !showInternalKnots))
            {
                return dots;
            }

            // In UnmetOrFallback mode, use a strict tangent tolerance (<= 0.05 deg) so sub-degree
            // unsmoothed kinks (e.g. 0.25 deg < 1.0 deg doc angle tol) are surfaced rather than hidden.
            double jointG1AngTol = pinMode == ContinuityPinMode.UnmetOrFallback
                ? Math.Min(docG1AngleTolDeg, 0.05)
                : docG1AngleTolDeg;

            ContinuityPinMode knotMode = filterInternalKnotsByMode ? pinMode : ContinuityPinMode.All;
            double knotG1AngTol = knotMode == ContinuityPinMode.UnmetOrFallback
                ? Math.Min(docG1AngleTolDeg, 0.05)
                : docG1AngleTolDeg;

            int effTarget = Math.Max(1, targetContinuityLevel);

            for (int i = 0; i < previewCurves.Count; i++)
            {
                Curve previewCurve = previewCurves[i];
                if (previewCurve == null) continue;
                EvaluateCurvePins(
                    previewCurve, dots, pinMode, showInternalKnots, knotMode, effTarget, minKinkAngleDeg,
                    distTol, jointG1AngTol, knotG1AngTol, g2PlusAngleTolDeg, vectMagTolPct);
            }

            return dots;
        }

        private static void EvaluateCurvePins(
            Curve crv,
            List<(Point3d, string, Color)> outDots,
            ContinuityPinMode jointMode,
            bool showInternalKnots,
            ContinuityPinMode knotMode,
            int targetLevel,
            double minKinkAngleDeg,
            double distTol,
            double jointG1AngTolDeg,
            double knotG1AngTolDeg,
            double g2PlusAngTolDeg,
            double vectMagTolPct)
        {
            bool showJoints = jointMode != ContinuityPinMode.Off;

            if (crv is PolylineCurve plc)
            {
                if (!showJoints) return;

                EmitPolylineInteriorPins(plc, outDots, jointMode, minKinkAngleDeg);

                if (plc.IsClosed && plc.PointCount >= 3)
                {
                    using (var lastLine = new LineCurve(plc.Point(plc.PointCount - 2), plc.Point(plc.PointCount - 1)))
                    using (var firstLine = new LineCurve(plc.Point(0), plc.Point(1)))
                    {
                        ProcessJoinPin(
                            lastLine, lastLine.Domain.T1, firstLine, firstLine.Domain.T0,
                            outDots, jointMode, targetLevel, minKinkAngleDeg,
                            distTol, jointG1AngTolDeg, g2PlusAngTolDeg, vectMagTolPct);
                    }
                }
                return;
            }

            if (crv is PolyCurve pc)
            {
                int count = pc.SegmentCount;
                if (showJoints)
                {
                    for (int i = 1; i < count; i++)
                    {
                        Curve segB = pc.SegmentCurve(i - 1);
                        Curve segA = pc.SegmentCurve(i);
                        ProcessJoinPin(
                            segB, segB.Domain.T1, segA, segA.Domain.T0,
                            outDots, jointMode, targetLevel, minKinkAngleDeg,
                            distTol, jointG1AngTolDeg, g2PlusAngTolDeg, vectMagTolPct);
                    }

                    if (pc.IsClosed && count >= 2)
                    {
                        Curve lastSeg = pc.SegmentCurve(count - 1);
                        Curve firstSeg = pc.SegmentCurve(0);
                        ProcessJoinPin(
                            lastSeg, lastSeg.Domain.T1, firstSeg, firstSeg.Domain.T0,
                            outDots, jointMode, targetLevel, minKinkAngleDeg,
                            distTol, jointG1AngTolDeg, g2PlusAngTolDeg, vectMagTolPct);
                    }
                    else if (pc.IsClosed && count == 1)
                    {
                        Curve onlySeg = pc.SegmentCurve(0);
                        ProcessJoinPin(
                            onlySeg, onlySeg.Domain.T1, onlySeg, onlySeg.Domain.T0,
                            outDots, jointMode, targetLevel, minKinkAngleDeg,
                            distTol, jointG1AngTolDeg, g2PlusAngTolDeg, vectMagTolPct);
                    }
                }

                for (int i = 0; i < count; i++)
                {
                    Curve seg = pc.SegmentCurve(i);
                    if (seg is PolylineCurve subPlc)
                    {
                        if (showJoints)
                            EmitPolylineInteriorPins(subPlc, outDots, jointMode, minKinkAngleDeg);
                    }
                    else if (showInternalKnots)
                    {
                        EvaluateInnerKnotPins(
                            seg, outDots, knotMode, targetLevel, minKinkAngleDeg,
                            distTol, knotG1AngTolDeg, g2PlusAngTolDeg, vectMagTolPct);
                    }
                }
                return;
            }

            if (showInternalKnots)
            {
                EvaluateInnerKnotPins(
                    crv, outDots, knotMode, targetLevel, minKinkAngleDeg,
                    distTol, knotG1AngTolDeg, g2PlusAngTolDeg, vectMagTolPct);
            }

            if (showJoints && crv.IsClosed)
            {
                ProcessJoinPin(
                    crv, crv.Domain.Max, crv, crv.Domain.Min,
                    outDots, jointMode, targetLevel, minKinkAngleDeg,
                    distTol, jointG1AngTolDeg, g2PlusAngTolDeg, vectMagTolPct);
            }
        }

        private static void EmitPolylineInteriorPins(
            PolylineCurve plc,
            List<(Point3d, string, Color)> outDots,
            ContinuityPinMode pinMode,
            double minKinkAngleDeg)
        {
            for (int i = 1; i < plc.PointCount - 1; i++)
            {
                Point3d pt = plc.Point(i);
                if (pinMode == ContinuityPinMode.UnmetOrFallback)
                {
                    Vector3d vPrev = pt - plc.Point(i - 1);
                    Vector3d vNext = plc.Point(i + 1) - pt;
                    double turnDeg = (!vPrev.IsTiny() && !vNext.IsTiny())
                        ? RhinoMath.ToDegrees(Vector3d.VectorAngle(vPrev, vNext))
                        : 180.0;

                    // Hide intentional polyline corners (>= minKinkAngleDeg) and zero-angle collinear vertices
                    if (turnDeg >= minKinkAngleDeg || turnDeg <= 1e-4)
                        continue;
                }

                AddDotRecord(outDots, pt, "G0");
            }
        }

        private static void EvaluateInnerKnotPins(
            Curve crv,
            List<(Point3d, string, Color)> outDots,
            ContinuityPinMode pinMode,
            int targetLevel,
            double minKinkAngleDeg,
            double distTol,
            double g1AngTolDeg,
            double g2PlusAngTolDeg,
            double vectMagTolPct)
        {
            if (crv == null || crv is PolylineCurve || crv is LineCurve || crv is ArcCurve) return;

            NurbsCurve nc = crv as NurbsCurve ?? crv.ToNurbsCurve();
            if (nc == null) return;
            bool ownsNc = !ReferenceEquals(nc, crv);

            try
            {
                double[] spans = nc.SpanVector();
                if (spans == null || spans.Length <= 2) return;

                for (int i = 1; i < spans.Length - 1; i++)
                {
                    ProcessJoinPin(
                        nc, spans[i], nc, spans[i],
                        outDots, pinMode, targetLevel, minKinkAngleDeg,
                        distTol, g1AngTolDeg, g2PlusAngTolDeg, vectMagTolPct);
                }
            }
            finally
            {
                if (ownsNc) nc.Dispose();
            }
        }

        private static void ProcessJoinPin(
            Curve cB,
            double tB,
            Curve cA,
            double tA,
            List<(Point3d, string, Color)> outDots,
            ContinuityPinMode pinMode,
            int targetLevel,
            double minKinkAngleDeg,
            double distTol,
            double g1AngTolDeg,
            double g2PlusAngTolDeg,
            double vectMagTolPct)
        {
            if (cB == null || cA == null) return;

            NurbsCurve ncB = cB as NurbsCurve ?? cB.ToNurbsCurve();
            NurbsCurve ncA = cA as NurbsCurve ?? cA.ToNurbsCurve();
            bool ownsB = ncB != null && !ReferenceEquals(ncB, cB);
            bool ownsA = ncA != null && !ReferenceEquals(ncA, cA);

            try
            {
                if (ncB == null || ncA == null) return;

                bool isGInf = ContinuityUtils.IsGInfinity(
                    ncA, tA, CurveEvaluationSide.Above,
                    ncB, tB, CurveEvaluationSide.Below,
                    g1AngTolDeg);

                var vB = ContinuityUtils.GetContinuityVectorsAt(ncB, tB, CurveEvaluationSide.Below);
                var vA = ContinuityUtils.GetContinuityVectorsAt(ncA, tA, CurveEvaluationSide.Above);

                if (isGInf)
                {
                    if (pinMode == ContinuityPinMode.All)
                        AddDotRecord(outDots, vA.Pt, "G∞");
                    return;
                }

                int? gLevel = ContinuityUtils.GetContinuityLevel(
                    vB, vA, distTol, g1AngTolDeg, g2PlusAngTolDeg, vectMagTolPct);

                int achieved = !gLevel.HasValue ? -1 : gLevel.Value;
                if (ReferenceEquals(cB, cA) && !vB.Tangent.IsTiny() && !vA.Tangent.IsTiny() &&
                    Math.Abs(tB - tA) <= 1e-12 * Math.Max(1.0, Math.Abs(tB)))
                {
                    int floorLvl = GetInteriorKnotParametricFloor(ncB, tB);
                    if (floorLvl > achieved)
                    {
                        achieved = floorLvl;
                        gLevel = floorLvl;
                    }
                }
                if (pinMode == ContinuityPinMode.UnmetOrFallback)
                {
                    if (achieved >= targetLevel)
                        return;

                    if (achieved == 0)
                    {
                        double kinkDeg = (!vB.Tangent.IsTiny() && !vA.Tangent.IsTiny())
                            ? RhinoMath.ToDegrees(Vector3d.VectorAngle(vB.Tangent, vA.Tangent))
                            : 180.0;
                        if (kinkDeg >= minKinkAngleDeg)
                            return;
                    }
                }

                Point3d pinPt = !gLevel.HasValue ? 0.5 * (vB.Pt + vA.Pt) : vA.Pt;
                AddDotRecord(outDots, pinPt, ContinuityUtils.FormatContinuityString(gLevel));
            }
            finally
            {
                if (ownsB) ncB.Dispose();
                if (ownsA) ncA.Dispose();
            }
        }

        internal static int GetInteriorKnotParametricFloor(NurbsCurve nc, double t)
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

        private static void AddDotRecord(List<(Point3d, string, Color)> outDots, Point3d pt, string label)
        {
            Color color = Color.Gray;
            if (label == "Gap") color = Color.DarkRed;
            else if (label == "G0") color = Color.Red;
            else if (label == "G1") color = Color.Gold;
            else if (label == "G2") color = Color.YellowGreen;
            else if (label == "G3+") color = Color.LimeGreen;
            else if (label == "G∞") color = Color.Cyan;

            outDots.Add((pt, label, color));
        }

        public static void IncludeOverlayBoundingBox(
            CalculateBoundingBoxEventArgs e,
            IList<Curve> previewCurves,
            bool showMaxDevCallout,
            MaxDevCalloutInfo callout)
        {
            BoundingBox unionBox = BoundingBox.Empty;
            if (previewCurves != null)
            {
                for (int i = 0; i < previewCurves.Count; i++)
                {
                    Curve crv = previewCurves[i];
                    if (crv != null)
                    {
                        BoundingBox cb = crv.GetBoundingBox(false);
                        unionBox.Union(cb);
                        e.IncludeBoundingBox(cb);
                    }
                }
            }

            if (showMaxDevCallout && callout.IsValid)
            {
                var devBox = new BoundingBox(callout.OriginalPoint, callout.PreviewPoint);
                double pad = unionBox.IsValid ? Math.Max(0.05 * unionBox.Diagonal.Length, 1e-3) : 1.0;
                devBox.Inflate(pad);
                e.IncludeBoundingBox(devBox);
            }
        }

        public static void DrawMaxDevCallout(DrawEventArgs e, MaxDevCalloutInfo info, string labelText)
        {
            if (!info.IsValid || string.IsNullOrEmpty(labelText))
                return;

            Color strokeColor = Color.FromArgb(235, 20, 145);
            Color badgeFill = Color.FromArgb(255, 115, 205);

            double segDist = info.OriginalPoint.DistanceTo(info.PreviewPoint);
            if (segDist > RhinoMath.ZeroTolerance)
            {
                e.Display.DrawLine(info.OriginalPoint, info.PreviewPoint, Color.Black, 4);
                e.Display.DrawLine(info.OriginalPoint, info.PreviewPoint, strokeColor, 2);
                e.Display.DrawPoint(info.OriginalPoint, PointStyle.Circle, 5, strokeColor);
            }

            e.Display.DrawPoint(info.PreviewPoint, PointStyle.RoundControlPoint, 5, badgeFill);

            Point3d badgePt = info.PreviewPoint;
            if (e.Viewport.GetWorldToScreenScale(info.PreviewPoint, out double pxPerUnit) && pxPerUnit > 1e-12)
            {
                Vector3d camZ = e.Viewport.CameraZ;
                Vector3d offsetDir = info.PreviewPoint - info.OriginalPoint;
                offsetDir -= (offsetDir * camZ) * camZ;

                if (!offsetDir.Unitize())
                {
                    offsetDir = e.Viewport.CameraY + e.Viewport.CameraX;
                    if (!offsetDir.Unitize())
                        offsetDir = Vector3d.YAxis;
                }

                badgePt = info.PreviewPoint + (24.0 / pxPerUnit) * offsetDir;
                e.Display.DrawLine(info.PreviewPoint, badgePt, strokeColor, 2);
            }

            e.Display.DrawDot(badgePt, labelText, badgeFill, Color.Black);
        }

        public static void ZoomViewportToCallout(RhinoDoc doc, MaxDevCalloutInfo info, IEnumerable<Curve> contextCurves)
        {
            if (doc == null || !info.IsValid) return;
            var view = doc.Views.ActiveView;
            if (view == null) return;

            BoundingBox ctxBox = BoundingBox.Empty;
            if (contextCurves != null)
            {
                foreach (var c in contextCurves)
                {
                    if (c != null) ctxBox.Union(c.GetBoundingBox(false));
                }
            }

            double ctxDiag = ctxBox.IsValid ? ctxBox.Diagonal.Length : 0.0;
            double docTol = CurveConvertUtils.GetDocAbsTol(doc);
            double devSpan = info.OriginalPoint.DistanceTo(info.PreviewPoint);
            double halfExtent = Math.Max(devSpan * 4.0, Math.Max(ctxDiag * 0.08, 20.0 * docTol));
            if (halfExtent <= RhinoMath.ZeroTolerance) halfExtent = 1.0;

            Point3d mid = 0.5 * (info.OriginalPoint + info.PreviewPoint);
            Vector3d ext = new Vector3d(halfExtent, halfExtent, halfExtent);
            var zoomBox = new BoundingBox(mid - ext, mid + ext);

            view.ActiveViewport.ZoomBoundingBox(zoomBox);
            doc.Views.Redraw();
        }
    }

    public class SimplifyCrvConduit : DisplayConduit
    {
        private ContinuityPinMode _jointPinMode = ContinuityPinMode.All;

        public List<Curve> PreviewCurves { get; set; } = new List<Curve>();

        public bool ShowControlPolygon { get; set; } = true;

        public ContinuityPinMode JointPinMode
        {
            get => _jointPinMode;
            set => _jointPinMode = value;
        }

        public bool ShowInternalKnotDots { get; set; } = true;

        public bool ShowContinuity
        {
            get => _jointPinMode != ContinuityPinMode.Off;
            set => _jointPinMode = value
                ? (_jointPinMode == ContinuityPinMode.Off ? ContinuityPinMode.All : _jointPinMode)
                : ContinuityPinMode.Off;
        }

        public int TargetContinuityLevel { get; set; } = 2;
        public double MinKinkAngleDeg { get; set; } = 5.0;

        public bool ShowMaxDevCallout { get; set; } = true;
        public MaxDevCalloutInfo MaxDevCallout { get; set; } = MaxDevCalloutInfo.None;
        public string MaxDevCalloutText { get; set; } = string.Empty;

        public bool HighlightLines { get; set; } = CurvePreviewPalette.ShowLines;
        public bool HighlightPolylines { get; set; } = CurvePreviewPalette.ShowPolylines;
        public bool HighlightArcs { get; set; } = CurvePreviewPalette.ShowArcs;
        public bool HighlightBeziers { get; set; } = CurvePreviewPalette.ShowBeziers;
        public bool HighlightNurbs { get; set; } = CurvePreviewPalette.ShowNurbs;

        public Color LineColor { get; set; } = CurvePreviewPalette.LineColor;
        public Color PolylineColor { get; set; } = CurvePreviewPalette.PolylineColor;
        public Color ArcColor { get; set; } = CurvePreviewPalette.ArcColor;
        public Color BezierColor { get; set; } = CurvePreviewPalette.BezierColor;
        public Color NurbsColor { get; set; } = CurvePreviewPalette.NurbsColor;

        public int PreviewThickness { get; set; } = 5;

        private double _distTol = 1e-3;
        private double _g1AngleTolDeg = 1.0;
        private double _g2PlusAngleTolDeg = 2.0;
        private double _vectMagTolPct = 5.0;

        protected override void CalculateBoundingBox(CalculateBoundingBoxEventArgs e)
        {
            base.CalculateBoundingBox(e);
            CurvePreviewOverlayHelper.IncludeOverlayBoundingBox(e, PreviewCurves, ShowMaxDevCallout, MaxDevCallout);
        }

        protected override void PostDrawObjects(DrawEventArgs e)
        {
            base.PostDrawObjects(e);
            if (PreviewCurves == null || PreviewCurves.Count == 0) return;

            if (RhinoDoc.ActiveDoc != null)
            {
                _distTol = RhinoDoc.ActiveDoc.ModelAbsoluteTolerance;
                _g1AngleTolDeg = RhinoDoc.ActiveDoc.ModelAngleToleranceDegrees;
            }

            foreach (var previewCurve in PreviewCurves)
            {
                if (previewCurve == null) continue;
                DrawCurveRecursive(e, previewCurve);
            }

            if (_jointPinMode != ContinuityPinMode.Off || ShowInternalKnotDots)
            {
                var previewDots = CurvePreviewOverlayHelper.CollectContinuityDots(
                    PreviewCurves, _jointPinMode, TargetContinuityLevel, MinKinkAngleDeg,
                    _distTol, _g1AngleTolDeg, _g2PlusAngleTolDeg, _vectMagTolPct,
                    ShowInternalKnotDots, filterInternalKnotsByMode: false);

                foreach (var dot in previewDots)
                {
                    e.Display.DrawDot(dot.Pt, dot.Label, dot.Color, Color.Black);
                }
            }

            if (ShowMaxDevCallout && MaxDevCallout.IsValid)
            {
                CurvePreviewOverlayHelper.DrawMaxDevCallout(e, MaxDevCallout, MaxDevCalloutText);
            }
        }

        private void DrawCurveRecursive(DrawEventArgs e, Curve crv)
        {
            if (crv == null) return;

            if (crv is PolyCurve pc)
            {
                for (int i = 0; i < pc.SegmentCount; i++)
                {
                    DrawCurveRecursive(e, pc.SegmentCurve(i));
                }
            }
            else
            {
                DrawSingleSegment(e, crv);
            }
        }

        private void DrawSingleSegment(DrawEventArgs e, Curve seg)
        {
            if (seg == null) return;

            if (seg is LineCurve)
            {
                if (HighlightLines)
                    e.Display.DrawCurve(seg, LineColor, PreviewThickness);
                return;
            }

            if (seg is PolylineCurve)
            {
                if (HighlightPolylines)
                    e.Display.DrawCurve(seg, PolylineColor, PreviewThickness);
                return;
            }

            if (seg is ArcCurve)
            {
                if (HighlightArcs)
                    e.Display.DrawCurve(seg, ArcColor, PreviewThickness);
                return;
            }

            bool isBezier = seg is NurbsCurve bezNc && bezNc.SpanCount == 1 && !bezNc.IsRational;
            if (isBezier)
            {
                if (HighlightBeziers)
                {
                    e.Display.DrawCurve(seg, BezierColor, PreviewThickness);
                    DrawControlPolygonIfEnabled(e, seg);
                }
                return;
            }

            if (HighlightNurbs)
            {
                e.Display.DrawCurve(seg, NurbsColor, PreviewThickness);
                DrawControlPolygonIfEnabled(e, seg);
            }
        }

        private void DrawControlPolygonIfEnabled(DrawEventArgs e, Curve seg)
        {
            if (!ShowControlPolygon) return;

            NurbsCurve nc = seg as NurbsCurve ?? seg.ToNurbsCurve();
            bool ownsNc = nc != null && !ReferenceEquals(nc, seg);
            try
            {
                if (nc != null)
                {
                    for (int k = 0; k < nc.Points.Count - 1; k++)
                    {
                        e.Display.DrawLine(nc.Points[k].Location, nc.Points[k + 1].Location, Color.DarkGray);
                        e.Display.DrawPoint(nc.Points[k].Location, PointStyle.ControlPoint, 3, Color.White);
                    }
                    if (nc.Points.Count > 0)
                    {
                        e.Display.DrawPoint(nc.Points[nc.Points.Count - 1].Location, PointStyle.ControlPoint, 3, Color.White);
                    }
                }
            }
            finally
            {
                if (ownsNc) nc.Dispose();
            }
        }
    }
}
