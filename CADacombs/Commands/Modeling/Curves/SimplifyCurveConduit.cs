using System;
using System.Collections.Generic;
using System.Drawing;
using Rhino;
using Rhino.Display;
using Rhino.Geometry;
using CADacombs.Core.Curves;

namespace CADacombs.Commands.Modeling.Curves
{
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

    public class SimplifyCrvConduit : DisplayConduit
    {
        public List<Curve> PreviewCurves { get; set; } = new List<Curve>();

        public bool ShowControlPolygon { get; set; } = true;
        public bool ShowContinuity { get; set; } = true;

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
            if (PreviewCurves == null) return;

            foreach (var crv in PreviewCurves)
            {
                if (crv != null) e.IncludeBoundingBox(crv.GetBoundingBox(false));
            }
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

            List<(Point3d Pt, string Label, Color Color)> previewDots = new List<(Point3d, string, Color)>();

            foreach (var previewCurve in PreviewCurves)
            {
                if (previewCurve == null) continue;

                DrawCurveRecursive(e, previewCurve);

                if (ShowContinuity)
                {
                    EvaluateCurve(previewCurve, previewDots);
                }
            }

            foreach (var dot in previewDots)
            {
                e.Display.DrawDot(dot.Pt, dot.Label, dot.Color, Color.Black);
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

        private void EvaluateCurve(Curve crv, List<(Point3d, string, Color)> outDots)
        {
            if (crv is PolylineCurve plc)
            {
                for (int i = 1; i < plc.PointCount - 1; i++)
                    AddDotRecord(outDots, plc.Point(i), "G0");

                if (plc.IsClosed && plc.PointCount >= 3)
                {
                    using (var lastLine = new LineCurve(plc.Point(plc.PointCount - 2), plc.Point(plc.PointCount - 1)))
                    using (var firstLine = new LineCurve(plc.Point(0), plc.Point(1)))
                    {
                        ProcessJoin(lastLine, lastLine.Domain.T1, firstLine, firstLine.Domain.T0, outDots);
                    }
                }
                return;
            }

            if (crv is PolyCurve pc)
            {
                int count = pc.SegmentCount;
                for (int i = 1; i < count; i++)
                {
                    Curve segB = pc.SegmentCurve(i - 1);
                    Curve segA = pc.SegmentCurve(i);
                    ProcessJoin(segB, segB.Domain.T1, segA, segA.Domain.T0, outDots);
                }

                if (pc.IsClosed && count >= 2)
                {
                    Curve lastSeg = pc.SegmentCurve(count - 1);
                    Curve firstSeg = pc.SegmentCurve(0);
                    ProcessJoin(lastSeg, lastSeg.Domain.T1, firstSeg, firstSeg.Domain.T0, outDots);
                }
                else if (pc.IsClosed && count == 1)
                {
                    Curve onlySeg = pc.SegmentCurve(0);
                    ProcessJoin(onlySeg, onlySeg.Domain.T1, onlySeg, onlySeg.Domain.T0, outDots);
                }

                for (int i = 0; i < count; i++)
                {
                    Curve seg = pc.SegmentCurve(i);
                    if (seg is PolylineCurve subPlc)
                    {
                        for (int j = 1; j < subPlc.PointCount - 1; j++)
                            AddDotRecord(outDots, subPlc.Point(j), "G0");
                    }
                    else
                    {
                        EvaluateInnerKnots(seg, outDots);
                    }
                }
                return;
            }

            EvaluateInnerKnots(crv, outDots);

            if (crv.IsClosed)
            {
                ProcessJoin(crv, crv.Domain.Max, crv, crv.Domain.Min, outDots);
            }
        }

        private void EvaluateInnerKnots(Curve crv, List<(Point3d, string, Color)> outDots)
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
                    ProcessJoin(nc, spans[i], nc, spans[i], outDots);
                }
            }
            finally
            {
                if (ownsNc) nc.Dispose();
            }
        }

        private void ProcessJoin(Curve cB, double tB, Curve cA, double tA, List<(Point3d, string, Color)> outDots)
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
                    _g1AngleTolDeg);

                var vB = ContinuityUtils.GetContinuityVectorsAt(ncB, tB, CurveEvaluationSide.Below);
                var vA = ContinuityUtils.GetContinuityVectorsAt(ncA, tA, CurveEvaluationSide.Above);

                if (isGInf)
                {
                    AddDotRecord(outDots, vA.Pt, "G∞");
                    return;
                }

                int? gLevel = ContinuityUtils.GetContinuityLevel(
                    vB, vA, _distTol, _g1AngleTolDeg, _g2PlusAngleTolDeg, _vectMagTolPct);
                AddDotRecord(outDots, vA.Pt, ContinuityUtils.FormatContinuityString(gLevel));
            }
            finally
            {
                if (ownsB) ncB.Dispose();
                if (ownsA) ncA.Dispose();
            }
        }

        private void AddDotRecord(List<(Point3d, string, Color)> outDots, Point3d pt, string label)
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

        private void DrawSingleSegment(DrawEventArgs e, Curve seg)
        {
            if (seg == null) return;

            // Categories match CurveStats 1-to-1: Line, Polyline, Arc, Bezier (single-span non-rational NURBS), NURBS.
            if (seg is LineCurve)
            {
                if (HighlightLines)
                {
                    e.Display.DrawCurve(seg, LineColor, PreviewThickness);
                }
                return;
            }

            if (seg is PolylineCurve)
            {
                if (HighlightPolylines)
                {
                    e.Display.DrawCurve(seg, PolylineColor, PreviewThickness);
                }
                return;
            }

            if (seg is ArcCurve)
            {
                if (HighlightArcs)
                {
                    e.Display.DrawCurve(seg, ArcColor, PreviewThickness);
                }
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
