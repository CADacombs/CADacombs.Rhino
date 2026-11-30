using System;
using System.Collections.Generic;
using System.Drawing;
using Rhino;
using Rhino.Display;
using Rhino.Geometry;
using CADacombs.Core.Curves;

namespace CADacombs.Commands.Modeling.Curves
{
    public class SimplifyCrvConduit : DisplayConduit
    {
        public List<Curve> PreviewCurves { get; set; } = new List<Curve>();

        public bool ShowControlPolygon { get; set; } = true;
        public bool ShowContinuity { get; set; } = true;

        public bool HighlightLines { get; set; } = true;
        public bool HighlightArcs { get; set; } = true;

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

                if (previewCurve is PolyCurve pc)
                {
                    for (int i = 0; i < pc.SegmentCount; i++)
                    {
                        using (Curve seg = pc.SegmentCurve(i))
                        {
                            DrawSingleSegment(e, seg);
                        }
                    }
                }
                else
                {
                    DrawSingleSegment(e, previewCurve);
                }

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
                    using (Curve segB = pc.SegmentCurve(i - 1))
                    using (Curve segA = pc.SegmentCurve(i))
                    {
                        ProcessJoin(segB, segB.Domain.T1, segA, segA.Domain.T0, outDots);
                    }
                }

                if (pc.IsClosed && count >= 2)
                {
                    using (Curve lastSeg = pc.SegmentCurve(count - 1))
                    using (Curve firstSeg = pc.SegmentCurve(0))
                    {
                        ProcessJoin(lastSeg, lastSeg.Domain.T1, firstSeg, firstSeg.Domain.T0, outDots);
                    }
                }
                else if (pc.IsClosed && count == 1)
                {
                    using (Curve onlySeg = pc.SegmentCurve(0))
                    {
                        ProcessJoin(onlySeg, onlySeg.Domain.T1, onlySeg, onlySeg.Domain.T0, outDots);
                    }
                }

                for (int i = 0; i < count; i++)
                {
                    using (Curve seg = pc.SegmentCurve(i))
                    {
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

            // Strict primitive checks match CurveStats and PolylineOutputLogic so the preview
            // immediately distinguishes preserved Line/Arc primitives from NURBS conversions.
            bool isLineSegment = seg is LineCurve || seg is PolylineCurve;
            bool isArcSegment = !isLineSegment && seg is ArcCurve;

            if (isLineSegment && HighlightLines)
            {
                e.Display.DrawCurve(seg, Color.LimeGreen, PreviewThickness);
            }
            else if (isArcSegment && HighlightArcs)
            {
                Color feedbackColor = Rhino.ApplicationSettings.AppearanceSettings.FeedbackColor;
                e.Display.DrawCurve(seg, feedbackColor, PreviewThickness);
            }
            else
            {
                e.Display.DrawCurve(seg, Color.White, 3);

                if (ShowControlPolygon)
                {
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
                            e.Display.DrawPoint(nc.Points[nc.Points.Count - 1].Location, PointStyle.ControlPoint, 3, Color.White);
                        }
                    }
                    finally
                    {
                        if (ownsNc) nc.Dispose();
                    }
                }
            }
        }
    }
}