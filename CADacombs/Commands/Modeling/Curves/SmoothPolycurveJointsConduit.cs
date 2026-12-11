using System;
using System.Collections.Generic;
using System.Drawing;
using Rhino;
using Rhino.Display;
using Rhino.Geometry;
using CADacombs.Core.Curves;

namespace CADacombs.Commands.Modeling.Curves
{
    public class SmoothCrvJointsConduit : DisplayConduit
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
