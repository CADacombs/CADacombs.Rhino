using System;
using System.Collections.Generic;
using System.Globalization;
using Rhino;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;
using CADacombs.Core.Reporting;

namespace CADacombs.Core.Curves
{
    /// <summary>
    /// Shared CLI tolerance-preset submenu, document unit-scaling defaults,
    /// and flat PolyCurve segment helpers for standalone curve conversion commands
    /// (Line, Arc, Bezier, Uniform).
    /// </summary>
    public static class CurveConvertUtils
    {
        public static double GetDocAbsTol(RhinoDoc doc)
        {
            RhinoDoc active = doc ?? RhinoDoc.ActiveDoc;
            return (active != null && active.ModelAbsoluteTolerance > 0.0)
                ? active.ModelAbsoluteTolerance
                : 1e-3;
        }

        public static double GetDefaultDevTol(RhinoDoc doc)
            => CleanScaledDouble(0.1 * GetDocAbsTol(doc));

        public static double GetDefaultMinArcBulge(RhinoDoc doc)
            => CleanScaledDouble(10.0 * GetDocAbsTol(doc));

        public static double GetDefaultMinCurveLength(RhinoDoc doc)
            => CleanScaledDouble(100.0 * GetDocAbsTol(doc));

        public static double GetDefaultAngleTolDeg(RhinoDoc doc)
        {
            RhinoDoc active = doc ?? RhinoDoc.ActiveDoc;
            return (active != null && active.ModelAngleToleranceDegrees > 0.0)
                ? active.ModelAngleToleranceDegrees
                : 1.0;
        }

        /// <summary>
        /// Rounds floating-point scaling noise to 15 significant digits without losing
        /// precision for small scientific tolerances (e.g. 1e-12 scaled to inches).
        /// </summary>
        public static double CleanScaledDouble(double val)
        {
            if (double.IsNaN(val) || double.IsInfinity(val) || val == 0.0)
                return val;

            return double.Parse(val.ToString("G15", CultureInfo.InvariantCulture), CultureInfo.InvariantCulture);
        }

        /// <summary>
        /// Captures the document's unit system and its meters-per-unit scale factor
        /// (including CustomUnits).
        /// </summary>
        public static void CaptureDocumentUnits(RhinoDoc doc, out UnitSystem units, out double metersPerUnit)
        {
            RhinoDoc active = doc ?? RhinoDoc.ActiveDoc;
            if (active == null)
            {
                units = UnitSystem.Unset;
                metersPerUnit = 0.0;
                return;
            }

            units = active.ModelUnitSystem;
            if (units == UnitSystem.None || units == UnitSystem.Unset)
            {
                metersPerUnit = 0.0;
                return;
            }

            if (units == UnitSystem.CustomUnits)
            {
                if (active.GetCustomUnitSystem(true, out _, out double mpu) && mpu > 0.0)
                    metersPerUnit = mpu;
                else
                    metersPerUnit = 0.0;
                return;
            }

            double scaleToMeters = RhinoMath.UnitScale(units, UnitSystem.Meters);
            metersPerUnit = (scaleToMeters > 0.0 && !double.IsNaN(scaleToMeters) && !double.IsInfinity(scaleToMeters))
                ? scaleToMeters
                : 0.0;
        }

        /// <summary>
        /// Computes the scale factor to convert a distance stored in (fromUnits, fromMetersPerUnit)
        /// into toDoc's current unit system. Returns 1.0 when units match or either side is dimensionless.
        /// </summary>
        public static double GetUnitScaleForDocument(
            UnitSystem fromUnits,
            double fromMetersPerUnit,
            RhinoDoc toDoc,
            out UnitSystem toUnits,
            out double toMetersPerUnit)
        {
            CaptureDocumentUnits(toDoc, out toUnits, out toMetersPerUnit);

            if (fromUnits == UnitSystem.Unset || fromUnits == UnitSystem.None ||
                toUnits == UnitSystem.Unset || toUnits == UnitSystem.None)
            {
                return 1.0;
            }

            if (fromUnits == toUnits)
            {
                if (fromUnits != UnitSystem.CustomUnits)
                    return 1.0;

                if (fromMetersPerUnit > 0.0 && toMetersPerUnit > 0.0 &&
                    Math.Abs(fromMetersPerUnit - toMetersPerUnit) > 1e-12 * Math.Max(fromMetersPerUnit, toMetersPerUnit))
                {
                    return fromMetersPerUnit / toMetersPerUnit;
                }
                return 1.0;
            }

            if (fromUnits != UnitSystem.CustomUnits && toUnits != UnitSystem.CustomUnits)
            {
                double directScale = RhinoMath.UnitScale(fromUnits, toUnits);
                return (directScale > 0.0 && !double.IsNaN(directScale) && !double.IsInfinity(directScale))
                    ? directScale
                    : 1.0;
            }

            if (fromMetersPerUnit > 0.0 && toMetersPerUnit > 0.0)
                return fromMetersPerUnit / toMetersPerUnit;

            return 1.0;
        }

        /// <summary>
        /// Updates tracked unit-system state and scales a sticky distance value if the
        /// active document's unit system changed.
        /// </summary>
        public static bool RescaleStickyDistance(
            RhinoDoc doc,
            ref UnitSystem trackedUnits,
            ref double trackedMetersPerUnit,
            ref double value)
        {
            double scale = GetUnitScaleForDocument(
                trackedUnits, trackedMetersPerUnit, doc,
                out UnitSystem curUnits, out double curMpu);

            bool changed = (trackedUnits != curUnits) ||
                           (curUnits == UnitSystem.CustomUnits &&
                            Math.Abs(trackedMetersPerUnit - curMpu) > 1e-12 * Math.Max(1.0, curMpu));

            trackedUnits = curUnits;
            trackedMetersPerUnit = curMpu;

            if (changed && Math.Abs(scale - 1.0) > 1e-12 && value > 0.0)
            {
                value = CleanScaledDouble(value * scale);
                return true;
            }

            return false;
        }

        /// <summary>
        /// Displays the shared DevTolPresets submenu with explicit preset names
        /// and live formatted values for symbolic / model-tolerance-based presets.
        /// </summary>
        public static bool RunDevTolPresetsMenu(RhinoDoc doc, out double selectedTol)
        {
            selectedTol = 0.0;
            double docTol = GetDocAbsTol(doc);
            int prec = doc != null ? doc.ModelDistanceDisplayPrecision : 4;

            double valRh0 = RhinoMath.ZeroTolerance;
            double val1e9 = 1e-9;
            double val1e6 = 1e-6;
            double val01x = CleanScaledDouble(0.1 * docTol);
            double val1x = docTol;
            double val10x = CleanScaledDouble(10.0 * docTol);

            using (var gp = new GetOption())
            {
                gp.SetCommandPrompt("Select deviation tolerance preset");
                gp.AcceptNothing(true);

                int idxRh0 = AddPresetOption(gp, "Rh0", FormatUtils.FormatForReport(valRh0, prec));
                int idx1e9 = AddPresetOption(gp, "1e_9");
                int idx1e6 = AddPresetOption(gp, "1e_6");
                int idx01x = AddPresetOption(gp, "0_1xModelTol", FormatUtils.FormatForReport(val01x, prec));
                int idx1x = AddPresetOption(gp, "ModelTol", FormatUtils.FormatForReport(val1x, prec));
                int idx10x = AddPresetOption(gp, "10xModelTol", FormatUtils.FormatForReport(val10x, prec));

                GetResult res = gp.Get();
                if (res != GetResult.Option)
                    return false;

                var opt = gp.Option();
                if (opt.Index == idxRh0) selectedTol = valRh0;
                else if (opt.Index == idx1e9) selectedTol = val1e9;
                else if (opt.Index == idx1e6) selectedTol = val1e6;
                else if (opt.Index == idx01x) selectedTol = val01x;
                else if (opt.Index == idx1x) selectedTol = val1x;
                else if (opt.Index == idx10x) selectedTol = val10x;
                else return false;

                return true;
            }
        }

        private static int AddPresetOption(GetOption gp, string name, string displayValue = null)
        {
            if (!string.IsNullOrEmpty(displayValue))
            {
                int idx = gp.AddOption(name, displayValue);
                if (idx > 0) return idx;
            }
            return gp.AddOption(name);
        }

        /// <summary>
        /// Recursively extracts leaf segments from a PolyCurve, removing all PolyCurve nesting
        /// while leaving PolylineCurve segments intact as single curves.
        /// Caller owns and must dispose every returned Curve.
        /// </summary>
        public static List<Curve> CollectUnnestedSegments(PolyCurve polyCurve)
        {
            var result = new List<Curve>();
            if (polyCurve == null) return result;
            CollectUnnestedSegmentsRecursive(polyCurve, result);
            return result;
        }

        private static void CollectUnnestedSegmentsRecursive(PolyCurve polyCurve, List<Curve> result)
        {
            for (int i = 0; i < polyCurve.SegmentCount; i++)
            {
                Curve seg = polyCurve.SegmentCurve(i);
                if (seg == null) continue;

                if (seg is PolyCurve nested)
                {
                    CollectUnnestedSegmentsRecursive(nested, result);
                }
                else
                {
                    Curve dup = seg.DuplicateCurve();
                    if (dup != null) result.Add(dup);
                }
            }
        }

        /// <summary>
        /// Builds a flat, un-nested PolyCurve from an ordered list of segment curves,
        /// optionally restoring closure when the source PolyCurve was closed.
        /// Does not take ownership of the input list curves (caller should still dispose them).
        /// </summary>
        public static PolyCurve BuildFlatPolyCurve(
            IReadOnlyList<Curve> segments,
            bool ensureClosed = false,
            double closeTolerance = 0.0)
        {
            if (segments == null || segments.Count == 0)
                return null;

            var poly = new PolyCurve();
            for (int i = 0; i < segments.Count; i++)
            {
                Curve seg = segments[i];
                if (seg == null || !poly.AppendSegment(seg))
                {
                    poly.Dispose();
                    return null;
                }
            }

            poly.RemoveNesting();

            if (ensureClosed && !poly.IsClosed)
            {
                double tol = closeTolerance > 0.0
                    ? closeTolerance
                    : Math.Max(GetDocAbsTol(RhinoDoc.ActiveDoc), 1e-6);
                if (poly.PointAtStart.DistanceTo(poly.PointAtEnd) <= tol)
                    poly.MakeClosed(tol);
            }

            if (!poly.IsValid)
            {
                poly.Dispose();
                return null;
            }

            return poly;
        }

        /// <summary>
        /// Disposes all non-null curves in a list safely.
        /// </summary>
        public static void DisposeAll(IList<Curve> curves)
        {
            if (curves == null) return;
            for (int i = 0; i < curves.Count; i++)
            {
                curves[i]?.Dispose();
            }
            curves.Clear();
        }
    }
}
