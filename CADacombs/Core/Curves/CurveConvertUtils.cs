using System;
using System.Collections.Generic;
using Rhino;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;
using CADacombs.Core.Reporting;

namespace CADacombs.Core.Curves
{
    /// <summary>
    /// Shared CLI tolerance-preset submenu and flat PolyCurve segment helpers
    /// for standalone curve conversion commands (Line, Arc, Bezier, Uniform).
    /// </summary>
    public static class CurveConvertUtils
    {
        /// <summary>
        /// Displays the shared DevTolPresets submenu with explicit preset names
        /// and live formatted values for symbolic / model-tolerance-based presets.
        /// </summary>
        public static bool RunDevTolPresetsMenu(RhinoDoc doc, out double selectedTol)
        {
            selectedTol = 0.0;
            double docTol = doc != null ? doc.ModelAbsoluteTolerance : 1e-3;
            int prec = doc != null ? doc.ModelDistanceDisplayPrecision : 4;

            double valRh0 = RhinoMath.ZeroTolerance;
            double val1e9 = 1e-9;
            double val1e6 = 1e-6;
            double val01x = 0.1 * docTol;
            double val1x = docTol;
            double val10x = 10.0 * docTol;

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
        /// Builds a flat, un-nested PolyCurve from an ordered list of segment curves.
        /// Does not take ownership of the input list curves (caller should still dispose them).
        /// </summary>
        public static PolyCurve BuildFlatPolyCurve(IReadOnlyList<Curve> segments)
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
