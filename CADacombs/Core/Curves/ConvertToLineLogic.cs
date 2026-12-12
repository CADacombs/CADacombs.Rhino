using System;
using System.Collections.Generic;
using System.Linq;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;
using CADacombs.Core.Reporting;

namespace CADacombs.Core.Curves
{
    public static class ConvertToLineLogic
    {
        public static (LineCurve lineCurve, double deviation, string log) GetLineCurve(
            GeometryBase geom,
            double docTol,
            double? overrideDevTol = null,
            double? overrideMinLen = null,
            bool? overrideTolByRatio = null,
            bool? overrideProcessArcs = null)
        {
            if (geom == null)
                return (null, 0.0, "Geometry not found! It will be skipped.");

            Rhino.Geometry.Curve crv = geom as Rhino.Geometry.Curve;
            bool ownsCrv = false;
            if (geom is BrepEdge edge)
            {
                crv = edge.DuplicateCurve();
                ownsCrv = true;
            }

            if (crv == null)
                return (null, 0.0, "Geometry is not a curve or BrepEdge.");

            try
            {
                if (crv is LineCurve)
                    return (null, 0.0, "Skipped LineCurve.");

                if (crv.IsClosed)
                    return (null, 0.0, $"Skipped closed {crv.GetType().Name}.");

                bool processArcs = overrideProcessArcs ?? ConvertToLineOptions.ProcessArcs;

                if (!processArcs && crv is ArcCurve)
                    return (null, 0.0, "Skipped ArcCurve.");

                if (!processArcs && crv.IsArc(docTol))
                    return (null, 0.0, "Skipped NurbsCurve that can be converted to ArcCurve within tolerance.");

                // INVARIANT: OpenNURBS PolyCurve.IsArc(tol) returns false for multi-segment co-circular PolyCurves.
                // Check IsPolyCurveSingleArc whenever !processArcs so split shallow arcs never collapse to a LineCurve.
                if (!processArcs && crv is PolyCurve arcPoly && IsPolyCurveSingleArc(arcPoly, docTol))
                    return (null, 0.0, "Skipped PolyCurve composed of co-circular arc segments.");

                var lineCurve = new LineCurve(crv.PointAtStart, crv.PointAtEnd);
                double lineLength = lineCurve.GetLength();

                double minLen = overrideMinLen ?? ConvertToLineOptions.MinNewCrvLen;
                if (lineLength < minLen)
                {
                    lineCurve.Dispose();
                    return (null, 0.0, "Curve is too short.");
                }

                double devTol = overrideDevTol ?? ConvertToLineOptions.DevTol;
                bool useTolByRatio = overrideTolByRatio ?? ConvertToLineOptions.TolByRatio;
                double effDocTol = docTol > RhinoMath.ZeroTolerance ? docTol : 1e-4;
                double sampleTol = useTolByRatio
                    ? Math.Max(1e-7, 0.1 * effDocTol)
                    : Math.Max(1e-7, Math.Min(0.1 * devTol, 0.1 * effDocTol));

                bool success = Rhino.Geometry.Curve.GetDistancesBetweenCurves(crv, lineCurve, sampleTol, out double maxDev, out _, out _, out _, out _, out _);
                if (!success)
                {
                    lineCurve.Dispose();
                    return (null, 0.0, "Deviation could not be determined by GetDistancesBetweenCurves.");
                }

                int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;

                if (useTolByRatio)
                {
                    double ratio = maxDev > 0.0 ? lineLength / maxDev : double.MaxValue;
                    if (ratio < ConvertToLineOptions.TolRatio)
                    {
                        lineCurve.Dispose();
                        return (null, maxDev, $"Ratio ({ratio:F1}) is less than minimum ratio tolerance ({ConvertToLineOptions.TolRatio:F1}).");
                    }
                }
                else
                {
                    if (maxDev > devTol)
                    {
                        lineCurve.Dispose();
                        return (null, maxDev, $"Required tolerance ({FormatUtils.FormatForReport(maxDev, prec)}) exceeds maximum allowed deviation ({FormatUtils.FormatForReport(devTol, prec)}).");
                    }
                }

                return (lineCurve, maxDev, null);
            }
            finally
            {
                if (ownsCrv) crv.Dispose();
            }
        }

        public static Result Execute(RhinoDoc doc, ObjRef[] objRefs)
        {
            var devs = new List<double>();
            var failedDevs = new List<double>();
            var logs = new List<string>();
            var newObjectIds = new List<Guid>();
            int replacedCount = 0;
            int addedCount = 0;
            int convertedPolySegCount = 0;
            int prec = doc.ModelDistanceDisplayPrecision;

            for (int i = 0; i < objRefs.Length; i++)
            {
                ObjRef objRef = objRefs[i];
                RhinoApp.SetCommandPrompt($"Processing curve {i + 1} of {objRefs.Length}...");

                bool isBrepEdge = objRef.Edge() != null ||
                                  objRef.GeometryComponentIndex.ComponentIndexType == ComponentIndexType.BrepEdge;

                GeometryBase geom = objRef.Geometry();
                Curve inputCrv = null;
                bool ownsInputCrv = false;
                if (geom is BrepEdge edge)
                {
                    inputCrv = edge.DuplicateCurve();
                    ownsInputCrv = true;
                }
                else
                {
                    inputCrv = geom as Curve;
                }

                try
                {
                    if (ConvertToLineOptions.PolycurveModeSegments && inputCrv is PolyCurve pc)
                    {
                        var leafSegs = CurveConvertUtils.CollectUnnestedSegments(pc);
                        var outSegs = new List<Curve>(leafSegs.Count);
                        var segSuccessDevs = new List<double>();
                        int segConverted = 0;

                        try
                        {
                            for (int s = 0; s < leafSegs.Count; s++)
                            {
                                Curve seg = leafSegs[s];
                                leafSegs[s] = null;

                                var (segLine, segDev, segLog) = GetLineCurve(seg, doc.ModelAbsoluteTolerance);
                                if (segLine != null)
                                {
                                    outSegs.Add(segLine);
                                    seg.Dispose();
                                    segSuccessDevs.Add(segDev);
                                    segConverted++;
                                }
                                else
                                {
                                    outSegs.Add(seg);
                                    if (!ConvertToLineOptions.TolByRatio && segDev > 0.0)
                                        failedDevs.Add(segDev);
                                    else if (segLog != null)
                                        logs.Add(segLog);
                                }
                            }

                            if (segConverted == 0)
                                continue;

                            using (PolyCurve outPoly = CurveConvertUtils.BuildFlatPolyCurve(outSegs, pc.IsClosed, Math.Max(doc.ModelAbsoluteTolerance, 1e-6)))
                            {
                                if (outPoly == null)
                                {
                                    logs.Add("Failed to assemble converted PolyCurve.");
                                    continue;
                                }

                                if (CommitCurve(doc, objRef, outPoly, isBrepEdge, newObjectIds, ref replacedCount, ref addedCount, logs))
                                {
                                    devs.AddRange(segSuccessDevs);
                                    convertedPolySegCount += segConverted;
                                }
                            }
                        }
                        finally
                        {
                            CurveConvertUtils.DisposeAll(leafSegs);
                            CurveConvertUtils.DisposeAll(outSegs);
                        }

                        continue;
                    }

                    var (lineCurve, deviation, log) = GetLineCurve(geom, doc.ModelAbsoluteTolerance);

                    if (lineCurve == null)
                    {
                        if (!ConvertToLineOptions.TolByRatio && deviation > 0.0)
                            failedDevs.Add(deviation);
                        else if (log != null)
                            logs.Add(log);
                        continue;
                    }

                    try
                    {
                        if (CommitCurve(doc, objRef, lineCurve, isBrepEdge, newObjectIds, ref replacedCount, ref addedCount, logs))
                            devs.Add(deviation);
                    }
                    finally
                    {
                        lineCurve.Dispose();
                    }
                }
                finally
                {
                    if (ownsInputCrv) inputCrv?.Dispose();
                }
            }

            if (ConvertToLineOptions.Echo)
            {
                if (objRefs.Length > 1)
                    RhinoApp.WriteLine($"Out of {objRefs.Length} total curves:");

                var uniqueLogs = new HashSet<string>(logs);
                foreach (var log in uniqueLogs)
                {
                    int count = logs.FindAll(l => l == log).Count;
                    RhinoApp.WriteLine($"[{count}] {log}");
                }

                if (failedDevs.Count == 1)
                    RhinoApp.WriteLine($"Deviation needed to convert: {FormatUtils.FormatForReport(failedDevs[0], prec)}");
                else if (failedDevs.Count > 1)
                    RhinoApp.WriteLine($"[{failedDevs.Count}] Deviations needed to convert: {FormatUtils.FormatForReport(failedDevs.Min(), prec)} to {FormatUtils.FormatForReport(failedDevs.Max(), prec)}");

                if (devs.Count == 1)
                    RhinoApp.WriteLine($"Max deviation: {FormatUtils.FormatForReport(devs[0], prec)}");
                else if (devs.Count > 1)
                    RhinoApp.WriteLine($"Max deviations: {FormatUtils.FormatForReport(devs.Min(), prec)} to {FormatUtils.FormatForReport(devs.Max(), prec)}");

                string segNote = convertedPolySegCount > 0 ? $" ({convertedPolySegCount} polycurve segment(s) converted)" : string.Empty;
                if (replacedCount > 0) RhinoApp.WriteLine($"{replacedCount} curve(s) replaced{segNote}.");
                if (addedCount > 0) RhinoApp.WriteLine($"{addedCount} curve(s) added{(replacedCount == 0 ? segNote : string.Empty)}.");
                if (replacedCount == 0 && addedCount == 0) RhinoApp.WriteLine("No curves were added or replaced.");
            }

            if (newObjectIds.Count > 0 && (!ConvertToLineOptions.DeleteInput || replacedCount == 0))
            {
                doc.Objects.UnselectAll();
                foreach (Guid id in newObjectIds)
                    doc.Objects.Select(id);
            }

            doc.Views.Redraw();
            return Result.Success;
        }

        private static bool CommitCurve(
            RhinoDoc doc,
            ObjRef objRef,
            Curve curveToCommit,
            bool isBrepEdge,
            List<Guid> newObjectIds,
            ref int replacedCount,
            ref int addedCount,
            List<string> logs)
        {
            if (ConvertToLineOptions.DeleteInput && !isBrepEdge && objRef.ObjectId != Guid.Empty)
            {
                if (doc.Objects.Replace(objRef.ObjectId, curveToCommit))
                {
                    replacedCount++;
                    return true;
                }
                logs.Add("Failed to replace document object.");
                return false;
            }
            else
            {
                Guid newId = doc.Objects.AddCurve(curveToCommit, objRef.Object()?.Attributes);
                if (newId != Guid.Empty)
                {
                    newObjectIds.Add(newId);
                    addedCount++;
                    return true;
                }
                logs.Add("Failed to add new curve to document.");
                return false;
            }
        }

        private static bool IsPolyCurveSingleArc(PolyCurve pc, double tol)
        {
            if (pc == null || pc.SegmentCount < 1)
                return false;

            double effTol = tol > RhinoMath.ZeroTolerance ? tol : 1e-6;
            if (pc.IsLinear(effTol))
                return false;

            List<Curve> leaves = CurveConvertUtils.CollectUnnestedSegments(pc);
            if (leaves == null || leaves.Count == 0)
                return false;

            try
            {
                Arc firstArc = Arc.Unset;
                Curve prevSeg = null;

                for (int i = 0; i < leaves.Count; i++)
                {
                    Curve seg = leaves[i];
                    if (seg == null) return false;

                    Arc segArc;
                    if (seg is ArcCurve ac)
                    {
                        segArc = ac.Arc;
                    }
                    else if (!seg.TryGetArc(out segArc, effTol))
                    {
                        return false;
                    }

                    if (!segArc.IsValid)
                        return false;

                    if (i == 0)
                    {
                        firstArc = segArc;
                    }
                    else
                    {
                        double radTol = Math.Max(effTol, 1e-4 * Math.Max(1.0, firstArc.Radius));
                        if (Math.Abs(segArc.Radius - firstArc.Radius) > radTol ||
                            segArc.Center.DistanceTo(firstArc.Center) > radTol ||
                            Math.Abs(firstArc.Plane.DistanceTo(segArc.Center)) > effTol ||
                            Math.Abs(Math.Abs(firstArc.Plane.ZAxis * segArc.Plane.ZAxis) - 1.0) > 1e-4)
                        {
                            return false;
                        }

                        if (prevSeg != null)
                        {
                            Vector3d tPrev = prevSeg.TangentAtEnd;
                            Vector3d tCur = seg.TangentAtStart;
                            if (!tPrev.IsTiny() && !tCur.IsTiny() &&
                                RhinoMath.ToDegrees(Vector3d.VectorAngle(tPrev, tCur)) > 1.0)
                            {
                                return false;
                            }
                        }
                    }

                    prevSeg = seg;
                }

                return firstArc.IsValid;
            }
            finally
            {
                CurveConvertUtils.DisposeAll(leaves);
            }
        }
    }
}
