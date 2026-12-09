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
    public static class ConvertToArcLogic
    {
        public static (ArcCurve arcCurve, double deviation, string log) GetArcCurve(
            GeometryBase geom,
            double docTol,
            double? overrideDevTol = null,
            double? overrideMinLen = null,
            bool bypassMaxRadius = false,
            double? overrideTanTol = null,
            bool? overrideTolByRatio = null)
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
                if (crv is ArcCurve)
                    return (null, 0.0, "Curve is already an ArcCurve.");

                if (crv is LineCurve)
                    return (null, 0.0, "Skipped LineCurve.");

                if (crv.IsLinear(1e-9))
                    return (null, 0.0, $"Skipped linear {crv.GetType().Name}.");

                ArcCurve arcCurve;

                if (crv.IsClosed)
                {
                    crv.DivideByCount(3, false, out Point3d[] pts);
                    if (pts == null || pts.Length < 2)
                        return (null, 0.0, "Failed to divide closed curve for arc generation.");

                    arcCurve = new ArcCurve(new Circle(crv.PointAtStart, pts[0], pts[1]));
                }
                else
                {
                    crv.DivideByCount(2, false, out Point3d[] pts);
                    if (pts == null || pts.Length < 1)
                        return (null, 0.0, "Failed to divide open curve for arc generation.");

                    arcCurve = new ArcCurve(new Arc(crv.PointAtStart, pts[0], crv.PointAtEnd));
                }

                if (!arcCurve.IsValid)
                {
                    arcCurve.Dispose();
                    return (null, 0.0, "Failed to construct a valid circular arc.");
                }

                double arcLength = arcCurve.GetLength();
                List<string> sizeLogs = new List<string>();

                double minLen = overrideMinLen ?? ConvertToArcOptions.MinNewCrvLen;
                if (arcLength < minLen)
                    sizeLogs.Add("Curve is too short");

                if (!bypassMaxRadius && ConvertToArcOptions.MinArcBulge > 0.0)
                {
                    double arcBulge = arcCurve.Radius * (1.0 - Math.Cos(0.5 * arcCurve.AngleRadians));
                    if (arcBulge < ConvertToArcOptions.MinArcBulge)
                        sizeLogs.Add("Arc bulge is too small");
                }

                if (sizeLogs.Count > 0)
                {
                    arcCurve.Dispose();
                    return (null, 0.0, string.Join(" and ", sizeLogs) + ".");
                }

                double devTol = overrideDevTol ?? ConvertToArcOptions.DevTol;
                bool useTolByRatio = overrideTolByRatio ?? ConvertToArcOptions.TolByRatio;
                double effDocTol = docTol > RhinoMath.ZeroTolerance ? docTol : 1e-4;
                double sampleTol = useTolByRatio
                    ? Math.Max(1e-7, 0.1 * effDocTol)
                    : Math.Max(1e-7, Math.Min(0.1 * devTol, 0.1 * effDocTol));

                bool success = Rhino.Geometry.Curve.GetDistancesBetweenCurves(crv, arcCurve, sampleTol, out double maxDev, out _, out _, out _, out _, out _);
                if (!success)
                {
                    arcCurve.Dispose();
                    return (null, 0.0, "Deviation was not returned from GetDistancesBetweenCurves.");
                }

                int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;

                if (useTolByRatio)
                {
                    double ratio = maxDev > 0.0 ? arcLength / maxDev : double.MaxValue;
                    if (ratio < ConvertToArcOptions.TolRatio)
                    {
                        arcCurve.Dispose();
                        return (null, maxDev, "Curve was not converted because its (length / deviation) ratio is too small.");
                    }
                }
                else
                {
                    if (maxDev > devTol)
                    {
                        arcCurve.Dispose();
                        return (null, maxDev, $"Required distance deviation to convert: {FormatUtils.FormatForReport(maxDev, prec)}");
                    }
                }

                double tanTol = overrideTanTol ?? ConvertToArcOptions.TanTol;

                double startAngleDeg = RhinoMath.ToDegrees(Vector3d.VectorAngle(arcCurve.TangentAtStart, crv.TangentAtStart));
                if (startAngleDeg > tanTol)
                {
                    arcCurve.Dispose();
                    return (null, 0.0, "Tangent vector difference at start was above tolerance.");
                }

                double endAngleDeg = RhinoMath.ToDegrees(Vector3d.VectorAngle(arcCurve.TangentAtEnd, crv.TangentAtEnd));
                if (endAngleDeg > tanTol)
                {
                    arcCurve.Dispose();
                    return (null, 0.0, "Tangent vector difference at end was above tolerance.");
                }

                return (arcCurve, maxDev, null);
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
                    if (ConvertToArcOptions.PolycurveModeSegments && inputCrv is PolyCurve pc)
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

                                var (segArc, segDev, segLog) = GetArcCurve(seg, doc.ModelAbsoluteTolerance);
                                if (segArc != null)
                                {
                                    outSegs.Add(segArc);
                                    seg.Dispose();
                                    segSuccessDevs.Add(segDev);
                                    segConverted++;
                                }
                                else
                                {
                                    outSegs.Add(seg);
                                    if (!ConvertToArcOptions.TolByRatio && segDev > 0.0)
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

                    var (arcCurve, deviation, log) = GetArcCurve(geom, doc.ModelAbsoluteTolerance);

                    if (arcCurve == null)
                    {
                        if (!ConvertToArcOptions.TolByRatio && deviation > 0.0)
                            failedDevs.Add(deviation);
                        else if (log != null)
                            logs.Add(log);
                        continue;
                    }

                    try
                    {
                        if (CommitCurve(doc, objRef, arcCurve, isBrepEdge, newObjectIds, ref replacedCount, ref addedCount, logs))
                            devs.Add(deviation);
                    }
                    finally
                    {
                        arcCurve.Dispose();
                    }
                }
                finally
                {
                    if (ownsInputCrv) inputCrv?.Dispose();
                }
            }

            if (ConvertToArcOptions.Echo)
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

            if (newObjectIds.Count > 0 && (!ConvertToArcOptions.DeleteInput || replacedCount == 0))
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
            if (ConvertToArcOptions.DeleteInput && !isBrepEdge && objRef.ObjectId != Guid.Empty)
            {
                if (doc.Objects.Replace(objRef.ObjectId, curveToCommit))
                {
                    replacedCount++;
                    return true;
                }
                logs.Add("Curve could not be replaced.");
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
                logs.Add("Curve could not be added.");
                return false;
            }
        }
    }
}
