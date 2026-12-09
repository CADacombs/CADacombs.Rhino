using System;
using System.Collections.Generic;
using System.Linq;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;
using CADacombs.Core.Curves;
using CADacombs.Core.Reporting;

namespace CADacombs.Commands.Modeling.Curves
{
    public class ConvertToUniformCurveCommand : Command
    {
        public ConvertToUniformCurveCommand() { Instance = this; }
        public static ConvertToUniformCurveCommand Instance { get; private set; }

        public override string EnglishName => "ccConvertCrvToUniform";

        // Sticky Options
        private KnotRemovalUtils.PreserveEndType _preserveEnds = KnotRemovalUtils.PreserveEndType.Curvature;
        private bool _limitDev = true;
        private double _devTol = -1.0;
        private UnitSystem _lastUnitSystem = UnitSystem.Unset;
        private double _lastMetersPerUnit = 0.0;
        private bool _increaseSpansAsNeeded = false;
        private int _maxSpans = 64;
        private bool _convertToNonrational = true;

        // Object Filter Options
        private bool _includeLines = false;
        private bool _includeArcs = false;
        private bool _includePolycurveSegs = true;

        private bool _deleteInput = true;
        private bool _debug = false;

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            if (_devTol < 0.0)
            {
                _devTol = CurveConvertUtils.GetDefaultDevTol(doc);
                CurveConvertUtils.CaptureDocumentUnits(doc, out _lastUnitSystem, out _lastMetersPerUnit);
            }
            else
            {
                CurveConvertUtils.RescaleStickyDistance(doc, ref _lastUnitSystem, ref _lastMetersPerUnit, ref _devTol);
            }

            ObjRef[] objRefs;
            using (var go = new GetObject())
            {
                go.SetCommandPrompt("Select curves to make uniform");
                go.GeometryFilter = ObjectType.Curve;
                go.GroupSelect = true;
                go.EnablePreSelect(true, true);
                go.AlreadySelectedObjectSelect = true;
                go.DeselectAllBeforePostSelect = false;
                go.EnableClearObjectsOnEntry(false);
                go.EnableUnselectObjectsOnExit(false);
                go.AcceptNumber(true, true);

                string[] preserveEndNames = new[] { "Position", "Tangency", "Curvature" };
                OptionToggle optLimitDev = new OptionToggle(_limitDev, "No", "Yes");
                OptionDouble optDevTol = new OptionDouble(_devTol);
                OptionToggle optIncreaseSpans = new OptionToggle(_increaseSpansAsNeeded, "No", "Yes");
                OptionInteger optMaxSpans = new OptionInteger(_maxSpans, 2, 512);
                OptionToggle optNonrational = new OptionToggle(_convertToNonrational, "No", "Yes");
                OptionToggle optDelete = new OptionToggle(_deleteInput, "No", "Yes");
                OptionToggle optDebug = new OptionToggle(_debug, "No", "Yes");

                while (true)
                {
                    go.ClearCommandOptions();

                    int idxPreserve = go.AddOptionList("PreserveEnds", preserveEndNames, (int)_preserveEnds);
                    int idxLimit = go.AddOptionToggle("LimitDev", ref optLimitDev);

                    int idxTol = -1;
                    int idxPresets = -1;
                    if (_limitDev)
                    {
                        idxTol = go.AddOptionDouble("DevTol", ref optDevTol);
                        idxPresets = go.AddOption("DevTolPresets");
                    }

                    int idxIncreaseSpans = go.AddOptionToggle("IncreaseSpansAsNeeded", ref optIncreaseSpans);

                    int idxMaxSpans = -1;
                    if (_increaseSpansAsNeeded)
                    {
                        idxMaxSpans = go.AddOptionInteger("MaxSpans", ref optMaxSpans);
                    }

                    int idxNonrational = go.AddOptionToggle("ConvertToNonrational", ref optNonrational);
                    int idxInclude = go.AddOption("ObjectFilter");
                    int idxDelete = go.AddOptionToggle("DeleteInput", ref optDelete);
                    int idxDebug = go.AddOptionToggle("Debug", ref optDebug);

                    var res = go.GetMultiple(1, 0);

                    if (res == GetResult.Cancel) return Result.Cancel;
                    if (res == GetResult.Object)
                    {
                        objRefs = go.Objects();
                        break;
                    }

                    if (res == GetResult.Number)
                    {
                        double num = go.Number();
                        _limitDev = true;
                        optLimitDev.CurrentValue = true;
                        _devTol = num < 0.0 ? CurveConvertUtils.GetDefaultDevTol(doc) : num;
                        optDevTol.CurrentValue = _devTol;
                        continue;
                    }

                    if (res == GetResult.Option)
                    {
                        var opt = go.Option();
                        if (opt.Index == idxPreserve) _preserveEnds = (KnotRemovalUtils.PreserveEndType)opt.CurrentListOptionIndex;
                        else if (opt.Index == idxLimit) _limitDev = optLimitDev.CurrentValue;
                        else if (opt.Index == idxTol)
                        {
                            if (optDevTol.CurrentValue < 0.0)
                            {
                                _devTol = CurveConvertUtils.GetDefaultDevTol(doc);
                                optDevTol.CurrentValue = _devTol;
                            }
                            else
                            {
                                _devTol = optDevTol.CurrentValue;
                            }
                        }
                        else if (opt.Index == idxPresets)
                        {
                            if (CurveConvertUtils.RunDevTolPresetsMenu(doc, out double presetTol))
                            {
                                _devTol = presetTol;
                                optDevTol.CurrentValue = presetTol;
                            }
                        }
                        else if (opt.Index == idxIncreaseSpans) _increaseSpansAsNeeded = optIncreaseSpans.CurrentValue;
                        else if (opt.Index == idxMaxSpans) _maxSpans = optMaxSpans.CurrentValue;
                        else if (opt.Index == idxNonrational) _convertToNonrational = optNonrational.CurrentValue;
                        else if (opt.Index == idxDelete) _deleteInput = optDelete.CurrentValue;
                        else if (opt.Index == idxDebug) _debug = optDebug.CurrentValue;
                        else if (opt.Index == idxInclude)
                        {
                            RunObjectFilterMenu();
                        }
                    }
                }
            }

            int processedCount = 0;
            int convertedPolySegCount = 0;
            List<Guid> newObjectIds = new List<Guid>();
            List<double> successDevs = new List<double>();
            List<double> failedDevs = new List<double>();
            double closeTol = Math.Max(CurveConvertUtils.GetDocAbsTol(doc), 1e-6);

            foreach (var objRef in objRefs)
            {
                bool isBrepEdge = objRef.Edge() != null ||
                                  objRef.GeometryComponentIndex.ComponentIndexType == ComponentIndexType.BrepEdge;

                Curve crv = null;
                bool ownsCrv = false;
                if (objRef.Edge() != null)
                {
                    crv = objRef.Edge().DuplicateCurve();
                    ownsCrv = true;
                }
                else if (objRef.Geometry() is BrepEdge geomEdge)
                {
                    crv = geomEdge.DuplicateCurve();
                    ownsCrv = true;
                }
                else
                {
                    crv = objRef.Curve();
                }

                if (crv == null) continue;

                try
                {
                    // 1. PolyCurve handling (segments only, controlled by ObjectFilter -> PolycurveSegs)
                    if (crv is PolyCurve pc)
                    {
                        if (!_includePolycurveSegs)
                        {
                            if (_debug) RhinoApp.WriteLine($"Skipped curve {objRef.ObjectId}: PolycurveSegs is No.");
                            continue;
                        }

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

                                if ((!_includeLines && seg is LineCurve) || (!_includeArcs && seg is ArcCurve))
                                {
                                    if (_debug) RhinoApp.WriteLine($"Skipped curve {objRef.ObjectId} segment {s + 1}: filtered by ObjectFilter.");
                                    outSegs.Add(seg);
                                    continue;
                                }

                                var segResult = ConvertToUniformCurveLogic.TryMakeUniformDetailed(
                                    seg,
                                    _limitDev,
                                    _devTol,
                                    _preserveEnds,
                                    _increaseSpansAsNeeded,
                                    _maxSpans,
                                    _convertToNonrational);

                                if (_debug && !string.IsNullOrEmpty(segResult.Log))
                                {
                                    RhinoApp.WriteLine($"--- Debug Log for Curve {objRef.ObjectId} Segment {s + 1} ---");
                                    RhinoApp.WriteLine(segResult.Log);
                                }

                                if (segResult.UniformCurve != null)
                                {
                                    outSegs.Add(segResult.UniformCurve);
                                    seg.Dispose();
                                    segSuccessDevs.Add(segResult.Deviation);
                                    segConverted++;
                                }
                                else
                                {
                                    outSegs.Add(seg);
                                    if (!segResult.WasSkipped && segResult.Deviation > 0.0)
                                        failedDevs.Add(segResult.Deviation);
                                }
                            }

                            if (segConverted == 0)
                                continue;

                            using (PolyCurve outPoly = CurveConvertUtils.BuildFlatPolyCurve(outSegs, pc.IsClosed, closeTol))
                            {
                                if (outPoly != null && CommitCurve(doc, objRef, outPoly, isBrepEdge, newObjectIds))
                                {
                                    processedCount++;
                                    convertedPolySegCount += segConverted;
                                    successDevs.AddRange(segSuccessDevs);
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

                    // 2. Inclusions (Strict Type Checking)
                    if (!_includeLines && crv is LineCurve)
                    {
                        if (_debug) RhinoApp.WriteLine($"Skipped curve {objRef.ObjectId}: IncludeLines is No.");
                        continue;
                    }
                    if (!_includeArcs && crv is ArcCurve)
                    {
                        if (_debug) RhinoApp.WriteLine($"Skipped curve {objRef.ObjectId}: IncludeArcs is No.");
                        continue;
                    }

                    // 3. Core Solver
                    var result = ConvertToUniformCurveLogic.TryMakeUniformDetailed(
                        crv,
                        _limitDev,
                        _devTol,
                        _preserveEnds,
                        _increaseSpansAsNeeded,
                        _maxSpans,
                        _convertToNonrational);

                    if (_debug && !string.IsNullOrEmpty(result.Log))
                    {
                        RhinoApp.WriteLine($"--- Debug Log for Curve {objRef.ObjectId} ---");
                        RhinoApp.WriteLine(result.Log);
                    }

                    // 4. Document Action
                    if (result.UniformCurve != null)
                    {
                        try
                        {
                            if (CommitCurve(doc, objRef, result.UniformCurve, isBrepEdge, newObjectIds))
                            {
                                processedCount++;
                                successDevs.Add(result.Deviation);
                            }
                        }
                        finally
                        {
                            result.UniformCurve.Dispose();
                        }
                    }
                    else if (!result.WasSkipped && result.Deviation > 0.0)
                    {
                        failedDevs.Add(result.Deviation);
                    }
                }
                finally
                {
                    if (ownsCrv) crv.Dispose();
                }
            }

            int prec = doc.ModelDistanceDisplayPrecision;
            if (processedCount > 0)
            {
                string segNote = convertedPolySegCount > 0 ? $" ({convertedPolySegCount} polycurve segment(s) converted)" : string.Empty;
                RhinoApp.WriteLine($"Successfully made {processedCount} curve(s) uniform{segNote}.");
                if (successDevs.Count == 1)
                    RhinoApp.WriteLine($"Max deviation: {FormatUtils.FormatForReport(successDevs[0], prec)}");
                else if (successDevs.Count > 1)
                    RhinoApp.WriteLine($"Max deviations: {FormatUtils.FormatForReport(successDevs.Min(), prec)} to {FormatUtils.FormatForReport(successDevs.Max(), prec)}");
            }
            else
            {
                RhinoApp.WriteLine("No curves could be made uniform under the current constraints.");
            }

            if (failedDevs.Count == 1)
                RhinoApp.WriteLine($"Deviation needed to convert: {FormatUtils.FormatForReport(failedDevs[0], prec)}");
            else if (failedDevs.Count > 1)
                RhinoApp.WriteLine($"[{failedDevs.Count}] Deviations needed to convert: {FormatUtils.FormatForReport(failedDevs.Min(), prec)} to {FormatUtils.FormatForReport(failedDevs.Max(), prec)}");

            if (newObjectIds.Count > 0)
            {
                doc.Objects.UnselectAll();
                foreach (Guid id in newObjectIds) doc.Objects.Select(id);
            }

            doc.Views.Redraw();
            return Result.Success;
        }

        private bool CommitCurve(RhinoDoc doc, ObjRef objRef, Curve curveToCommit, bool isBrepEdge, List<Guid> newObjectIds)
        {
            if (_deleteInput && !isBrepEdge && objRef.ObjectId != Guid.Empty)
            {
                return doc.Objects.Replace(objRef.ObjectId, curveToCommit);
            }
            else
            {
                Guid id = doc.Objects.AddCurve(curveToCommit, objRef.Object()?.Attributes);
                if (id != Guid.Empty)
                {
                    newObjectIds.Add(id);
                    return true;
                }
                return false;
            }
        }

        private void RunObjectFilterMenu()
        {
            using (var go = new GetOption())
            {
                go.SetCommandPrompt("Include these objects as input");
                go.AcceptNothing(true);

                OptionToggle optLines = new OptionToggle(_includeLines, "No", "Yes");
                OptionToggle optArcs = new OptionToggle(_includeArcs, "No", "Yes");
                OptionToggle optPolySegs = new OptionToggle(_includePolycurveSegs, "No", "Yes");

                while (true)
                {
                    go.ClearCommandOptions();
                    int idxLines = go.AddOptionToggle("Lines", ref optLines);
                    int idxArcs = go.AddOptionToggle("Arcs", ref optArcs);
                    int idxPolySegs = go.AddOptionToggle("PolycurveSegs", ref optPolySegs);

                    var res = go.Get();
                    if (res == GetResult.Cancel || res == GetResult.Nothing) break;

                    if (res == GetResult.Option)
                    {
                        var opt = go.Option();
                        if (opt.Index == idxLines) _includeLines = optLines.CurrentValue;
                        else if (opt.Index == idxArcs) _includeArcs = optArcs.CurrentValue;
                        else if (opt.Index == idxPolySegs) _includePolycurveSegs = optPolySegs.CurrentValue;
                    }
                }
            }
        }
    }
}
