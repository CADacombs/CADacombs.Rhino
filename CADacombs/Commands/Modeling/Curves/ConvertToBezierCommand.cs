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
    public class ConvertToBezierCommand : Command
    {
        public ConvertToBezierCommand() { Instance = this; }
        public static ConvertToBezierCommand Instance { get; private set; }

        public override string EnglishName => "ccConvertCrvToBezier";

        // Sticky Options
        private KnotRemovalUtils.PreserveEndType _preserveEnds = KnotRemovalUtils.PreserveEndType.Tangency;
        private bool _limitDev = true;
        private double _devTol = -1.0;
        private UnitSystem _lastUnitSystem = UnitSystem.Unset;
        private double _lastMetersPerUnit = 0.0;
        private bool _matchInputDegree = false;
        private string _targetDegreesString = "235";
        private bool _convertToNonrational = true;
        private bool _polycurveModeSegments = true;

        // Include Options (ordered to match filter evaluation)
        private bool _includeLines = false;
        private bool _includeArcs = false;
        private bool _includeOtherConical = false;
        private bool _includeRational = false;
        private bool _includeBeziers = false;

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
                go.SetCommandPrompt("Select curves to convert to Bezier");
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
                OptionToggle optMatchDeg = new OptionToggle(_matchInputDegree, "No", "Yes");
                OptionToggle optNonrational = new OptionToggle(_convertToNonrational, "No", "Yes");
                OptionToggle optPolycurveMode = new OptionToggle(_polycurveModeSegments, "Whole", "Segments");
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

                    int idxMatchDeg = go.AddOptionToggle("MatchInputDegree", ref optMatchDeg);

                    int idxTarget = -1;
                    if (!_matchInputDegree)
                    {
                        idxTarget = go.AddOption("TargetDegrees", _targetDegreesString);
                    }

                    int idxNonrational = go.AddOptionToggle("ConvertToNonrational", ref optNonrational);
                    int idxPolycurveMode = go.AddOptionToggle("PolycurveMode", ref optPolycurveMode);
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
                        if (opt.Index == idxPreserve)
                        {
                            _preserveEnds = (KnotRemovalUtils.PreserveEndType)opt.CurrentListOptionIndex;
                            if (_preserveEnds == KnotRemovalUtils.PreserveEndType.Curvature)
                            {
                                var filtered = ConvertToBezierLogic.ParseDegreesString(_targetDegreesString, 5);
                                _targetDegreesString = filtered.Count > 0 ? string.Join("", filtered) : "5";
                            }
                        }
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
                        else if (opt.Index == idxMatchDeg) _matchInputDegree = optMatchDeg.CurrentValue;
                        else if (opt.Index == idxNonrational) _convertToNonrational = optNonrational.CurrentValue;
                        else if (opt.Index == idxPolycurveMode) _polycurveModeSegments = optPolycurveMode.CurrentValue;
                        else if (opt.Index == idxDelete) _deleteInput = optDelete.CurrentValue;
                        else if (opt.Index == idxDebug) _debug = optDebug.CurrentValue;
                        else if (opt.Index == idxInclude)
                        {
                            RunObjectFilterMenu();
                        }
                        else if (opt.Index == idxTarget)
                        {
                            int minDeg = _preserveEnds == KnotRemovalUtils.PreserveEndType.Curvature ? 5 : 2;
                            string prompt = minDeg == 5
                                ? "Enter target degrees >= 5 (e.g., 57)"
                                : "Enter target degrees (e.g., 235)";

                            string inputStr = _targetDegreesString;
                            var strRes = RhinoGet.GetString(prompt, true, ref inputStr);
                            if (strRes == Result.Success && !string.IsNullOrWhiteSpace(inputStr))
                            {
                                var cleanedList = ConvertToBezierLogic.ParseDegreesString(inputStr, minDeg);
                                if (cleanedList.Count > 0)
                                    _targetDegreesString = string.Join("", cleanedList);
                                else if (minDeg == 5)
                                    RhinoApp.WriteLine("Degrees below 5 are not allowed when PreserveEnds is set to Curvature.");
                            }
                        }
                    }
                }
            }

            int activeMinDeg = _preserveEnds == KnotRemovalUtils.PreserveEndType.Curvature ? 5 : 2;
            List<int> targets = _matchInputDegree
                ? null
                : ConvertToBezierLogic.ParseDegreesString(_targetDegreesString, activeMinDeg);

            if (!_matchInputDegree && (targets == null || targets.Count == 0))
                return Result.Cancel;

            int processedCount = 0;
            int convertedPolySegCount = 0;
            List<Guid> newObjectIds = new List<Guid>();
            List<double> successDevs = new List<double>();
            List<double> failedDevs = new List<double>();
            var convertedDegrees = new SortedSet<int>();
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
                    if (_polycurveModeSegments && crv is PolyCurve pc)
                    {
                        var leafSegs = CurveConvertUtils.CollectUnnestedSegments(pc);
                        var outSegs = new List<Curve>(leafSegs.Count);
                        var segSuccessDevs = new List<double>();
                        var segDegrees = new List<int>();
                        int segConverted = 0;

                        try
                        {
                            for (int s = 0; s < leafSegs.Count; s++)
                            {
                                Curve seg = leafSegs[s];
                                leafSegs[s] = null;

                                var segResult = ConvertToBezierLogic.TryConvertDetailed(
                                    seg, targets, _limitDev, _devTol, _preserveEnds, _convertToNonrational,
                                    _includeLines, _includeArcs, _includeOtherConical, _includeRational, _includeBeziers,
                                    _debug, _matchInputDegree);

                                if (_debug && !string.IsNullOrEmpty(segResult.Log))
                                {
                                    RhinoApp.WriteLine($"--- Debug Log for Curve {objRef.ObjectId} Segment {s + 1} ---");
                                    RhinoApp.WriteLine(segResult.Log);
                                }

                                if (segResult.Bezier != null)
                                {
                                    segDegrees.Add(segResult.Bezier.Degree);
                                    outSegs.Add(segResult.Bezier);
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
                                    foreach (int d in segDegrees) convertedDegrees.Add(d);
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

                    var result = ConvertToBezierLogic.TryConvertDetailed(
                        crv, targets, _limitDev, _devTol, _preserveEnds, _convertToNonrational,
                        _includeLines, _includeArcs, _includeOtherConical, _includeRational, _includeBeziers,
                        _debug, _matchInputDegree);

                    if (_debug && !string.IsNullOrEmpty(result.Log))
                    {
                        RhinoApp.WriteLine($"--- Debug Log for Curve {objRef.ObjectId} ---");
                        RhinoApp.WriteLine(result.Log);
                    }

                    if (result.Bezier != null)
                    {
                        try
                        {
                            int outDeg = result.Bezier.Degree;
                            if (CommitCurve(doc, objRef, result.Bezier, isBrepEdge, newObjectIds))
                            {
                                processedCount++;
                                successDevs.Add(result.Deviation);
                                convertedDegrees.Add(outDeg);
                            }
                        }
                        finally
                        {
                            result.Bezier.Dispose();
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
                if (processedCount == 1 && convertedPolySegCount == 0 && convertedDegrees.Count == 1)
                {
                    RhinoApp.WriteLine($"Successfully converted curve to degree-{convertedDegrees.First()} Bezier.");
                }
                else if (convertedDegrees.Count == 1)
                {
                    RhinoApp.WriteLine($"Successfully converted {processedCount} curve(s) to degree-{convertedDegrees.First()} Bezier{segNote}.");
                }
                else if (convertedDegrees.Count > 1)
                {
                    RhinoApp.WriteLine($"Successfully converted {processedCount} curve(s) to Bezier (degrees {string.Join(", ", convertedDegrees)}){segNote}.");
                }
                else
                {
                    RhinoApp.WriteLine($"Successfully converted {processedCount} curve(s) to Bezier{segNote}.");
                }

                if (successDevs.Count == 1)
                    RhinoApp.WriteLine($"Max deviation: {FormatUtils.FormatForReport(successDevs[0], prec)}");
                else if (successDevs.Count > 1)
                    RhinoApp.WriteLine($"Max deviations: {FormatUtils.FormatForReport(successDevs.Min(), prec)} to {FormatUtils.FormatForReport(successDevs.Max(), prec)}");
            }
            else
            {
                RhinoApp.WriteLine("No curves could be converted to Bezier under the current constraints.");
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
                go.SetCommandPrompt("Included objects to convert");
                go.AcceptNothing(true);

                OptionToggle optLines = new OptionToggle(_includeLines, "No", "Yes");
                OptionToggle optArcs = new OptionToggle(_includeArcs, "No", "Yes");
                OptionToggle optConic = new OptionToggle(_includeOtherConical, "No", "Yes");
                OptionToggle optRational = new OptionToggle(_includeRational, "No", "Yes");
                OptionToggle optBez = new OptionToggle(_includeBeziers, "No", "Yes");

                while (true)
                {
                    go.ClearCommandOptions();
                    int idxLines = go.AddOptionToggle("Lines", ref optLines);
                    int idxArcs = go.AddOptionToggle("Arcs", ref optArcs);
                    int idxConic = go.AddOptionToggle("OtherConical", ref optConic);
                    int idxRational = go.AddOptionToggle("Rational", ref optRational);
                    int idxBez = go.AddOptionToggle("Beziers", ref optBez);

                    var res = go.Get();
                    if (res == GetResult.Cancel || res == GetResult.Nothing) break;

                    if (res == GetResult.Option)
                    {
                        var opt = go.Option();
                        if (opt.Index == idxLines) _includeLines = optLines.CurrentValue;
                        else if (opt.Index == idxArcs) _includeArcs = optArcs.CurrentValue;
                        else if (opt.Index == idxConic) _includeOtherConical = optConic.CurrentValue;
                        else if (opt.Index == idxRational) _includeRational = optRational.CurrentValue;
                        else if (opt.Index == idxBez) _includeBeziers = optBez.CurrentValue;
                    }
                }
            }
        }
    }
}
