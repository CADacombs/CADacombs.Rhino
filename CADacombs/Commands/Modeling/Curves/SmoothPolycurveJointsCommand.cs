using System;
using System.Collections.Generic;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;
using Rhino.UI;
using CADacombs.Core.Curves;
using CADacombs.Core.Reporting;

namespace CADacombs.Commands.Modeling.Curves
{
    [System.Runtime.InteropServices.Guid("f8a2b1c3-d4e5-4f6a-9b8c-7d6e5f4a3b2c")]
    public class SmoothCrvJointsCommand : Command
    {
        public SmoothCrvJointsCommand() { Instance = this; }
        public static SmoothCrvJointsCommand Instance { get; private set; }

        public override string EnglishName => "ccSmoothPolycrvJoints";

        private readonly string[] _continuityOptions = { "G1", "G2WithG1Fallback", "G2Only" };
        private readonly string[] _lineModeNames = { "Lock", "KeepAsLine", "ConvertToNURBS" };
        private readonly string[] _arcModeNames = { "Lock", "KeepAsArc", "ConvertToNURBS" };
        private readonly string[] _nurbsModeNames = { "Lock", "ExtendTrim", "Deform" };
        private readonly string[] _incrNames = { "Deg", "SpanCt", "None" };
        private readonly string[] _preserveOpenNames = { "None", "Position", "Tangency", "Curvature" };
        private readonly string[] _maxIntNames = { "G2", "G3" };

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            SmoothCrvJointsOptions.Load(this.Settings);

            if (mode == RunMode.Interactive)
            {
                return RunInteractive(doc);
            }

            return RunScripted(doc);
        }

        private Result RunInteractive(RhinoDoc doc)
        {
            var go = new GetObject();
            go.SetCommandPrompt("Select polycurves to smooth joints");
            go.GeometryFilter = ObjectType.Curve;
            go.SubObjectSelect = false;
            go.GroupSelect = true;

            go.SetCustomGeometryFilter((RhinoObject rhObj, GeometryBase geom, ComponentIndex compIdx) =>
            {
                if (rhObj.ObjectType == ObjectType.InstanceReference) return false;
                return geom is PolyCurve;
            });

            go.GetMultiple(1, 0);
            if (go.CommandResult() != Result.Success)
                return go.CommandResult();

            ObjRef[] objRefs = go.Objects();
            var inputCurves = new List<PolyCurve>();
            var validRefs = new List<ObjRef>();

            foreach (var objRef in objRefs)
            {
                if (objRef.Curve() is PolyCurve pc)
                {
                    inputCurves.Add(pc);
                    validRefs.Add(objRef);
                }
            }

            if (inputCurves.Count == 0)
                return Result.Cancel;

            doc.Objects.UnselectAll();
            doc.Views.Redraw();

            var conduit = new SmoothCrvJointsConduit { Enabled = true };
            var dialog = new SmoothCrvJointsDialog(this.Settings, inputCurves, conduit);
            var parent = RhinoEtoApp.MainWindowForDocument(doc);

            RhinoApp.SetCommandPrompt("Continue in dialog...");
            dialog.ShowSemiModal(doc, parent);
            RhinoApp.SetCommandPrompt("Command complete.");

            conduit.Enabled = false;
            conduit.PreviewCurves = null;

            if (!dialog.Result || !dialog.HasChanges || dialog.ResultCurves == null)
            {
                if (dialog.ResultCurves != null)
                {
                    foreach (var rc in dialog.ResultCurves) rc?.Dispose();
                }
                doc.Views.Redraw();
                return Result.Cancel;
            }

            int processedCount = 0;
            for (int i = 0; i < validRefs.Count; i++)
            {
                bool wasMod = i < dialog.CurveWasModified.Count && dialog.CurveWasModified[i];
                Curve resCrv = i < dialog.ResultCurves.Count ? dialog.ResultCurves[i] : null;

                if (wasMod && resCrv != null)
                {
                    ProcessResults(doc, validRefs[i], inputCurves[i], resCrv);
                    processedCount++;
                }

                resCrv?.Dispose();
            }

            doc.Views.Redraw();
            return processedCount > 0 ? Result.Success : Result.Failure;
        }

        private Result RunScripted(RhinoDoc doc)
        {
            var go = new GetObject();
            go.SetCommandPrompt("Select polycurves to smooth joints");
            go.GeometryFilter = ObjectType.Curve;
            go.SubObjectSelect = false;
            go.GroupSelect = true;
            go.AcceptNumber(true, true);

            go.SetCustomGeometryFilter((RhinoObject rhObj, GeometryBase geom, ComponentIndex compIdx) =>
            {
                if (rhObj.ObjectType == ObjectType.InstanceReference) return false;
                return geom is PolyCurve;
            });

            while (true)
            {
                go.ClearCommandOptions();

                int optContinuity = go.AddOptionList("Continuity", _continuityOptions, SmoothCrvJointsOptions.ContinuityMode);

                var optMinKink = new OptionDouble(SmoothCrvJointsOptions.MinKinkAngle);
                go.AddOptionDouble("MinKinkAngle", ref optMinKink);

                int idxLineMode = go.AddOptionList("Lines", _lineModeNames, SmoothCrvJointsOptions.LineMode);
                int idxArcMode = go.AddOptionList("Arcs", _arcModeNames, SmoothCrvJointsOptions.ArcMode);
                int idxNurbsMode = go.AddOptionList("NURBS", _nurbsModeNames, SmoothCrvJointsOptions.NurbsMode);
                int idxIncr = go.AddOptionList("IncrAsNeeded", _incrNames, SmoothCrvJointsOptions.IncrAsNeeded);
                int idxPreserveOpen = go.AddOptionList("PreserveOpenEnds", _preserveOpenNames, SmoothCrvJointsOptions.PreserveOpenEnds);

                var optLimitDev = new OptionToggle(SmoothCrvJointsOptions.LimitCrvDev, "No", "Yes");
                var optDevTol = new OptionDouble(SmoothCrvJointsOptions.DevTol);
                go.AddOptionToggle("LimitCrvDev", ref optLimitDev);
                if (SmoothCrvJointsOptions.LimitCrvDev)
                {
                    go.AddOptionDouble("DevTol", ref optDevTol);
                }

                var optSkip = new OptionToggle(SmoothCrvJointsOptions.SkipIfAlreadyAtContinuity, "Process", "Skip");
                var optPosTol = new OptionDouble(SmoothCrvJointsOptions.PosTol);
                var optSkipAngle = new OptionDouble(SmoothCrvJointsOptions.SkipAngleTolDeg);
                var optSkipCurv = new OptionDouble(SmoothCrvJointsOptions.SkipCurvTolPct);

                go.AddOptionToggle("IfAlreadyAtContinuity", ref optSkip);
                if (SmoothCrvJointsOptions.SkipIfAlreadyAtContinuity)
                {
                    go.AddOptionDouble("PosTol", ref optPosTol);
                    go.AddOptionDouble("SkipAngleTol", ref optSkipAngle);
                    if (SmoothCrvJointsOptions.ContinuityMode >= 1)
                    {
                        go.AddOptionDouble("SkipCurvRelPct", ref optSkipCurv);
                    }
                }

                var optPrevInflections = new OptionToggle(SmoothCrvJointsOptions.PreventExtraInflections, "Allow", "Reject");
                var optPreserveIntCont = new OptionToggle(SmoothCrvJointsOptions.PreserveInternalContinuity, "AllowDegrade", "Preserve");

                go.AddOptionToggle("ExtraInflections", ref optPrevInflections);
                go.AddOptionToggle("InternalCont", ref optPreserveIntCont);

                int idxMaxInt = -1;
                if (SmoothCrvJointsOptions.PreserveInternalContinuity)
                {
                    idxMaxInt = go.AddOptionList("MaxInternalCont", _maxIntNames, SmoothCrvJointsOptions.MaxInternalContinuity == 3 ? 1 : 0);
                }

                var optAction = new OptionToggle(SmoothCrvJointsOptions.DeleteInput, "No", "Yes");
                var optEcho = new OptionToggle(SmoothCrvJointsOptions.Echo, "No", "Yes");
                var optDebug = new OptionToggle(SmoothCrvJointsOptions.Debug, "No", "Yes");

                go.AddOptionToggle("DeleteInput", ref optAction);
                go.AddOptionToggle("Echo", ref optEcho);
                go.AddOptionToggle("Debug", ref optDebug);

                GetResult res = go.GetMultiple(1, 0);

                if (res == GetResult.Number)
                {
                    double num = go.Number();
                    SmoothCrvJointsOptions.DevTol = num > 0.0 ? num : SmoothCrvJointsOptions.GetDefaultDevTol();
                    SmoothCrvJointsOptions.Save(this.Settings);
                    continue;
                }
                else if (res == GetResult.Option)
                {
                    var opt = go.Option();
                    if (opt.Index == optContinuity) SmoothCrvJointsOptions.ContinuityMode = opt.CurrentListOptionIndex;
                    else if (opt.Index == idxLineMode) SmoothCrvJointsOptions.LineMode = opt.CurrentListOptionIndex;
                    else if (opt.Index == idxArcMode) SmoothCrvJointsOptions.ArcMode = opt.CurrentListOptionIndex;
                    else if (opt.Index == idxNurbsMode) SmoothCrvJointsOptions.NurbsMode = opt.CurrentListOptionIndex;
                    else if (opt.Index == idxIncr) SmoothCrvJointsOptions.IncrAsNeeded = opt.CurrentListOptionIndex;
                    else if (opt.Index == idxPreserveOpen) SmoothCrvJointsOptions.PreserveOpenEnds = opt.CurrentListOptionIndex;
                    else if (idxMaxInt != -1 && opt.Index == idxMaxInt) SmoothCrvJointsOptions.MaxInternalContinuity = opt.CurrentListOptionIndex == 1 ? 3 : 2;

                    SmoothCrvJointsOptions.MinKinkAngle = optMinKink.CurrentValue > 0.0 ? optMinKink.CurrentValue : 5.0;

                    SmoothCrvJointsOptions.LimitCrvDev = optLimitDev.CurrentValue;
                    SmoothCrvJointsOptions.DevTol = optDevTol.CurrentValue > 0.0 ? optDevTol.CurrentValue : SmoothCrvJointsOptions.GetDefaultDevTol();

                    SmoothCrvJointsOptions.SkipIfAlreadyAtContinuity = optSkip.CurrentValue;
                    SmoothCrvJointsOptions.PosTol = optPosTol.CurrentValue > 0.0 ? optPosTol.CurrentValue : SmoothCrvJointsOptions.GetDefaultPosTol();
                    SmoothCrvJointsOptions.SkipAngleTolDeg = optSkipAngle.CurrentValue > 0.0 ? optSkipAngle.CurrentValue : SmoothCrvJointsOptions.GetDefaultAngleTolDeg();
                    SmoothCrvJointsOptions.SkipCurvTolPct = optSkipCurv.CurrentValue > 0.0 ? optSkipCurv.CurrentValue : SmoothCrvJointsOptions.GetDefaultCurvMagTolPct();

                    SmoothCrvJointsOptions.PreventExtraInflections = optPrevInflections.CurrentValue;
                    SmoothCrvJointsOptions.PreserveInternalContinuity = optPreserveIntCont.CurrentValue;

                    SmoothCrvJointsOptions.DeleteInput = optAction.CurrentValue;
                    SmoothCrvJointsOptions.Echo = optEcho.CurrentValue;
                    SmoothCrvJointsOptions.Debug = optDebug.CurrentValue;

                    SmoothCrvJointsOptions.Save(this.Settings);
                    continue;
                }
                else if (res == GetResult.Object)
                {
                    break;
                }
                return Result.Cancel;
            }

            ObjRef[] objRefs = go.Objects();
            if (objRefs == null || objRefs.Length == 0) return Result.Cancel;

            int processedCount = 0;

            foreach (var objRef in objRefs)
            {
                PolyCurve originalPc = objRef.Curve() as PolyCurve;
                if (originalPc == null) continue;

                if (SmoothCrvJointsOptions.Debug)
                {
                    RhinoApp.WriteLine($"--- Processing PolyCurve ({originalPc.SegmentCount} Segments) ---");
                }

                Curve newCurve = PolyCurveSmoothingSolver.Solve(
                    originalPc,
                    continuityMode: SmoothCrvJointsOptions.ContinuityMode,
                    minKinkAngle: SmoothCrvJointsOptions.MinKinkAngle,
                    skipAngleTolDeg: SmoothCrvJointsOptions.SkipAngleTolDeg,
                    skipCurvTolPct: SmoothCrvJointsOptions.SkipCurvTolPct,
                    devTol: SmoothCrvJointsOptions.DevTol,
                    skipIfAlreadyAtContinuity: SmoothCrvJointsOptions.SkipIfAlreadyAtContinuity,
                    limitCrvDev: SmoothCrvJointsOptions.LimitCrvDev,
                    lineMode: SmoothCrvJointsOptions.LineMode,
                    arcMode: SmoothCrvJointsOptions.ArcMode,
                    nurbsMode: SmoothCrvJointsOptions.NurbsMode,
                    incrAsNeeded: SmoothCrvJointsOptions.IncrAsNeeded,
                    preventExtraInflections: SmoothCrvJointsOptions.PreventExtraInflections,
                    preserveInternalContinuity: SmoothCrvJointsOptions.PreserveInternalContinuity,
                    maxInternalContinuity: SmoothCrvJointsOptions.MaxInternalContinuity,
                    preserveOpenEnds: SmoothCrvJointsOptions.PreserveOpenEnds,
                    posTol: SmoothCrvJointsOptions.PosTol,
                    globalRefCurve: null,
                    globalDevTol: double.MaxValue,
                    debug: SmoothCrvJointsOptions.Debug
                );

                if (newCurve != null && !ReferenceEquals(newCurve, originalPc))
                {
                    ProcessResults(doc, objRef, originalPc, newCurve);
                    newCurve.Dispose();
                    processedCount++;
                }
                else
                {
                    if (SmoothCrvJointsOptions.Echo)
                        RhinoApp.WriteLine("No segments were replaced for this curve.");
                }
            }

            doc.Views.Redraw();
            return processedCount > 0 ? Result.Success : Result.Failure;
        }

        private void ProcessResults(RhinoDoc doc, ObjRef objRef, Curve originalCrv, Curve newCrv)
        {
            if (SmoothCrvJointsOptions.DeleteInput)
            {
                if (doc.Objects.Replace(objRef.ObjectId, newCrv))
                {
                    if (SmoothCrvJointsOptions.Echo) RhinoApp.WriteLine("Curve was replaced.");
                    doc.Objects.Select(objRef.ObjectId);
                }
            }
            else
            {
                Guid g1 = doc.Objects.AddCurve(newCrv);
                if (g1 != Guid.Empty)
                {
                    if (SmoothCrvJointsOptions.Echo) RhinoApp.WriteLine("Curve was added.");
                    doc.Objects.Select(g1);
                }
            }

            if (SmoothCrvJointsOptions.Echo || SmoothCrvJointsOptions.Debug)
            {
                int prec = doc.ModelDistanceDisplayPrecision;

                int infPre = originalCrv.InflectionPoints()?.Length ?? 0;
                int infPost = newCrv.InflectionPoints()?.Length ?? 0;

                double? radPre = RadiusMinimaMath.GetMinimumRadius(originalCrv);
                double? radPost = RadiusMinimaMath.GetMinimumRadius(newCrv);

                string sRadPre = radPre.HasValue ? FormatUtils.FormatDistance(radPre.Value, prec) : "(None)";
                string sRadPost = radPost.HasValue ? FormatUtils.FormatDistance(radPost.Value, prec) : "(None)";

                double maxDev = CurveMatchMath.GetMaximumDeviation(originalCrv, newCrv);
                string sDev = FormatUtils.FormatDistance(maxDev, prec);

                RhinoApp.WriteLine($"InflectionCount:{infPre}->{infPost}  MinimumRadius:{sRadPre}->{sRadPost}  Deviation:{sDev}");
            }
        }
    }
}
