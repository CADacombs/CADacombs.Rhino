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
        private readonly string[] _preserveOpenNames = { "None", "Position", "Tangency", "Curvature" };
        private readonly string[] _lineModeNames = { "Lock", "KeepAsLine", "ConvertToNURBS" };
        private readonly string[] _arcModeNames = { "Lock", "KeepAsArc", "ConvertToNURBS" };
        private readonly string[] _nurbsModeNames = { "Lock", "ExtendTrim", "Deform" };

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            SmoothCrvJointsOptions.Load(this.Settings);
            if (SmoothCrvJointsOptions.EnsureDefaultsAndSyncUnits(doc))
                SmoothCrvJointsOptions.Save(this.Settings);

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
            go.EnablePreSelect(true, true);

            go.SetCustomGeometryFilter((RhinoObject rhObj, GeometryBase geom, ComponentIndex compIdx) =>
            {
                if (rhObj.ObjectType == ObjectType.InstanceReference) return false;
                return geom is PolyCurve;
            });

            go.GetMultiple(1, 0);
            if (go.CommandResult() != Result.Success)
                return go.CommandResult();

            CollectValidPolyCurves(go.Objects(), out List<ObjRef> validRefs, out List<PolyCurve> inputCurves);
            if (inputCurves.Count == 0)
                return Result.Cancel;

            return ShowDialogAndCommit(doc, validRefs, inputCurves);
        }

        private Result RunScripted(RhinoDoc doc)
        {
            var validRefs = new List<ObjRef>();
            var inputCurves = new List<PolyCurve>();

            var go = new GetObject();
            go.SetCommandPrompt("Select polycurves to smooth joints");
            go.GeometryFilter = ObjectType.Curve;
            go.SubObjectSelect = false;
            go.GroupSelect = true;
            go.EnablePreSelect(true, true);
            go.AcceptNumber(true, true);

            go.SetCustomGeometryFilter((RhinoObject rhObj, GeometryBase geom, ComponentIndex compIdx) =>
            {
                if (rhObj.ObjectType == ObjectType.InstanceReference) return false;
                return geom is PolyCurve;
            });

            while (true)
            {
                go.ClearCommandOptions();

                int idxContinuity = go.AddOptionList("Continuity", _continuityOptions, SmoothCrvJointsOptions.ContinuityMode);
                int idxOpenEnds = go.AddOptionList("OpenEnds", _preserveOpenNames, SmoothCrvJointsOptions.PreserveOpenEnds);

                var optMinKink = new OptionDouble(SmoothCrvJointsOptions.MinKinkAngle);
                go.AddOptionDouble("MinKink", ref optMinKink);

                int idxLineMode = go.AddOptionList("Lines", _lineModeNames, SmoothCrvJointsOptions.LineMode);
                int idxArcMode = go.AddOptionList("Arcs", _arcModeNames, SmoothCrvJointsOptions.ArcMode);
                int idxNurbsMode = go.AddOptionList("NURBS", _nurbsModeNames, SmoothCrvJointsOptions.NurbsMode);

                var optLimitDev = new OptionToggle(SmoothCrvJointsOptions.LimitCrvDev, "No", "Yes");
                var optDevTol = new OptionDouble(SmoothCrvJointsOptions.DevTol);
                go.AddOptionToggle("LimitDev", ref optLimitDev);
                int idxPresets = -1;
                if (SmoothCrvJointsOptions.LimitCrvDev)
                {
                    go.AddOptionDouble("MaxDistDev", ref optDevTol);
                    idxPresets = go.AddOption("DevTolPresets");
                }

                var optDeleteInput = new OptionToggle(SmoothCrvJointsOptions.DeleteInput, "No", "Yes");
                var optDupAttrs = new OptionToggle(SmoothCrvJointsOptions.DuplicateAttributes, "No", "Yes");
                var optDebug = new OptionToggle(SmoothCrvJointsOptions.Debug, "No", "Yes");
                go.AddOptionToggle("DeleteInput", ref optDeleteInput);
                if (!SmoothCrvJointsOptions.DeleteInput)
                {
                    go.AddOptionToggle("DuplicateAttributes", ref optDupAttrs);
                }
                go.AddOptionToggle("Debug", ref optDebug);

                int idxDialog = go.AddOption("Dialog");

                GetResult res = go.GetMultiple(1, 0);

                if (res == GetResult.Number)
                {
                    double num = go.Number();
                    SmoothCrvJointsOptions.LimitCrvDev = true;
                    SmoothCrvJointsOptions.DevTol = num > 0.0 ? num : SmoothCrvJointsOptions.GetDefaultDevTol(doc);
                    SmoothCrvJointsOptions.Save(this.Settings);
                    continue;
                }
                else if (res == GetResult.Option)
                {
                    var opt = go.Option();
                    if (opt.Index == idxDialog)
                    {
                        SmoothCrvJointsOptions.Save(this.Settings);
                        return RunInteractive(doc);
                    }

                    if (idxPresets != -1 && opt.Index == idxPresets)
                    {
                        if (CurveConvertUtils.RunDevTolPresetsMenu(doc, out double presetTol))
                        {
                            SmoothCrvJointsOptions.DevTol = presetTol;
                            SmoothCrvJointsOptions.Save(this.Settings);
                        }
                        continue;
                    }

                    if (opt.Index == idxContinuity) SmoothCrvJointsOptions.ContinuityMode = opt.CurrentListOptionIndex;
                    else if (opt.Index == idxOpenEnds) SmoothCrvJointsOptions.PreserveOpenEnds = opt.CurrentListOptionIndex;
                    else if (opt.Index == idxLineMode) SmoothCrvJointsOptions.LineMode = opt.CurrentListOptionIndex;
                    else if (opt.Index == idxArcMode) SmoothCrvJointsOptions.ArcMode = opt.CurrentListOptionIndex;
                    else if (opt.Index == idxNurbsMode) SmoothCrvJointsOptions.NurbsMode = opt.CurrentListOptionIndex;

                    ApplyCliOptionValues(doc, optMinKink, optLimitDev, optDevTol, optDeleteInput, optDupAttrs, optDebug);
                    SmoothCrvJointsOptions.Save(this.Settings);
                    continue;
                }
                else if (res == GetResult.Object)
                {
                    CollectValidPolyCurves(go.Objects(), out validRefs, out inputCurves);
                    break;
                }

                return Result.Cancel;
            }

            if (inputCurves.Count == 0)
                return Result.Cancel;

            doc.Objects.UnselectAll();

            int processedCount = 0;

            for (int i = 0; i < validRefs.Count; i++)
            {
                PolyCurve originalPc = inputCurves[i];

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
                    ProcessResults(doc, validRefs[i], originalPc, newCurve);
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

        private Result ShowDialogAndCommit(RhinoDoc doc, List<ObjRef> validRefs, List<PolyCurve> inputCurves)
        {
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

        private static void ApplyCliOptionValues(
            RhinoDoc doc,
            OptionDouble optMinKink,
            OptionToggle optLimitDev,
            OptionDouble optDevTol,
            OptionToggle optDeleteInput,
            OptionToggle optDupAttrs,
            OptionToggle optDebug)
        {
            SmoothCrvJointsOptions.MinKinkAngle = optMinKink.CurrentValue > 0.0
                ? optMinKink.CurrentValue
                : 5.0;

            SmoothCrvJointsOptions.LimitCrvDev = optLimitDev.CurrentValue;
            SmoothCrvJointsOptions.DevTol = optDevTol.CurrentValue > 0.0
                ? optDevTol.CurrentValue
                : SmoothCrvJointsOptions.GetDefaultDevTol(doc);

            SmoothCrvJointsOptions.DeleteInput = optDeleteInput.CurrentValue;
            SmoothCrvJointsOptions.DuplicateAttributes = optDupAttrs.CurrentValue;
            SmoothCrvJointsOptions.Debug = optDebug.CurrentValue;
        }

        private static void CollectValidPolyCurves(ObjRef[] objRefs, out List<ObjRef> validRefs, out List<PolyCurve> inputCurves)
        {
            validRefs = new List<ObjRef>();
            inputCurves = new List<PolyCurve>();
            if (objRefs == null) return;

            foreach (var objRef in objRefs)
            {
                if (objRef?.Curve() is PolyCurve pc)
                {
                    validRefs.Add(objRef);
                    inputCurves.Add(pc);
                }
            }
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
                ObjectAttributes attrs;
                if (SmoothCrvJointsOptions.DuplicateAttributes && objRef.Object()?.Attributes != null)
                {
                    attrs = objRef.Object().Attributes.Duplicate();
                }
                else
                {
                    attrs = doc.CreateDefaultAttributes();
                    attrs.LayerIndex = doc.Layers.CurrentLayerIndex;
                }

                Guid g1 = doc.Objects.AddCurve(newCrv, attrs);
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

                string sRadPre = radPre.HasValue ? FormatUtils.FormatForReport(radPre.Value, prec) : "(None)";
                string sRadPost = radPost.HasValue ? FormatUtils.FormatForReport(radPost.Value, prec) : "(None)";

                double maxDev = CurveMatchMath.GetMaximumDeviation(originalCrv, newCrv);
                string sDev = FormatUtils.FormatForReport(maxDev, prec);

                RhinoApp.WriteLine($"InflectionCount:{infPre}->{infPost}  MinimumRadius:{sRadPre}->{sRadPost}  Deviation:{sDev}");
            }
        }
    }
}
