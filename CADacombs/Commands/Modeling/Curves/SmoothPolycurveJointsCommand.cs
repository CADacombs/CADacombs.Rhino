using System;
using System.Collections.Generic;
using System.Diagnostics;
using Rhino;
using Rhino.Commands;
using Rhino.DocObjects;
using Rhino.Geometry;
using Rhino.Input;
using Rhino.Input.Custom;
using Rhino.UI;
using CADacombs.Core;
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

        private readonly string[] _continuityOptions =
        {
            "G1",
            "G2WithG1Fallback",
            "G2Only",
            "G3WithFallback",
            "G3Only"
        };

        private readonly string[] _preserveOpenNames =
        {
            "None",
            "Position",
            "Tangency",
            "Curvature",
            "G3"
        };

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
            go.SetCommandPrompt("Select curves to smooth joints");
            go.GeometryFilter = ObjectType.Curve;
            go.SubObjectSelect = false;
            go.GroupSelect = true;
            go.EnablePreSelect(true, true);

            go.SetCustomGeometryFilter((RhinoObject rhObj, GeometryBase geom, ComponentIndex compIdx) =>
            {
                if (rhObj.ObjectType == ObjectType.InstanceReference) return false;
                return geom is Curve;
            });

            go.GetMultiple(1, 0);
            if (go.CommandResult() != Result.Success)
                return go.CommandResult();

            CollectValidCurves(go.Objects(), out List<ObjRef> validRefs, out List<Curve> inputCurves);
            if (inputCurves.Count == 0)
                return Result.Cancel;

            return ShowDialogAndCommit(doc, validRefs, inputCurves);
        }

        private Result RunScripted(RhinoDoc doc)
        {
            var validRefs = new List<ObjRef>();
            var inputCurves = new List<Curve>();

            var go = new GetObject();
            go.SetCommandPrompt("Select curves to smooth joints");
            go.GeometryFilter = ObjectType.Curve;
            go.SubObjectSelect = false;
            go.GroupSelect = true;
            go.EnablePreSelect(true, true);
            go.AcceptNumber(true, true);

            go.SetCustomGeometryFilter((RhinoObject rhObj, GeometryBase geom, ComponentIndex compIdx) =>
            {
                if (rhObj.ObjectType == ObjectType.InstanceReference) return false;
                return geom is Curve;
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

                var optJoinCurves = new OptionToggle(SmoothCrvJointsOptions.JoinSeparateCurves, "No", "Yes");
                var optMaxGap = new OptionDouble(SmoothCrvJointsOptions.MaxJoinGap);
                go.AddOptionToggle("JoinCurves", ref optJoinCurves);
                if (SmoothCrvJointsOptions.JoinSeparateCurves)
                {
                    go.AddOptionDouble("MaxJoinGap", ref optMaxGap);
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

                    ApplyCliOptionValues(doc, optMinKink, optLimitDev, optDevTol, optJoinCurves, optMaxGap, optDeleteInput, optDupAttrs, optDebug);
                    SmoothCrvJointsOptions.Save(this.Settings);
                    continue;
                }
                else if (res == GetResult.Object)
                {
                    CollectValidCurves(go.Objects(), out validRefs, out inputCurves);
                    break;
                }

                return Result.Cancel;
            }

            if (inputCurves.Count == 0)
                return Result.Cancel;

            doc.Objects.UnselectAll();

            double docAbsTol = CurveConvertUtils.GetDocAbsTol(doc);
            List<CurveChainGroup> chainGroups = CurveConnectLogic.BuildChainedCurveGroups(
                inputCurves,
                SmoothCrvJointsOptions.JoinSeparateCurves,
                SmoothCrvJointsOptions.MaxJoinGap,
                SmoothCrvJointsOptions.MinKinkAngle,
                docAbsTol);

            int processedCount = 0;
            var pendingGroups = new List<(IReadOnlyList<int> SourceIndices, Curve NewCurve)>(chainGroups.Count);
            bool wasCancelled = false;

            try
            {
                var cliSw = Stopwatch.StartNew();
                long lastUiPumpMs = 0;

                using (var escape = new EscapeTracker())
                {
                    bool ShouldAbortCli()
                    {
                        long nowMs = cliSw.ElapsedMilliseconds;
                        if (nowMs - lastUiPumpMs >= 45)
                        {
                            lastUiPumpMs = nowMs;
                            RhinoApp.Wait();
                        }
                        return escape.IsCanceled;
                    }

                    for (int g = 0; g < chainGroups.Count; g++)
                    {
                        if (ShouldAbortCli())
                        {
                            wasCancelled = true;
                            break;
                        }

                        CurveChainGroup grp = chainGroups[g];
                        bool forceAssemble = grp.WasJoinedFromMultiple || grp.AnyGapConnected;
                        Curve singleOrig = grp.SourceIndices.Count == 1 ? inputCurves[grp.SourceIndices[0]] : null;

                        if (SmoothCrvJointsOptions.Debug)
                        {
                            RhinoApp.WriteLine(
                                $"--- Processing Chain {g + 1} ({grp.Segments.Count} segment(s) from {grp.SourceIndices.Count} curve(s)) ---");
                        }

                        Curve newCurve = null;
                        bool modified = false;

                        try
                        {
                            using (CurveProgressScope.Push(null, ShouldAbortCli))
                            {
                                if (!forceAssemble && singleOrig is PolyCurve origPc)
                                {
                                    Curve solvedPc = PolyCurveSmoothingSolver.Solve(
                                        origPc,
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
                                        debug: SmoothCrvJointsOptions.Debug);

                                    if (solvedPc != null && !ReferenceEquals(solvedPc, origPc))
                                    {
                                        newCurve = solvedPc;
                                        modified = true;
                                    }
                                }
                                else
                                {
                                    var chainRes = PolyCurveSmoothingSolver.SolveSegmentChain(
                                        grp.Segments,
                                        isClosedLoop: grp.IsClosedLoop,
                                        forceAssembleResult: forceAssemble,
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
                                        debug: SmoothCrvJointsOptions.Debug);

                                    if (chainRes.Modified && chainRes.Result != null)
                                    {
                                        newCurve = chainRes.Result;
                                        modified = true;
                                    }
                                    else
                                    {
                                        chainRes.Result?.Dispose();
                                    }
                                }
                            }
                        }
                        catch (OperationCanceledException)
                        {
                            newCurve?.Dispose();
                            newCurve = null;
                            modified = false;
                            wasCancelled = true;
                            break;
                        }

                        if (escape.IsCanceled)
                        {
                            newCurve?.Dispose();
                            wasCancelled = true;
                            break;
                        }

                        pendingGroups.Add((grp.SourceIndices, modified ? newCurve : null));
                    }
                }

                if (wasCancelled)
                {
                    RhinoApp.WriteLine("ccSmoothPolycrvJoints cancelled by user.");
                    doc.Views.Redraw();
                    return Result.Cancel;
                }

                for (int k = 0; k < pendingGroups.Count; k++)
                {
                    if (pendingGroups[k].NewCurve != null)
                    {
                        if (CommitGroupResults(doc, validRefs, inputCurves, pendingGroups[k].SourceIndices, pendingGroups[k].NewCurve))
                            processedCount++;
                    }
                    else if (SmoothCrvJointsOptions.Echo)
                    {
                        RhinoApp.WriteLine("No segments were replaced for this curve.");
                    }
                }
            }
            finally
            {
                for (int k = 0; k < pendingGroups.Count; k++)
                    pendingGroups[k].NewCurve?.Dispose();
                for (int i = 0; i < chainGroups.Count; i++)
                    chainGroups[i]?.Dispose();
            }

            doc.Views.Redraw();
            return processedCount > 0 ? Result.Success : Result.Failure;
        }

        private Result ShowDialogAndCommit(RhinoDoc doc, List<ObjRef> validRefs, List<Curve> inputCurves)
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
            int groupCount = dialog.ResultCurves.Count;

            for (int i = 0; i < groupCount; i++)
            {
                bool wasMod = i < dialog.CurveWasModified.Count && dialog.CurveWasModified[i];
                Curve resCrv = dialog.ResultCurves[i];
                IReadOnlyList<int> srcIndices = (dialog.ResultGroupSourceIndices != null && i < dialog.ResultGroupSourceIndices.Count)
                    ? dialog.ResultGroupSourceIndices[i]
                    : (i < validRefs.Count ? (IReadOnlyList<int>)new[] { i } : Array.Empty<int>());

                if (wasMod && resCrv != null && srcIndices.Count > 0)
                {
                    if (CommitGroupResults(doc, validRefs, inputCurves, srcIndices, resCrv))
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
            OptionToggle optJoinCurves,
            OptionDouble optMaxGap,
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

            SmoothCrvJointsOptions.JoinSeparateCurves = optJoinCurves.CurrentValue;
            SmoothCrvJointsOptions.MaxJoinGap = optMaxGap.CurrentValue > 0.0
                ? optMaxGap.CurrentValue
                : SmoothCrvJointsOptions.GetDefaultMaxJoinGap(doc);

            SmoothCrvJointsOptions.DeleteInput = optDeleteInput.CurrentValue;
            SmoothCrvJointsOptions.DuplicateAttributes = optDupAttrs.CurrentValue;
            SmoothCrvJointsOptions.Debug = optDebug.CurrentValue;
        }

        private static void CollectValidCurves(ObjRef[] objRefs, out List<ObjRef> validRefs, out List<Curve> inputCurves)
        {
            validRefs = new List<ObjRef>();
            inputCurves = new List<Curve>();
            if (objRefs == null) return;

            foreach (var objRef in objRefs)
            {
                Curve c = objRef?.Curve();
                if (c != null)
                {
                    validRefs.Add(objRef);
                    inputCurves.Add(c);
                }
            }
        }

        private bool CommitGroupResults(
            RhinoDoc doc,
            IReadOnlyList<ObjRef> validRefs,
            IReadOnlyList<Curve> allInputCurves,
            IReadOnlyList<int> sourceIndices,
            Curve newCrv)
        {
            if (sourceIndices == null || sourceIndices.Count == 0 || newCrv == null)
                return false;

            ObjRef primaryRef = validRefs[sourceIndices[0]];
            bool committed = false;

            if (SmoothCrvJointsOptions.DeleteInput)
            {
                if (doc.Objects.Replace(primaryRef.ObjectId, newCrv))
                {
                    for (int k = 1; k < sourceIndices.Count; k++)
                    {
                        int secIdx = sourceIndices[k];
                        if (secIdx >= 0 && secIdx < validRefs.Count)
                            doc.Objects.Delete(validRefs[secIdx].ObjectId, true);
                    }

                    if (SmoothCrvJointsOptions.Echo)
                    {
                        RhinoApp.WriteLine(sourceIndices.Count > 1
                            ? $"Joined and smoothed {sourceIndices.Count} curves into 1 curve."
                            : "Curve was replaced.");
                    }
                    doc.Objects.Select(primaryRef.ObjectId);
                    committed = true;
                }
            }
            else
            {
                ObjectAttributes attrs;
                if (SmoothCrvJointsOptions.DuplicateAttributes && primaryRef.Object()?.Attributes != null)
                {
                    attrs = primaryRef.Object().Attributes.Duplicate();
                }
                else
                {
                    attrs = doc.CreateDefaultAttributes();
                    attrs.LayerIndex = doc.Layers.CurrentLayerIndex;
                }

                Guid g1 = doc.Objects.AddCurve(newCrv, attrs);
                if (g1 != Guid.Empty)
                {
                    if (SmoothCrvJointsOptions.Echo)
                    {
                        RhinoApp.WriteLine(sourceIndices.Count > 1
                            ? $"Added joined and smoothed curve from {sourceIndices.Count} input curves."
                            : "Curve was added.");
                    }
                    doc.Objects.Select(g1);
                    committed = true;
                }
            }

            if (committed && (SmoothCrvJointsOptions.Echo || SmoothCrvJointsOptions.Debug))
            {
                int prec = doc.ModelDistanceDisplayPrecision;
                int infPre = 0;
                double? radPre = null;
                var origMembers = new List<Curve>(sourceIndices.Count);

                for (int k = 0; k < sourceIndices.Count; k++)
                {
                    Curve orig = allInputCurves[sourceIndices[k]];
                    if (orig == null) continue;
                    origMembers.Add(orig);
                    infPre += orig.InflectionPoints()?.Length ?? 0;
                    double? r = RadiusMinimaMath.GetMinimumRadius(orig);
                    if (r.HasValue) radPre = radPre.HasValue ? Math.Min(radPre.Value, r.Value) : r.Value;
                }

                int infPost = newCrv.InflectionPoints()?.Length ?? 0;
                double? radPost = RadiusMinimaMath.GetMinimumRadius(newCrv);

                string sRadPre = radPre.HasValue ? FormatUtils.FormatForReport(radPre.Value, prec) : "(None)";
                string sRadPost = radPost.HasValue ? FormatUtils.FormatForReport(radPost.Value, prec) : "(None)";

                double sampleTol = Math.Max(1e-6, 0.1 * CurveConvertUtils.GetDocAbsTol(doc));
                double maxDev = CurvePreviewOverlayHelper.TryFindGroupMaxDeviation(origMembers, newCrv, sampleTol, out double grpDev, out _, out _)
                    ? grpDev
                    : (origMembers.Count == 1 ? CurveMatchMath.GetMaximumDeviation(origMembers[0], newCrv) : 0.0);

                string sDev = FormatUtils.FormatForReport(maxDev, prec);
                RhinoApp.WriteLine($"InflectionCount:{infPre}->{infPost}  MinimumRadius:{sRadPre}->{sRadPost}  Deviation:{sDev}");
            }

            return committed;
        }
    }
}
