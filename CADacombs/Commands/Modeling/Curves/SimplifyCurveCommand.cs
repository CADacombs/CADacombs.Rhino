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
    public class SimplifyCrvCommand : Command
    {
        public SimplifyCrvCommand() { Instance = this; }
        public static SimplifyCrvCommand Instance { get; private set; }

        public override string EnglishName => "ccSimplifyCrv";

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            SimplifyCrvOptions.Load(this.Settings);
            if (SimplifyCrvOptions.EnsureDefaultsAndSyncUnits(doc))
                SimplifyCrvOptions.Save(this.Settings);

            if (mode == RunMode.Interactive)
            {
                return RunInteractive(doc);
            }

            return RunScripted(doc);
        }

        private Result RunInteractive(RhinoDoc doc)
        {
            var go = new GetObject();
            go.SetCommandPrompt("Select curves to simplify");
            go.GeometryFilter = ObjectType.Curve;
            go.SubObjectSelect = false;
            go.GroupSelect = true;
            go.EnablePreSelect(true, true);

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
            go.SetCommandPrompt("Select curves to simplify");
            go.GeometryFilter = ObjectType.Curve;
            go.SubObjectSelect = false;
            go.GroupSelect = true;
            go.EnablePreSelect(true, true);
            go.AcceptNumber(true, true);

            while (true)
            {
                go.ClearCommandOptions();

                var optDistTol = new OptionDouble(SimplifyCrvOptions.DistanceTolerance);
                var optMinSegLen = new OptionDouble(SimplifyCrvOptions.MinSegmentLength);
                var optAbsorbExisting = new OptionToggle(SimplifyCrvOptions.AbsorbMicroSegments, "No", "Yes");
                var optMinKink = new OptionDouble(SimplifyCrvOptions.MinKinkAngle);
                var optPriority = new OptionToggle(SimplifyCrvOptions.PriorityMode == 1, "SimplerCurveTypes", "JointContinuity");
                var optDeleteInput = new OptionToggle(SimplifyCrvOptions.DeleteInput, "No", "Yes");
                var optDupAttrs = new OptionToggle(SimplifyCrvOptions.DuplicateAttributes, "No", "Yes");
                var optDebug = new OptionToggle(SimplifyCrvDialog.PrintDebugLog, "No", "Yes");

                go.AddOptionDouble("MaxDistDev", ref optDistTol);
                int idxPresets = go.AddOption("DevTolPresets");
                go.AddOptionDouble("MinSegLen", ref optMinSegLen);
                go.AddOptionToggle("AbsorbExisting", ref optAbsorbExisting);
                go.AddOptionDouble("MinKink", ref optMinKink);
                go.AddOptionToggle("Priority", ref optPriority);
                go.AddOptionToggle("DeleteInput", ref optDeleteInput);
                if (!SimplifyCrvOptions.DeleteInput)
                {
                    go.AddOptionToggle("DuplicateAttributes", ref optDupAttrs);
                }
                go.AddOptionToggle("Debug", ref optDebug);
                int idxDialog = go.AddOption("Dialog");

                GetResult res = go.GetMultiple(1, 0);

                if (res == GetResult.Number)
                {
                    double num = go.Number();
                    SimplifyCrvOptions.DistanceTolerance = num < 0.0
                        ? SimplifyCrvOptions.GetDefaultDistTol(doc)
                        : Math.Max(num, RhinoMath.ZeroTolerance);
                    SimplifyCrvOptions.Save(this.Settings);
                    continue;
                }
                else if (res == GetResult.Option)
                {
                    var opt = go.Option();
                    if (opt.Index == idxDialog)
                    {
                        SimplifyCrvOptions.Save(this.Settings);
                        return RunInteractive(doc);
                    }

                    if (opt.Index == idxPresets)
                    {
                        if (CurveConvertUtils.RunDevTolPresetsMenu(doc, out double presetTol))
                        {
                            SimplifyCrvOptions.DistanceTolerance = presetTol;
                            SimplifyCrvOptions.Save(this.Settings);
                        }
                        continue;
                    }

                    ApplyCliOptionValues(doc, optDistTol, optMinSegLen, optAbsorbExisting, optMinKink, optPriority, optDeleteInput, optDupAttrs, optDebug);
                    SimplifyCrvOptions.Save(this.Settings);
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

            int outputCount = 0;
            double maxDeviation = 0.0;
            bool debugLog = SimplifyCrvDialog.PrintDebugLog;
            var pendingCommits = new List<(ObjRef Ref, Curve Curve)>(validRefs.Count);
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

                    for (int i = 0; i < validRefs.Count; i++)
                    {
                        if (ShouldAbortCli())
                        {
                            wasCancelled = true;
                            break;
                        }

                        Curve inputCurve = inputCurves[i];
                        var crvSw = debugLog ? Stopwatch.StartNew() : null;

                        (Curve ResultCurve, int OriginalSegments, int NewSegments, double MaxDev) result;
                        using (CurveProgressScope.Push(null, ShouldAbortCli))
                        {
                            result = SimplifyCrvLogic.ExecutePipeline(
                                inputCurve,
                                SimplifyCrvOptions.DistanceTolerance,
                                SimplifyCrvOptions.MinKinkAngle,
                                SimplifyCrvOptions.LineDistanceTolerance,
                                SimplifyCrvOptions.ArcBulgeTolerance,
                                SimplifyCrvOptions.MinSegmentLength,
                                SimplifyCrvOptions.ConvertLines,
                                SimplifyCrvOptions.ConvertArcs,
                                SimplifyCrvOptions.SmoothJoints,
                                SimplifyCrvOptions.SmoothJointsMode,
                                SimplifyCrvOptions.ConvertBeziers,
                                SimplifyCrvOptions.TargetDegrees,
                                SimplifyCrvOptions.MakeUniform,
                                SimplifyCrvOptions.KnotSplitMode,
                                SimplifyCrvOptions.MergePolylines,
                                SimplifyCrvOptions.SmoothLineMode,
                                SimplifyCrvOptions.SmoothArcMode,
                                SimplifyCrvOptions.SmoothNurbsMode,
                                SimplifyCrvOptions.SmoothIncrAsNeeded,
                                SimplifyCrvOptions.SmoothPreventExtraInflections,
                                SimplifyCrvOptions.SmoothPreserveInternalContinuity,
                                SimplifyCrvOptions.SmoothMaxInternalContinuity,
                                SimplifyCrvOptions.SmoothPreserveOpenEnds,
                                SimplifyCrvOptions.UniformTargetDegrees,
                                SimplifyCrvOptions.PriorityMode,
                                SimplifyCrvOptions.BezierMatchInputDegree,
                                SimplifyCrvOptions.UniformIncreaseSpans,
                                SimplifyCrvOptions.ConvertToNonrational,
                                SimplifyCrvOptions.PreserveArcShapedCurves,
                                SimplifyCrvOptions.PreserveOtherRationalConics,
                                SimplifyCrvOptions.AbsorbMicroSegments,
                                SimplifyCrvOptions.PriorityBudgetPct
                            );
                        }

                        if (escape.IsCanceled)
                        {
                            if (result.ResultCurve != null && !ReferenceEquals(result.ResultCurve, inputCurve))
                                result.ResultCurve.Dispose();
                            wasCancelled = true;
                            break;
                        }

                        if (debugLog && crvSw != null)
                        {
                            crvSw.Stop();
                            string inType = inputCurve?.GetType().Name ?? "Null";
                            string outType = result.ResultCurve?.GetType().Name ?? "Null";
                            RhinoApp.WriteLine(
                                $"[SimplifyCrv] Curve {i + 1}: {inType} ({result.OriginalSegments} segs) -> {outType} ({result.NewSegments} segs) | MaxDev={result.MaxDev:E3} | {crvSw.ElapsedMilliseconds} ms");
                        }

                        Curve resCrv = result.ResultCurve;
                        if (resCrv != null && HasCurveChanged(inputCurve, resCrv, result.MaxDev))
                        {
                            maxDeviation = Math.Max(maxDeviation, result.MaxDev);
                            Curve commitCopy = ReferenceEquals(resCrv, inputCurve) ? resCrv.DuplicateCurve() : resCrv;
                            pendingCommits.Add((validRefs[i], commitCopy));
                        }
                        else if (resCrv != null && !ReferenceEquals(resCrv, inputCurve))
                        {
                            resCrv.Dispose();
                        }
                    }
                }

                if (wasCancelled)
                {
                    RhinoApp.WriteLine("ccSimplifyCrv cancelled by user.");
                    doc.Views.Redraw();
                    return Result.Cancel;
                }

                for (int k = 0; k < pendingCommits.Count; k++)
                {
                    if (CommitCurveResult(doc, pendingCommits[k].Ref, pendingCommits[k].Curve, SimplifyCrvOptions.DeleteInput, SimplifyCrvOptions.DuplicateAttributes))
                        outputCount++;
                }
            }
            finally
            {
                for (int k = 0; k < pendingCommits.Count; k++)
                    pendingCommits[k].Curve?.Dispose();
            }

            if (outputCount > 0)
            {
                int prec = doc.ModelDistanceDisplayPrecision;
                RhinoApp.WriteLine($"Successfully simplified {outputCount} curve(s). Max Deviation: {FormatUtils.FormatForReport(maxDeviation, prec)}");
            }
            else
            {
                RhinoApp.WriteLine("No curves were modified.");
            }

            doc.Views.Redraw();
            return outputCount > 0 ? Result.Success : Result.Nothing;
        }

        private Result ShowDialogAndCommit(RhinoDoc doc, List<ObjRef> validRefs, List<Curve> inputCurves)
        {
            doc.Objects.UnselectAll();
            doc.Views.Redraw();

            var conduit = new SimplifyCrvConduit { Enabled = true };
            var dialog = new SimplifyCrvDialog(inputCurves, conduit);
            var parent = RhinoEtoApp.MainWindowForDocument(doc);

            RhinoApp.SetCommandPrompt("Continue in dialog...");
            dialog.ShowSemiModal(doc, parent);
            RhinoApp.SetCommandPrompt("Command complete.");

            SimplifyCrvOptions.Save(this.Settings);

            conduit.Enabled = false;
            conduit.PreviewCurves = null;
            doc.Views.Redraw();

            if (!dialog.Result || !dialog.AnyOptionChecked || !dialog.HasChanges || dialog.ResultCurves == null)
            {
                if (dialog.ResultCurves != null)
                {
                    foreach (var rc in dialog.ResultCurves)
                    {
                        if (rc != null && !inputCurves.Contains(rc)) rc.Dispose();
                    }
                }
                return Result.Cancel;
            }

            int outputCount = 0;
            for (int i = 0; i < validRefs.Count; i++)
            {
                if (i < dialog.ResultCurves.Count && dialog.ResultCurves[i] != null)
                {
                    Curve resCrv = dialog.ResultCurves[i];
                    if (CommitCurveResult(doc, validRefs[i], resCrv, dialog.DeleteInput, dialog.DuplicateAttributes))
                        outputCount++;

                    if (!inputCurves.Contains(resCrv))
                        resCrv.Dispose();
                }
            }

            if (outputCount > 0)
            {
                int prec = doc.ModelDistanceDisplayPrecision;
                RhinoApp.WriteLine($"Successfully simplified {outputCount} curve(s). Max Deviation: {FormatUtils.FormatForReport(dialog.MaxDeviation, prec)}");
            }

            doc.Views.Redraw();
            return Result.Success;
        }

        private static void ApplyCliOptionValues(
            RhinoDoc doc,
            OptionDouble optDistTol,
            OptionDouble optMinSegLen,
            OptionToggle optAbsorbExisting,
            OptionDouble optMinKink,
            OptionToggle optPriority,
            OptionToggle optDeleteInput,
            OptionToggle optDupAttrs,
            OptionToggle optDebug)
        {
            SimplifyCrvOptions.DistanceTolerance = optDistTol.CurrentValue < 0.0
                ? SimplifyCrvOptions.GetDefaultDistTol(doc)
                : Math.Max(optDistTol.CurrentValue, RhinoMath.ZeroTolerance);

            SimplifyCrvOptions.MinSegmentLength = optMinSegLen.CurrentValue < 0.0
                ? SimplifyCrvOptions.GetDefaultMinSegLength(doc)
                : Math.Max(optMinSegLen.CurrentValue, RhinoMath.ZeroTolerance);

            SimplifyCrvOptions.AbsorbMicroSegments = optAbsorbExisting.CurrentValue;

            SimplifyCrvOptions.MinKinkAngle = optMinKink.CurrentValue < 0.0
                ? 5.0
                : Math.Max(optMinKink.CurrentValue, RhinoMath.ZeroTolerance);

            SimplifyCrvOptions.PriorityMode = optPriority.CurrentValue ? 1 : 0;
            SimplifyCrvOptions.DeleteInput = optDeleteInput.CurrentValue;
            SimplifyCrvOptions.DuplicateAttributes = optDupAttrs.CurrentValue;
            SimplifyCrvDialog.PrintDebugLog = optDebug.CurrentValue;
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

        private static bool CommitCurveResult(RhinoDoc doc, ObjRef objRef, Curve resCrv, bool deleteInput, bool duplicateAttributes)
        {
            if (deleteInput)
            {
                if (doc.Objects.Replace(objRef.ObjectId, resCrv))
                {
                    doc.Objects.Select(objRef.ObjectId);
                    return true;
                }
            }
            else
            {
                ObjectAttributes attrs;
                if (duplicateAttributes && objRef.Object()?.Attributes != null)
                {
                    attrs = objRef.Object().Attributes.Duplicate();
                }
                else
                {
                    attrs = doc.CreateDefaultAttributes();
                    attrs.LayerIndex = doc.Layers.CurrentLayerIndex;
                }

                Guid addedId = doc.Objects.AddCurve(resCrv, attrs);
                if (addedId != Guid.Empty)
                {
                    doc.Objects.Select(addedId);
                    return true;
                }
            }
            return false;
        }

        private static bool HasCurveChanged(Curve origCrv, Curve resCrv, double maxDev)
        {
            if (maxDev > RhinoMath.ZeroTolerance) return true;
            if (origCrv == null || resCrv == null) return false;
            if (origCrv.GetType() != resCrv.GetType()) return true;

            var inStats = CurveStats.Analyze(new[] { origCrv });
            var outStats = CurveStats.Analyze(new[] { resCrv });
            if (inStats.HasDifferences(outStats)) return true;

            var inJoints = JointStats.Analyze(new[] { origCrv });
            var outJoints = JointStats.Analyze(new[] { resCrv });
            if (inJoints.HasDifferences(outJoints)) return true;

            return HasNurbsStructureDifference(origCrv, resCrv);
        }

        private static bool HasNurbsStructureDifference(Curve a, Curve b)
        {
            if (a is PolyCurve pcA && b is PolyCurve pcB)
            {
                if (pcA.SegmentCount != pcB.SegmentCount) return true;
                for (int i = 0; i < pcA.SegmentCount; i++)
                {
                    if (HasNurbsStructureDifference(pcA.SegmentCurve(i), pcB.SegmentCurve(i)))
                        return true;
                }
                return false;
            }

            if (a is NurbsCurve ncA && b is NurbsCurve ncB)
            {
                if (ncA.Degree != ncB.Degree ||
                    ncA.SpanCount != ncB.SpanCount ||
                    ncA.Points.Count != ncB.Points.Count ||
                    ncA.IsRational != ncB.IsRational ||
                    UniformityChecker.IsUniform(ncA) != UniformityChecker.IsUniform(ncB))
                {
                    return true;
                }
            }

            return false;
        }
    }
}
