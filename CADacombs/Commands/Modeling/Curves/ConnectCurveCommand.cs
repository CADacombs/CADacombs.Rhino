using System;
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
    public class ConnectCurveCommand : Command
    {
        public ConnectCurveCommand() { Instance = this; }
        public static ConnectCurveCommand Instance { get; private set; }

        public override string EnglishName => "ccConnectCrv";

        private bool _join = false;
        // Negative value means "use dynamic default = 2.0 * current ModelAbsoluteTolerance"
        private double _joinTol = -1.0;
        private UnitSystem _lastUnitSystem = UnitSystem.Unset;
        private double _lastMetersPerUnit = 0.0;
        private bool _closestPointFallback = true;

        private bool _deleteInput = true;
        private bool _duplicateAttributes = true;
        private bool _echo = true;
        private bool _debug = false;

        private static double GetDefaultJoinTol(RhinoDoc doc)
            => CurveConvertUtils.CleanScaledDouble(2.0 * CurveConvertUtils.GetDocAbsTol(doc));

        private double GetEffectiveJoinTol(RhinoDoc doc)
            => _joinTol < 0.0 ? GetDefaultJoinTol(doc) : _joinTol;

        protected override Result RunCommand(RhinoDoc doc, RunMode mode)
        {
            LoadSettings();
            SyncJoinTolUnits(doc);

            // Step 1: Select first open wire curve near its working end
            ObjRef refA = PickFirstCurve(doc);
            if (refA == null)
                return Result.Cancel;

            Curve crvA = refA.Curve();
            if (crvA == null)
                return Result.Failure;

            if (crvA.IsClosed)
            {
                if (_echo) RhinoApp.WriteLine("Closed curves are not supported.");
                doc.Objects.UnselectAll();
                doc.Views.Redraw();
                return Result.Nothing;
            }

            Point3d pickA = refA.SelectionPoint();
            bool modT1A = CurveConnectLogic.IsEndCloserToPick(crvA, pickA);
            bool canSelfConnect = CurveConnectLogic.CanConnectOwnEnds(crvA);

            // Step 2: Select second open wire curve near its working end (or opposite end of same polycurve)
            ObjRef refB = PickSecondCurve(doc, refA, crvA, pickA, modT1A, canSelfConnect);
            if (refB == null)
            {
                doc.Objects.UnselectAll();
                doc.Views.Redraw();
                return Result.Cancel;
            }

            Curve crvB = refB.Curve();
            if (crvB == null)
            {
                doc.Objects.UnselectAll();
                doc.Views.Redraw();
                return Result.Failure;
            }

            if (crvB.IsClosed)
            {
                if (_echo) RhinoApp.WriteLine("Closed curves are not supported.");
                doc.Objects.UnselectAll();
                doc.Views.Redraw();
                return Result.Nothing;
            }

            double docTol = CurveConvertUtils.GetDocAbsTol(doc);
            double connectTol = Math.Max(0.1 * docTol, 1e-6);
            double effectiveJoinTol = GetEffectiveJoinTol(doc);
            double effJoinCheckTol = Math.Max(effectiveJoinTol, RhinoMath.ZeroTolerance);

            Point3d pickB = refB.SelectionPoint();

            // Branch A: Two open ends of the same polycurve / polyline
            if (refA.ObjectId == refB.ObjectId)
            {
                return ExecuteSelfConnect(doc, refA, crvA, pickA, pickB, connectTol, effectiveJoinTol, effJoinCheckTol);
            }

            // Branch B: Two separate open curves
            return ExecuteTwoCurveConnect(doc, refA, refB, crvA, crvB, pickA, pickB, modT1A, connectTol, effectiveJoinTol, effJoinCheckTol);
        }

        private ObjRef PickFirstCurve(RhinoDoc doc)
        {
            using (var go = new GetObject())
            {
                go.SetCommandPrompt("Select first curve near end");
                go.GeometryFilter = ObjectType.Curve;
                go.GeometryAttributeFilter = GeometryAttributeFilter.WireCurve | GeometryAttributeFilter.OpenCurve;
                go.DisablePreSelect();
                go.SubObjectSelect = false;
                go.GroupSelect = false;

                while (true)
                {
                    go.ClearCommandOptions();
                    go.AcceptNumber(_join, true);

                    var optClosestPt = new OptionToggle(_closestPointFallback, "No", "Yes");
                    var optJoin = new OptionToggle(_join, "No", "Yes");
                    var optJoinTol = new OptionDouble(GetEffectiveJoinTol(doc));
                    var optDelete = new OptionToggle(_deleteInput, "No", "Yes");
                    var optDupAttr = new OptionToggle(_duplicateAttributes, "No", "Yes");
                    var optEcho = new OptionToggle(_echo, "No", "Yes");
                    var optDebug = new OptionToggle(_debug, "No", "Yes");

                    int idxClosestPt = go.AddOptionToggle("ClosestPointFallback", ref optClosestPt);
                    int idxJoin = go.AddOptionToggle("Join", ref optJoin);
                    int idxJoinTol = _join ? go.AddOptionDouble("JoinTol", ref optJoinTol) : -1;
                    int idxDelete = go.AddOptionToggle("DeleteInput", ref optDelete);
                    int idxDupAttr = !_deleteInput ? go.AddOptionToggle("DuplicateAttributes", ref optDupAttr) : -1;
                    int idxEcho = go.AddOptionToggle("Echo", ref optEcho);
                    int idxDebug = go.AddOptionToggle("Debug", ref optDebug);

                    GetResult res = go.Get();

                    if (res == GetResult.Object)
                        return go.Object(0);

                    if (res == GetResult.Number)
                    {
                        ApplyJoinTolValue(doc, go.Number());
                        SaveSettings();
                        continue;
                    }

                    if (res == GetResult.Option)
                    {
                        HandleCommandOption(
                            doc, go.Option().Index,
                            idxJoin, optJoin,
                            idxJoinTol, optJoinTol,
                            idxClosestPt, optClosestPt,
                            idxDelete, optDelete,
                            idxDupAttr, optDupAttr,
                            idxEcho, optEcho,
                            idxDebug, optDebug);
                        continue;
                    }

                    return null;
                }
            }
        }

        private ObjRef PickSecondCurve(
            RhinoDoc doc,
            ObjRef refA,
            Curve crvA,
            Point3d pickA,
            bool modT1A,
            bool canSelfConnect)
        {
            int segIdxA = canSelfConnect
                ? CurveConnectLogic.GetCompoundSegmentIndexNearPick(crvA, pickA)
                : -1;

            using (var go = new GetObject())
            {
                go.SetCommandPrompt(canSelfConnect
                    ? "Select second curve near end (or opposite end of same polycurve)"
                    : "Select second curve near end");
                go.GeometryFilter = ObjectType.Curve;
                go.GeometryAttributeFilter = GeometryAttributeFilter.WireCurve | GeometryAttributeFilter.OpenCurve;
                go.DisablePreSelect();
                go.AlreadySelectedObjectSelect = canSelfConnect;
                go.DeselectAllBeforePostSelect = false;
                go.EnableClearObjectsOnEntry(false);
                go.EnableUnselectObjectsOnExit(false);
                go.SubObjectSelect = false;
                go.GroupSelect = false;

                go.SetCustomGeometryFilter((RhinoObject rhObj, GeometryBase geom, ComponentIndex compIdx) =>
                {
                    if (rhObj == null) return false;
                    if (rhObj.Id == refA.ObjectId) return canSelfConnect;
                    return true;
                });

                while (true)
                {
                    go.ClearCommandOptions();
                    go.AcceptNumber(_join, true);

                    var optClosestPt = new OptionToggle(_closestPointFallback, "No", "Yes");
                    var optJoin = new OptionToggle(_join, "No", "Yes");
                    var optJoinTol = new OptionDouble(GetEffectiveJoinTol(doc));
                    var optDelete = new OptionToggle(_deleteInput, "No", "Yes");
                    var optDupAttr = new OptionToggle(_duplicateAttributes, "No", "Yes");
                    var optEcho = new OptionToggle(_echo, "No", "Yes");
                    var optDebug = new OptionToggle(_debug, "No", "Yes");

                    int idxClosestPt = go.AddOptionToggle("ClosestPointFallback", ref optClosestPt);
                    int idxJoin = go.AddOptionToggle("Join", ref optJoin);
                    int idxJoinTol = _join ? go.AddOptionDouble("JoinTol", ref optJoinTol) : -1;
                    int idxDelete = go.AddOptionToggle("DeleteInput", ref optDelete);
                    int idxDupAttr = !_deleteInput ? go.AddOptionToggle("DuplicateAttributes", ref optDupAttr) : -1;
                    int idxEcho = go.AddOptionToggle("Echo", ref optEcho);
                    int idxDebug = go.AddOptionToggle("Debug", ref optDebug);

                    GetResult res = go.Get();

                    if (res == GetResult.Object)
                    {
                        ObjRef picked = go.Object(0);
                        if (picked != null && picked.ObjectId == refA.ObjectId)
                        {
                            Point3d pickB = picked.SelectionPoint();
                            bool modT1B = CurveConnectLogic.IsEndCloserToPick(crvA, pickB);
                            int segIdxB = CurveConnectLogic.GetCompoundSegmentIndexNearPick(crvA, pickB);

                            if (modT1B == modT1A && segIdxA >= 0 && segIdxB == segIdxA)
                            {
                                RhinoApp.WriteLine("Same end of polycurve was picked. Select near the opposite end or select a second curve.");
                                go.ClearObjects();
                                continue;
                            }
                        }
                        return picked;
                    }

                    if (res == GetResult.Number)
                    {
                        ApplyJoinTolValue(doc, go.Number());
                        SaveSettings();
                        continue;
                    }

                    if (res == GetResult.Option)
                    {
                        HandleCommandOption(
                            doc, go.Option().Index,
                            idxJoin, optJoin,
                            idxJoinTol, optJoinTol,
                            idxClosestPt, optClosestPt,
                            idxDelete, optDelete,
                            idxDupAttr, optDupAttr,
                            idxEcho, optEcho,
                            idxDebug, optDebug);
                        continue;
                    }

                    return null;
                }
            }
        }

        private void HandleCommandOption(
            RhinoDoc doc,
            int optIndex,
            int idxJoin, OptionToggle optJoin,
            int idxJoinTol, OptionDouble optJoinTol,
            int idxClosestPt, OptionToggle optClosestPt,
            int idxDelete, OptionToggle optDelete,
            int idxDupAttr, OptionToggle optDupAttr,
            int idxEcho, OptionToggle optEcho,
            int idxDebug, OptionToggle optDebug)
        {
            if (optIndex == idxJoin)
            {
                _join = optJoin.CurrentValue;
            }
            else if (idxJoinTol != -1 && optIndex == idxJoinTol)
            {
                ApplyJoinTolValue(doc, optJoinTol.CurrentValue);
            }
            else if (optIndex == idxClosestPt)
            {
                _closestPointFallback = optClosestPt.CurrentValue;
            }
            else if (optIndex == idxDelete)
            {
                _deleteInput = optDelete.CurrentValue;
            }
            else if (idxDupAttr != -1 && optIndex == idxDupAttr)
            {
                _duplicateAttributes = optDupAttr.CurrentValue;
            }
            else if (optIndex == idxEcho)
            {
                _echo = optEcho.CurrentValue;
            }
            else if (optIndex == idxDebug)
            {
                _debug = optDebug.CurrentValue;
            }

            SaveSettings();
        }

        private void ApplyJoinTolValue(RhinoDoc doc, double enteredValue)
        {
            if (enteredValue < 0.0)
            {
                // Revert to dynamic default = 2.0 * current ModelAbsoluteTolerance
                _joinTol = -1.0;
                CurveConvertUtils.CaptureDocumentUnits(doc, out _lastUnitSystem, out _lastMetersPerUnit);
                return;
            }

            _joinTol = enteredValue;
            CurveConvertUtils.CaptureDocumentUnits(doc, out _lastUnitSystem, out _lastMetersPerUnit);
        }

        private Result ExecuteSelfConnect(
            RhinoDoc doc,
            ObjRef refPoly,
            Curve crvPoly,
            Point3d pick1,
            Point3d pick2,
            double connectTol,
            double displayJoinTol,
            double effJoinCheckTol)
        {
            bool connected = CurveConnectLogic.TryConnectOwnEndsWithFallback(
                crvPoly,
                tolerance: connectTol,
                maxExcursionLimit: double.MaxValue,
                pickPt1: pick1.IsValid ? (Point3d?)pick1 : null,
                pickPt2: pick2.IsValid ? (Point3d?)pick2 : null,
                closeIfWithinJoinTol: _join,
                joinTol: effJoinCheckTol,
                allowClosestPointFallback: _closestPointFallback,
                out Curve outCurve,
                out double initDist,
                out double residualGap,
                out bool wasClosed,
                out string logMsg,
                debug: _debug);

            if (!connected || outCurve == null)
            {
                outCurve?.Dispose();
                doc.Objects.UnselectAll();
                doc.Views.Redraw();

                if (_echo)
                {
                    string reason = string.IsNullOrEmpty(logMsg)
                        ? "Polycurve ends could not be connected."
                        : logMsg;
                    RhinoApp.WriteLine($"{reason} Curve was not modified.");
                }
                return Result.Nothing;
            }

            bool prevRedraw = doc.Views.RedrawEnabled;
            int prec = doc.ModelDistanceDisplayPrecision;

            try
            {
                if (!_debug)
                    doc.Views.RedrawEnabled = false;

                doc.Objects.UnselectAll();

                bool committed = CommitSingleCurve(doc, refPoly, outCurve);

                if (_echo)
                {
                    if (!string.IsNullOrEmpty(logMsg))
                        RhinoApp.WriteLine(logMsg);

                    string sInit = FormatUtils.FormatForReport(initDist, prec);
                    string sFinal = FormatUtils.FormatForReport(residualGap, prec);

                    if (wasClosed && _join)
                    {
                        RhinoApp.WriteLine($"Connected and closed polycurve. Distance between ends: {sInit} -> {sFinal}");
                    }
                    else
                    {
                        RhinoApp.WriteLine($"Distance between ends: {sInit} -> {sFinal}");
                        if (_join && !wasClosed)
                        {
                            if (residualGap > effJoinCheckTol)
                            {
                                RhinoApp.WriteLine(
                                    $"Polycurve was not closed because the remaining gap ({sFinal}) exceeds JoinTol ({FormatUtils.FormatForReport(displayJoinTol, prec)}).");
                            }
                            else
                            {
                                RhinoApp.WriteLine("Connected polycurve could not be closed.");
                            }
                        }
                    }
                }

                return committed ? Result.Success : Result.Failure;
            }
            finally
            {
                outCurve.Dispose();
                doc.Views.RedrawEnabled = prevRedraw;
                doc.Views.Redraw();
            }
        }

        private Result ExecuteTwoCurveConnect(
            RhinoDoc doc,
            ObjRef refA,
            ObjRef refB,
            Curve crvA,
            Curve crvB,
            Point3d pickA,
            Point3d pickB,
            bool modT1A,
            double connectTol,
            double displayJoinTol,
            double effJoinCheckTol)
        {
            bool modT1B = CurveConnectLogic.IsEndCloserToPick(crvB, pickB);

            Point3d workEndA = modT1A ? crvA.PointAtEnd : crvA.PointAtStart;
            Point3d workEndB = modT1B ? crvB.PointAtEnd : crvB.PointAtStart;
            double initDist = workEndA.DistanceTo(workEndB);

            // Handle ends that already meet within connect tolerance
            if (initDist <= connectTol)
            {
                if (_join && initDist <= effJoinCheckTol)
                {
                    return CommitJoinedExistingCurves(doc, refA, refB, crvA, crvB, effJoinCheckTol);
                }

                doc.Objects.UnselectAll();
                doc.Views.Redraw();
                if (_echo)
                    RhinoApp.WriteLine("Distance between ends is already 0. Neither curve was modified.");
                return Result.Nothing;
            }

            bool connected = CurveConnectLogic.TryConnectCurveEndsWithFallback(
                crvA, modT1A, crvB, modT1B,
                tolerance: connectTol,
                maxExcursionLimit: double.MaxValue,
                pickPtA: pickA.IsValid ? (Point3d?)pickA : null,
                pickPtB: pickB.IsValid ? (Point3d?)pickB : null,
                allowClosestPointFallback: _closestPointFallback,
                out Curve outA,
                out Curve outB,
                out double residualGap,
                out string logMsg,
                debug: _debug);

            if (!connected || outA == null || outB == null)
            {
                outA?.Dispose();
                outB?.Dispose();
                doc.Objects.UnselectAll();
                doc.Views.Redraw();

                if (_echo)
                {
                    string reason = string.IsNullOrEmpty(logMsg)
                        ? "Curves could not be connected."
                        : logMsg;
                    RhinoApp.WriteLine($"{reason} Neither curve was modified.");
                }
                return Result.Nothing;
            }

            bool prevRedraw = doc.Views.RedrawEnabled;
            int prec = doc.ModelDistanceDisplayPrecision;

            try
            {
                if (!_debug)
                    doc.Views.RedrawEnabled = false;

                doc.Objects.UnselectAll();

                bool committedAsJoined = false;
                bool joinBlockedByGap = false;

                if (_join)
                {
                    if (residualGap <= effJoinCheckTol)
                    {
                        Curve[] joined = Curve.JoinCurves(new[] { outA, outB }, effJoinCheckTol, false);
                        if (joined != null && joined.Length == 1 && joined[0] != null && joined[0].IsValid)
                        {
                            committedAsJoined = CommitJoinedCurve(doc, refA, refB, joined[0]);
                            joined[0].Dispose();
                        }
                        else if (joined != null)
                        {
                            for (int i = 0; i < joined.Length; i++)
                                joined[i]?.Dispose();
                        }
                    }
                    else
                    {
                        joinBlockedByGap = true;
                    }
                }

                int modifiedCount = 0;
                if (!committedAsJoined)
                {
                    if (HasCurveChanged(crvA, outA))
                    {
                        if (CommitSingleCurve(doc, refA, outA))
                            modifiedCount++;
                    }
                    if (HasCurveChanged(crvB, outB))
                    {
                        if (CommitSingleCurve(doc, refB, outB))
                            modifiedCount++;
                    }
                }

                if (_echo)
                {
                    if (!string.IsNullOrEmpty(logMsg))
                        RhinoApp.WriteLine(logMsg);

                    string sInit = FormatUtils.FormatForReport(initDist, prec);
                    string sFinal = FormatUtils.FormatForReport(residualGap, prec);

                    if (committedAsJoined)
                    {
                        RhinoApp.WriteLine($"Connected and joined 2 curves. Distance between ends: {sInit} -> {sFinal}");
                    }
                    else
                    {
                        RhinoApp.WriteLine($"Distance between ends: {sInit} -> {sFinal}");
                        if (joinBlockedByGap)
                        {
                            RhinoApp.WriteLine(
                                $"Curves were not joined because the remaining gap ({sFinal}) exceeds JoinTol ({FormatUtils.FormatForReport(displayJoinTol, prec)}).");
                        }
                        else if (_join)
                        {
                            RhinoApp.WriteLine("Connected curves could not be joined.");
                        }
                    }
                }

                return (committedAsJoined || modifiedCount > 0) ? Result.Success : Result.Nothing;
            }
            finally
            {
                outA.Dispose();
                outB.Dispose();
                doc.Views.RedrawEnabled = prevRedraw;
                doc.Views.Redraw();
            }
        }

        private Result CommitJoinedExistingCurves(
            RhinoDoc doc, ObjRef refA, ObjRef refB, Curve crvA, Curve crvB, double joinTol)
        {
            Curve[] joined = Curve.JoinCurves(new[] { crvA, crvB }, joinTol, false);
            if (joined == null || joined.Length != 1 || joined[0] == null || !joined[0].IsValid)
            {
                if (joined != null)
                {
                    for (int i = 0; i < joined.Length; i++)
                        joined[i]?.Dispose();
                }

                doc.Objects.UnselectAll();
                doc.Views.Redraw();
                if (_echo)
                    RhinoApp.WriteLine("Distance between ends is already 0, but the curves could not be joined.");
                return Result.Nothing;
            }

            bool prevRedraw = doc.Views.RedrawEnabled;
            try
            {
                if (!_debug) doc.Views.RedrawEnabled = false;
                doc.Objects.UnselectAll();

                bool ok = CommitJoinedCurve(doc, refA, refB, joined[0]);
                if (_echo)
                {
                    RhinoApp.WriteLine(ok
                        ? "Ends already meet within tolerance. Joined 2 curves into 1."
                        : "Joined curve could not be committed.");
                }
                return ok ? Result.Success : Result.Failure;
            }
            finally
            {
                joined[0].Dispose();
                doc.Views.RedrawEnabled = prevRedraw;
                doc.Views.Redraw();
            }
        }

        private bool CommitJoinedCurve(RhinoDoc doc, ObjRef refA, ObjRef refB, Curve joinedCurve)
        {
            if (_deleteInput)
            {
                if (doc.Objects.Replace(refA.ObjectId, joinedCurve))
                {
                    doc.Objects.Delete(refB.ObjectId, true);
                    return true;
                }
                if (_echo) RhinoApp.WriteLine("Curve could not be replaced.");
                return false;
            }

            ObjectAttributes attrs = BuildOutputAttributes(doc, refA);
            Guid addedId = doc.Objects.AddCurve(joinedCurve, attrs);
            if (addedId != Guid.Empty)
            {
                return true;
            }

            if (_echo) RhinoApp.WriteLine("Joined curve could not be added.");
            return false;
        }

        private bool CommitSingleCurve(RhinoDoc doc, ObjRef objRef, Curve newCurve)
        {
            if (_deleteInput)
            {
                if (doc.Objects.Replace(objRef.ObjectId, newCurve))
                {
                    return true;
                }
                if (_echo) RhinoApp.WriteLine("Curve could not be replaced.");
                return false;
            }

            ObjectAttributes attrs = BuildOutputAttributes(doc, objRef);
            Guid addedId = doc.Objects.AddCurve(newCurve, attrs);
            if (addedId != Guid.Empty)
            {
                return true;
            }

            if (_echo) RhinoApp.WriteLine("Curve could not be added.");
            return false;
        }

        private ObjectAttributes BuildOutputAttributes(RhinoDoc doc, ObjRef sourceRef)
        {
            if (_duplicateAttributes && sourceRef.Object()?.Attributes != null)
                return sourceRef.Object().Attributes.Duplicate();

            ObjectAttributes attrs = doc.CreateDefaultAttributes();
            attrs.LayerIndex = doc.Layers.CurrentLayerIndex;
            return attrs;
        }

        private static bool HasCurveChanged(Curve origCrv, Curve newCrv)
        {
            if (origCrv == null || newCrv == null) return false;
            if (origCrv.PointAtStart.DistanceTo(newCrv.PointAtStart) > RhinoMath.ZeroTolerance) return true;
            if (origCrv.PointAtEnd.DistanceTo(newCrv.PointAtEnd) > RhinoMath.ZeroTolerance) return true;
            if (Math.Abs(origCrv.GetLength() - newCrv.GetLength()) > RhinoMath.ZeroTolerance) return true;
            return false;
        }

        private void SyncJoinTolUnits(RhinoDoc doc)
        {
            if (_joinTol < 0.0)
            {
                CurveConvertUtils.CaptureDocumentUnits(doc, out _lastUnitSystem, out _lastMetersPerUnit);
                return;
            }

            if (CurveConvertUtils.RescaleStickyDistance(doc, ref _lastUnitSystem, ref _lastMetersPerUnit, ref _joinTol))
                SaveSettings();
        }

        private void LoadSettings()
        {
            int savedUnits = this.Settings.GetInteger("ConnectCrv_LastUnitSystem", (int)_lastUnitSystem);
            _lastUnitSystem = (savedUnits >= byte.MinValue &&
                               savedUnits <= byte.MaxValue &&
                               Enum.IsDefined(typeof(UnitSystem), (byte)savedUnits))
                ? (UnitSystem)savedUnits
                : UnitSystem.Unset;
            _lastMetersPerUnit = this.Settings.GetDouble("ConnectCrv_LastMetersPerUnit", _lastMetersPerUnit);

            _join = this.Settings.GetBool("ConnectCrv_Join", _join);
            _joinTol = this.Settings.GetDouble("ConnectCrv_JoinTol", _joinTol);
            _closestPointFallback = this.Settings.GetBool("ConnectCrv_ClosestPointFallback", _closestPointFallback);
            _deleteInput = this.Settings.GetBool("ConnectCrv_DeleteInput", _deleteInput);
            _duplicateAttributes = this.Settings.GetBool("ConnectCrv_DuplicateAttributes", _duplicateAttributes);
            _echo = this.Settings.GetBool("ConnectCrv_Echo", _echo);
            _debug = this.Settings.GetBool("ConnectCrv_Debug", _debug);
        }

        private void SaveSettings()
        {
            this.Settings.SetInteger("ConnectCrv_LastUnitSystem", (int)_lastUnitSystem);
            this.Settings.SetDouble("ConnectCrv_LastMetersPerUnit", _lastMetersPerUnit);
            this.Settings.SetBool("ConnectCrv_Join", _join);
            this.Settings.SetDouble("ConnectCrv_JoinTol", _joinTol);
            this.Settings.SetBool("ConnectCrv_ClosestPointFallback", _closestPointFallback);
            this.Settings.SetBool("ConnectCrv_DeleteInput", _deleteInput);
            this.Settings.SetBool("ConnectCrv_DuplicateAttributes", _duplicateAttributes);
            this.Settings.SetBool("ConnectCrv_Echo", _echo);
            this.Settings.SetBool("ConnectCrv_Debug", _debug);
        }
    }
}
