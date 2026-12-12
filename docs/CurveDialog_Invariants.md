# CADacombs Curve Dialog & CLI Invariants

Attach this checklist whenever revising **`ccSimplifyCrv`** or **`ccSmoothPolycrvJoints`** (dialogs, conduits, commands, or solvers). Because Eto.Forms / WPF event ordering, modal lifecycle races, and interactive cancellation are not covered by headless geometry tests, preserve these rules across future edits.

---

## 1. Dialog Lifecycle & Event Ordering

* **30 ms UI-Paint Deferral (`_solveDelayTimer` / `SchedulePreview`):**
  * Route `Shown`, `OnOptionChanged`, `OnTypingTimerElapsed`, `OnResetDefaultsClicked`, `_btnSolve.Click`, and mid-solve restarts through `SchedulePreview`.
  * Never invoke `UpdatePreview` synchronously inside `CheckedChanged`, `SelectedIndexChanged`, `ValueChanged`, `Shown`, or `_btnSolve.Click`. WPF paints checkbox ticks (e.g., `Match input`), enabled/disabled states, and closed dropdown popups at `DispatcherPriority.Render` *after* the input event returns; entering a synchronous solve + `RhinoApp.Wait()` pump directly inside an event handler leaves controls visually stuck and can revert state on cancel.
  * Keep `_btnOk.Click` / `OnOkClicked` synchronous when committing a pending solve, after stopping `_solveDelayTimer`.

* **First-Show-Only `Shown` Guard (`!_hasAppliedMeasuredSize`):**
  * On Windows/WPF, Eto.Forms re-fires `Window.Shown` when a minimized Rhino window (and its semi-modal dialog) is restored.
  * `SchedulePreview(true)` **must** stay inside `if (!_hasAppliedMeasuredSize)` so minimizing and restoring Rhino never restarts a cancelled solve.

* **Self-Cleaning Cancel-Close (`OnClosed`):**
  * Set `_isClosingOrClosed = true` and `_restartPreviewRequested = false` at the top of `OnClosed`.
  * Stop and dispose both `_typingTimer` and `_solveDelayTimer`.
  * Call `if (Result != true) DisposePreviousResults();` before `DisposePreviewCache()` in both dialogs so native preview curve cleanup is self-contained.

---

## 2. Mid-Solve `OK` / `Enter` & `Esc` / `Cancel` Safety

* **Disable `OK` and `DefaultButton` While Solving:**
  * At the start of `UpdatePreview`, set `_btnOk.Enabled = false` and `DefaultButton = null` (restoring `DefaultButton = _btnOk` in `finally` when `!_isClosingOrClosed`).
  * Guard `_btnOk.Click` / `OnOkClicked` with `if (_isUpdatingPreview || _isClosingOrClosed) return;`.
  * Without this, pressing `Enter` or clicking `OK` during a recalculation after a prior successful solve commits an empty or partial `ResultCurves` list.

* **Intercept `Esc` Without Closing the Dialog:**
  * Clear `AbortButton = null` during an active solve (restoring `AbortButton = _btnCancel` in `finally` when `!_isClosingOrClosed`) and handle `KeyDown` for `Keys.Escape` when `_isUpdatingPreview` is `true`. Pressing `Esc` once while solving cancels the solve; pressing `Esc` again once idle closes the dialog normally.
  * Both mid-solve `Keys.Escape` and `_btnCancelSolve.Click` must set `_cancelSolveRequested = true`, clear `_restartPreviewRequested = false`, and stop `_solveDelayTimer` so cancelling leaves committed control values intact without spawning a follow-up solve.

* **Immediate Progress Bar Paint & Cancellable Baseline / Post-Solve Scans:**
  * Mount `_solvingRow` (`[ ProgressBar ] [ Cancel ]`, scaled to `1000` ticks per curve/chain) and call `RhinoApp.Wait()` *before* `EnsureBaselineStats()` / `EnsureBaselineMetrics()` or solving begins so heavy selections never appear frozen.
  * Wrap baseline scans (`EnsureBaselineStats` / `EnsureBaselineMetrics`) and post-solve scans (`CurveStats.Analyze`, `JointStats.Analyze`, `EvaluateCurveSetMetrics`) in `CurveProgressScope.Push(null, ShouldAbort...)` with a ~45 ms throttled `RhinoApp.Wait()` pump, and preserve `CurveProgressScope.ThrowIfAborted()` inside their loops.

* **Post-Loop Abort Re-Check:**
  * Immediately after the `foreach` solve loop exits (which may pump `RhinoApp.Wait()` on the final curve/chain), re-check `_isClosingOrClosed`, `_restartPreviewRequested`, `_abortPreviewForTyping`, `_cancelSolveRequested`, and `escape.IsCanceled` before entering `if (success)`.
  * Skipping this check allows late typing, cancellation, or dialog close events on the final curve to commit stale cache entries, re-enable `OK` during typing debounce, or write into `_previewCache` after `OnClosed`.

* **No `T/O` (Timeout):**
  * `AutoPreviewTimeout` / `T/O` has been removed from both dialogs and option classes; rely on live intra-curve progress, clickable `Cancel`, `Esc`, `Solve` resume, and auto-restart on option changes. Do not reintroduce timeout controls or aborts.

---

## 3. Scripted CLI Cancellation, Atomicity & Scope

* **Mid-Curve `Esc` Cancellation (`-ccSimplifyCrv` & `-ccSmoothPolycrvJoints`):**
  * Wrap `SimplifyCrvLogic.ExecutePipeline` / `PolyCurveSmoothingSolver` calls in `CurveProgressScope.Push(null, ShouldAbortCli)` with a ~45 ms throttled `RhinoApp.Wait()` pump.
  * Stage modified curves in `pendingCommits` / `pendingGroups` and only commit to `RhinoDoc` after all curves/chains finish without cancellation (atomic commit: zero document changes on `Esc`).
  * On cancel, dispose all staged curves, print `<command> cancelled by user.` to Command History, and return `Result.Cancel`.

* **Dialog-Only Options Kept Out of CLI:**
  * Keep `PriorityBudgetPct` out of `-ccSimplifyCrv` CLI options (dialog-only control, still honored by CLI via sticky `SimplifyCrvOptions.PriorityBudgetPct`).

---

## 4. Shared Diagnostics, UI Parity & Deterministic Disposal

* **Preview & Utility Layout Parity:**
  * Both commands organize viewport settings into a unified `Preview` section (`Curves` + `Thk` + `[L][P][A][B][N]` swatches, `Continuity dots`, `Show max dev callout`, `Show control polygons`) and a separate `Utility` section (`Report` + `+ Clipboard`, `Print debug log`, `Reset defaults`), with matching `Preview  :` and `Utility  :` lines in `BuildDiagnosticReport()`.
  * `ccSimplifyCrv` uses a 5-tab layout (`Analytic` | `NURBS` on row 0; `Joints` | `Preview` | `Utility` on row 1).
  * `ccSmoothPolycrvJoints` uses 4 collapsible `Expander` sections under `More Settings` (`Continuity tolerances`, `NURBS`, `Preview`, `Utility`).

* **Continuity Dots & B-Spline Interior-Knot Floor:**
  * Both conduits use `CurvePreviewOverlayHelper.CollectContinuityDots` with independent `Joint` (`ContinuityPinMode`) and `Internal knots` (`ShowInternalKnotDots`) controls.
  * `CurvePreviewOverlayHelper.ProcessJoinPin`, `JointStats.ClassifyJoin`, and `SimplifyCrvLogic` (`ClassifyCappedJointLevel` / `SplitKnots`) all apply the parametric floor `min(3, Degree - mult)` (`GetInteriorKnotParametricFloor`) at non-degenerate interior knots so floating-point noise at large coordinates never under-reports smooth B-spline knot continuity.

* **Deterministic Disposal on Cancel (`SimplifyCurveLogic.cs` & `SmoothPolycurveJointsSolver.cs`):**
  * Any intermediate `Curve` or `PolyCurve` allocated across a call that can throw `OperationCanceledException` (`ProcessSpans`, `RunSmoothCandidate`, Mode 1 Stages 2-3, `TrySolvePairwiseJoint` / `MatchOneCurve` / `MatchBothCurves`, `TryRefilletArcTriplet`) must be owned by a `try/finally` block with `= null` on ownership transfer so mid-curve cancellation leaks zero native Rhino geometry.
