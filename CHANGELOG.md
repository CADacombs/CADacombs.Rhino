# Changelog

All notable changes to the `CADacombs.Rhino` plugin project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

Note: Legacy spb_ prefixes were standardized to cc_ during the C# suite refactor.

## [0.2.12] - 2026-12-11

### Added
- `ccConnectCrv`: Added a new curve-connection command (`ConnectCurveCommand`, `CurveConnectLogic`) to smoothly extend or trim curve ends to meet at their intersection. Supports two-curve connections, single-curve self-closing, pick-side trimming, optional `ClosestPointFallback` for 3D skew or non-intersecting curves, primitive type preservation (`LineCurve`, `ArcCurve`, `PolylineCurve`, `NurbsCurve`), arc sweep capping ($1.96\pi$), and strict shared-plane 3D planarity locking (`PlanarityLockUtils`).
- `ccSmoothPolycrvJoints`: Added an interactive Eto dialog (`SmoothPolycurveJointsDialog`) with a live viewport display conduit (`SmoothPolycurveJointsConduit`), `PersistentSettings` persistence, chained multi-curve group handling, per-curve-type controls (`Lines`, `Arcs`, `NURBS`), and expanded G1/G2/G3 smoothing routines.
- `ccMatchCrv`: Refactored the math backend into modular partial files (`CurveMatchMath.Primitives.cs`, `CurveMatchMath.Nurbs.cs`, `CurveMatchMath.Compound.cs`) and added dedicated analytical solvers for Line–Line, Arc–Line, Arc–Arc, and hybrid Primitive–NURBS matching (`Lines` / `Arcs` modes: `Lock`, `Keep as line` / `Keep as arc`, `Convert to NURBS`).
- `ccMatchCrv`: Added `NURBS` `Extend/Trim` mode (zero knot additions, preserving exact knot multiplicities), compound curve (`PolylineCurve` / `PolyCurve`) end-segment unwrap/re-wrap support, exact 3D G3 boundary matching, and strict 3D shared-plane planarity locking.
- `ccConvertCrvToBezier`: Added `PreserveEnds` (`Position`, `Tangency`, `Curvature`), `MatchInputDegree`, `ConvertToNonrational`, `PolycurveMode` (`Segments` / `Whole`), `DevTolPresets`, and an inverted `ObjectFilter` inclusion menu (`Lines`, `Arcs`, `OtherConical`, `Rational`, `Beziers`).
- `ccConvertCrvToBezier`: Added analytical G2 (degree $\ge 5$) and exact 3D G3 (degree $\ge 7$) Bezier fitters with tolerance-aware control-polygon fairness, fast Gauss-Newton/minimax cubic bulge fitting, exact uniform-weight de-rationalization, and exact degree elevation for existing Beziers.
- `ccConvertCrvToUniform`: Replaced single-pass knot regularization with a multi-method uniform B-spline solver competing exact Boehm knot-insertion subdivision, in-place knot regularization (rational and non-rational), OpenNURBS `Rebuild`, and constrained least-squares/Gauss-Newton refitting. Added `PreserveEnds`, `IncreaseSpansAsNeeded`, `MaxSpans`, `ConvertToNonrational`, `DevTolPresets`, and `ObjectFilter -> PolycurveSegs`.
- `ccConvertCrvToLine` & `ccConvertCrvToArc`: Added `PolycurveMode` (`Segments` / `Whole`), `DevTolPresets`, negative-number reset to defaults, `BrepEdge` handling, and automatic cross-document unit rescaling (`SyncForDocument` via `CurveConvertUtils`).
- `ccRemoveCrvKnots`: Added global piecewise-Bezier $C^1$ domain matching ($D(M) = D(R) \cdot \frac{L(M)}{L(R)}$, including rational end-weight ratios) to `KnotRemovalUtils.OptimizeKnots` alongside incremental split/normalize/rejoin for full-multiplicity knots.
- `ccSimplifyCrv`: Synced the upgraded Line, Arc, Bezier, Uniform, and joint-smoothing solvers into the simplification pipeline, added micro-segment/sliver absorption (`MicroSegmentAbsorber`), improved `LineCurve` segment acquisition, and added global minimum kink angle enforcement and `PolyCurve` segment-boundary preservation in `SpanConversionUtils`.

### Changed
- `ccConvertCrvToArc`: Replaced `MaxRadius` with `MinArcBulge` and standardized option naming to `DeleteInput`.
- `ccConvertCrvToLine`: Removed `Process2PtNurbs`, standardized option naming to `DeleteInput`, and added explicit `overrideTolByRatio` and `overrideProcessArcs` parameters to `ConvertToLineLogic.GetLineCurve`.
- `ccMatchCrv`: Restricted selection to open curves (`GeometryAttributeFilter.OpenCurve`), updated dialog labels and controls (`Lines`, `Arcs`, `NURBS`, `DeleteInput`, `Reject added inflections`, `Preserve knot continuity`), and switched average deviation reporting to evaluate the modified end segment on compound curves.
- **Reporting & Utilities:** Standardized numeric formatting across curve and surface commands (`ccGCon`, `ccRadiusMinima`, `ccRemoveCrvKnots`, `ccMatchCrv`, `ccConvertCrvTo*`, `ccConformSrf`, `ccDrape`) using `FormatUtils.FormatForReport` and `FormatUtils.FormatForInput`, and extracted shared tolerance/unit/PolyCurve helpers into `CurveConvertUtils`.

### Fixed
- `ccRemoveCrvKnots`: Replaced direct OpenNURBS `SetEndCondition(Curvature)` restoration in `KnotRemovalUtils`—which zeroed tangential acceleration ($C''(t) \cdot T = 0$) and caused large deviation spikes on multi-span curves—with exact minimum-shift G1/G2 boundary projection (`TryApplyMinimumShiftEndCondition`) and strict per-end continuity verification (`IsEndConditionSatisfied`), preventing silent `Curvature` $\rightarrow$ `Tangency` downgrades on `< 6` CV curves.
- `ccConnectCrv`: Fixed diverging curves with `ClosestPointFallback=Yes` falsely reporting success with unchanged curves when `ClosestPoints` clamped to untouched opposite ends.
- `ccConvertCrvToLine` & `ccSimplifyCrv`: Prevented static `ConvertToLineOptions.ProcessArcs` and `TolByRatio` values from leaking into `MicroSegmentAbsorber`, and added multi-segment co-circular arc detection (`IsPolyCurveSingleArc`) so split shallow arcs are not flattened into `LineCurve`s.
- `ccConvertCrvToBezier`: Fixed non-rational Degree-2 Beziers being skipped as conics when `OtherConical=No` and `Beziers=Yes`, and aligned Method 0 (`MakeNonRational`) and Method C (`Rebuild`) with the active `evalRef` and tolerance checks.
- `ccMatchCrv`: Guarded `MatchCurveDialog` typing timers and `AsyncInvoke` callbacks against post-close execution and null `ActiveDoc`, and wrapped CLI `RedrawEnabled` restoration and result curve disposal in `try/finally`.
- `ccSmoothPolycrvJoints` & `ccSimplifyCrv`: Hardened Eto/WPF dialog lifecycle handling (minimizing/restoring `Shown` re-entry, mid-solve `OK`/`Cancel` races, and deterministic native geometry disposal on cancel/abort).

## [0.2.11] - 2026-11-12

### Added
- `ccMatchCrv`: Introduced a comprehensive curve-matching tool with an interactive Eto dialog, real-time deviation reporting, and full CLI support.
- **Math Engine:** Added a 2D Shared-CV Optimization solver to `ccMatchCrv`. It calculates exact line-line intersections for tangent and curvature offset constraints, generating pristine, low-degree Bezier curves (Degrees 2, 3, and 4) for planar G1/G2 matches instead of defaulting to Degree 5.
- **Math Engine:** Added internal continuity preservation to `ccMatchCrv`. The engine scans internal knots before and after deformation, rejecting candidate curves if they degrade existing internal continuity (configurable up through G2 or G3).
- **Math Engine:** Added inflection point monitoring to `ccMatchCrv` to optionally prevent the introduction of new topological waves during deformation.
- **Math Engine:** Added a multi-candidate deviation shootout to `ccMatchCrv` that dynamically ranks structural solutions (Point Moves, Tangent Slides, SetEndCondition) by lowest degree first, followed by lowest average deviation.
- `ccCrvDiscontinuities`: Added a two-step interactive preview and finalize workflow utilizing a custom display conduit to visualize discontinuities with color-coded text dots before executing actions (`AddPts`, `AddDots`, `SplitCrv`).
- `ccCrvDiscontinuities`: Added dynamic console reporting that breaks down the specific sub-tier continuities of the discovered discontinuities (e.g., "Found 6 G3 discontinuities: 4 G0, 2 G2").
- `ccCrvDiscontinuities`: Added angular deviation readouts (in degrees) directly to the preview text dots when evaluating G1 (tangency) failures.
- `ccInflectionPts`: Added a new analysis command to automatically evaluate curves and process points of geometric inflection (where curvature changes sign). Includes options to mark these parameters with Point objects or physically split the curves at the inflections.
- `ccRadiusMinima`: Added a new analysis command to numerically calculate and mark the exact points of minimum radius (maximum curvature) along a curve's domain.
- `ccRadiusMinima`: Added granular numeric filtering to the CLI (`MinRadToReport` and `MaxRadToReport`) to easily isolate specific pinch points.
- `ccRadiusMinima`: Added flexible output marking options, allowing users to bake Point objects or size-adjustable Text Dots at all minima, the minimum per curve, or the global minimum across the entire selection.
- `ccSmoothPolycrvJoints`: Added a new CLI command dedicated to evaluating and healing internal PolyCurve joints to G1 or G2 continuity, featuring dynamic G2-to-G1 fallback routing.
- `ccSmoothPolycrvJoints`: Added strict mathematical bypassing logic (`SkipAngleTolDeg` and `SkipCurvTolPct`) to ignore joints that are already geometrically perfect, preventing unnecessary parameterization changes.
- `ccSmoothPolycrvJoints`: Added console reporting to display pre- and post-operation topology changes, including inflection point counts, minimum radius shifts, and maximum deviation.
- `ccSimplifyCrv`: Integrated PolyCurve joint smoothing directly into the UI dialog with a consolidated "Smooth joints" checkbox, nested G-mode dropdown, and tied "Min kink angle" value.
- `ccSimplifyCrv`: Added "Ground-Truth Verification" to the dialog; the `OK` button now dynamically disables itself if the solver pipeline fails to produce any mathematical deviations from the input geometry.
- `ccSimplifyCrv`: Implemented a strict fail-safe in the smoothing solver that permanently discards smoothing candidates if they violate the user's deviation tolerance, protecting the curve from useless knot injections.
- `ccSimplifyCrv`: Added strict object-type checking to `PolylineOutputLogic` to prevent smoothed, linear-looking NURBS segments from being accidentally merged into rigid Polylines.
- `ccEndBulgeCrv` & `ccEndBulgeSrf`: Split the legacy `ccEndBulge` command into two dedicated, type-safe commands. The new commands strictly filter selections to curves and surface edges respectively, preventing accidental geometric mis-clicks.
- `ccEndBulgeCrv` & `ccEndBulgeSrf`: Integrated `Rhino.PersistentSettings` across the options architecture. The dialogs now natively save and recall user preferences (Linked mode, Continuity limits, UI layouts) directly to the user's registry across Rhino reboots without relying on custom JSON files.

### Changed
- `ccCrvDiscontinuities`: Consolidated angular tolerance options into a single `VectAngleDiffTol` and renamed the magnitude option to `VectMagRelDiffPct` for improved CLI clarity.
- `ccCrvDiscontinuities`: Reconfigured the 'G' (Continuity order) option to a list format to resolve native Rhino numeric parsing conflicts, while safely preserving the ability to type the order directly at the main command prompt.
- `ccEndBulge`: The legacy unified command has been flagged with the `[CommandStyle(Style.Hidden)]` attribute. It remains fully functional as a background router to avoid breaking existing user macros or scripts, but is removed from standard autocomplete visibility.

### Fixed
- `ccSimplifyCrv`: Fixed a topological blind spot where closed NURBS curves with G0 seams were ignored by the Knot Splitter. The splitter now mathematically slices G0 seams at the mid-domain to expose the kink to the joint smoother.
- `ccSimplifyCrv`: Fixed a tolerance misalignment where legacy sub-routines (Line/Arc/Bezier conversions) were erroneously halving the user's deviation tolerance. All pipeline solvers now uniformly respect the explicit `Max crv dev` value.

## [0.2.10] - 2026-10-19

### Added
- `ccPullSrf`: Added a new companion command utilizing the new `ConformSrf` backend physics to pull NURBS surfaces to targets using closest-point relaxation and global least-squares solving.
- `ccProjectSrf` & `ccPullSrf`: Added full CLI (Command Line Interface) support. Options dynamically appear based on the selected `SolverType` (e.g., `Sampling` and `DomainPercent` for Relaxed solvers; `UseStiffness` for Matrix solvers) for macro-friendly, dialog-free execution.
- **Math Engine:** Added a *Stagnation Check* to the "Weighted / relaxed" solver that automatically short-circuits the iteration loop if surface accuracy fails to improve by a dynamically scaled document tolerance of $10^{-5}$, preventing wasted computation time.
- **Math Engine:** Added detailed `StopReason` feedback to the command-line output, explicitly reporting whether a solve "Converged", "Timed out", "Single-step solve complete", was "Geometrically constrained", or "made no improvement".

### Changed
- `ccProjectSrf`: Decoupled entirely from `ccDrape`. The command now routes through the dedicated `ConformSrf` physics engine rather than the iterative high-to-low gravity engine.
- `ccConformSrf`: Renamed the master backend command from `ccFitSrfToTarget` to `ccConformSrf` and hid it from the primary user interface. Users now access the unified matrix and spring-relaxation engine cleanly via the familiar `ccProjectSrf` and `ccPullSrf` wrapper commands.
- **Dialog UI:** Drastically narrowed the horizontal footprint of the unified dialog by folding the Tolerance and Timeout numeric inputs directly into the core `TableLayout` grid.
- **Dialog UI:** Renamed mapping directions to "Pull (Closest point)", "Project down (-Z)", and "Project up (+Z)" to explicitly align with established Rhino vocabulary.

### Fixed
- **Dialog UI:** Fixed a UX placebo by explicitly disabling the "Constrain to 1D displacement" checkbox when using the "Weighted / relaxed" solver, as Z-axis error vectors intrinsically result in purely vertical mathematical translations.

## [0.2.9] - 2026-10-08

### Added
- `ccProjectSrf`: Added a new companion command dedicated to true directional projection, defaulting to Greville point projection and bypassing surface flattening entirely.
- `ccDrape` & `ccProjectSrf`: Added full CLI (Command Line Interface) support. Options (`Tolerance`, `Direction`, `MissAction`, `OutputLayer`, etc.) are now dynamically available during geometry selection for macro-friendly, dialog-free execution.
- `ccDrape`: Added a robust, stateless Eto Dialog UI replacing the legacy Python command-line flow.
- `ccDrape`: Added an "Output layer" dropdown to route generated geometry to the `Input`, `Current`, or `TargetObject` layer.
- `ccDrape`: Added a "Delete input" option utilizing `RhinoDoc.Objects.Replace()` to perfectly preserve original object UUIDs, `ColorSource`, and `ObjectColor` attributes.
- `ccDrape`: Added a "Flatten starting surface" option. When disabled, the tool performs strict directional projection based on the surface's true 3D elevation, cleanly registering misses for geometry "above" the ray origin.
- `ccDrape`: Added a dynamic "Stop" button and `Esc` key listener to safely abort synchronous Greville and gravity math computations without crashing the UI.
- `ccDrape`: Added a "Default" button to instantly reset the Tolerance parameter to $10.0 \times$ Document Tolerance based on active document units.
- `ccDrape`: Added a "Fit method" dropdown in the UI, allowing users to explicitly route the math engine between distinct fitting routines.
- `ccDrape`: Added "Project Greville points" (formerly Direct Greville relaxation) as a distinct, user-selectable fitting method for continuous sloped geometries.
- `ccDrape`: Added caching to the preview surface generation; toggling options in the dialog now instantly loads pre-computed preview meshes.

### Changed
- `ccDrape`: Retitled the Eto dialog to "CADacombs Drape / ProjectSrf" and drastically compressed the horizontal footprint using `TableLayout` alignments.
- `ccDrape`: Moved "Shaded" and "Wireframe" preview checkboxes to a secondary row to tighten the UI, and renamed "Control polygon" to "CPolygon".
- `ccDrape`: Restructured the mathematical core to remove hidden overrides. `FitIterTranslIndivPts` is no longer automatically forced upon single-surface targets and is now explicitly controlled by the UI.

### Fixed
- `ccDrape`: Fixed a critical array index drift issue where missed surfaces were previously dropped from the processing batch, causing subsequent outputs to inherit incorrect layer and color attributes. Misses are now safely tracked as `null` maintaining 1:1 parity with the input selection.
- `ccDrape`: Fixed shading obfuscation in the preview conduit by moving mesh rendering to `PostDrawObjects` and explicitly injecting a 60% alpha material transparency.
- `ccDrape`: Fixed an execution bug where the math engine would crash if the raycast `ProjectPtsToObjs` array returned entirely null values. The Dialog now safely aborts the preview and alerts the user if the starting surface completely misses the target objects.
- `ccDrape`: Fixed a native RhinoCommon pipeline issue where pre-selected targets could not be deselected via Ctrl+Click.

## [0.2.8] - 2026-09-21

### Added
- `ccEndBulge`: The interactive dialog is now horizontally resizable, allowing users to stretch the sliders for finer visual control without compromising the default compact footprint.

### Changed
- `ccEndBulge`: Reorganized the "Display" UI layout to establish a clearer visual hierarchy. Universal analysis tools (Control polygon, Curvature graph) are grouped at the top, followed by the native document display row, and finally the conduit shading row.
- `ccEndBulge`: Renamed "Use native document preview" to "Use document object display" for clarity, and replaced the "Wireframe" radio option with "No shading".
- `ccEndBulge`: Upgrading the degree of a curve or surface now smoothly increments to the next highest available continuity tier, rather than dropping the selection state entirely.

### Fixed
- `ccEndBulge`: Resolved a critical `0xc0000409` stack buffer overrun crash caused by a memory leak when instantiating unmanaged C++ materials in the high-frequency display pipeline.
- `ccEndBulge`: Fixed corrupted Undo histories and "Could not replace surface" errors. The command now uses a completely quarantined temporary proxy object for live document previews, leaving the original geometry perfectly preserved for a clean Undo step.
- `ccEndBulge`: Fixed a bug where locking geometry or opening the dialog would silently flip the document's `Modified` flag to `true`, triggering false-positive "Save changes?" prompts upon cancelling.
- `ccEndBulge`: Fixed a visual glitch where curve/surface wireframes would temporarily disappear when toggling continuity constraints by ensuring a delayed redraw perfectly catches lazy-evaluated geometry.

## [0.2.7] - 2026-09-20

### Added
- `ccEndBulge`: Added "Upgrade Degree" buttons dynamically to the dialog UI. Curves and surfaces can now have their degree increased interactively to mathematically unlock higher continuity constraints (G2/G3).
- `ccEndBulge`: Added automatic continuity tier upgrading; when a user upgrades a geometry's degree, the dialog automatically snaps the continuity constraints to the newly available safe maximum.
- `ccEndBulge`: Added a `#if DEBUG` compilation flag wrapper around internal terminal outputs, keeping the release build fast and silent.

### Changed
- `ccEndBulge`: Replaced the legacy pure Bezier approximation math with an exact 4D quotient rule and geometric reparameterization solver. The command can now safely maintain perfect G3 continuity across complex internal multi-knot and single-span NURBS structures.
- `ccEndBulge`: G3 continuity manipulation is now universally unlocked for any curve or surface edge of Degree 3 or higher, regardless of internal knot multiplicity.

### Fixed
- `ccEndBulge`: Fixed an issue where the live preview logic (hiding/locking) was leaking into Rhino's global Undo stack. The command now uses strict `UndoRecordingEnabled = false` wrappers to guarantee that only the final user-approved bake creates an Undo record.
- `ccEndBulge`: Fixed a mathematical omission in the chain rule derivation where applying a G2 slide to a G3-constrained curve would skew the torsion vector and break G3 continuity on non-uniform parameterizations.

## [0.2.6] - 2026-09-12

### Added
- `ccRemoveCrvKnots`: Implemented smart knot removal using domain normalization ($D(A) = D(R) \cdot \frac{L(A)}{L(R)}$) across fully multiple joints to equalize derivative speeds, paired with a multi-strategy brute-force removal solver.
- `ccConvertCrvToBezier`: Added single-span Bezier conversion using adaptive cubic bulge-fitting for degree 3 targets and rebuild fallbacks for arbitrary target degrees.
- `ccGCon`, `ccCrvContinuities`, `ccCrvDiscontinuities`: Added unified geometric continuity analysis tools with $G^\infty$ detection for Degree 2 curves.
- `ccConvertCrvToArc`, `ccConvertCrvToLine`, `ccConvertCrvToUniform`, `ccSimplifyCrv`: Added curve conversion, uniformization, and greedy span simplification tools.
- `ccSelUniformNurbsCrv`: Added a dedicated selection tool to isolate mathematically uniform NURBS curves in the document.
- `ccSimplifyCrv`: Added a dedicated UI dialog with real-time preview updating, maximum deviation reporting, and granular threshold settings (Max crv dev, Max angle dev, Min seg len, Min arc bulge).
- **UI / Toolbars:** Refactored `CADacombs.rui` into separate `CADacombs Curves` and `CADacombs Surfaces` toolbars arranged in Creation $\rightarrow$ Modification $\rightarrow$ Analysis order, with button labels abbreviated to 8 characters or fewer.

### Changed
- `ccAboutCADacombs`: Renamed the administrative command from `ccCADacombsAbout` to `ccAboutCADacombs` for better command-line ergonomics and autocomplete behavior.
- `ccSimplifyCrv`: Disabled the `AdjustG1` option in the dialog UI while custom tangency smoothing logic is being developed to replace Rhino's native `Simplify` algorithm.
- `ccSimplifyCrv`: Changed the algorithm to only evaluate the "Min seg len" and "Min arc bulge" thresholds *after* spans have been greedily expanded and assembled, preventing valid long arcs from being rejected because their atomic components were too flat. 

### Fixed
- `ccSimplifyCrv`: Fixed a severe bug where `Curve.Split()` would artificially merge closed curves across their start/end seam. The pipeline now uses strict `Curve.Trim()` intervals to ensure absolute parametric stability and seam preservation on closed curves.
- `ccSimplifyCrv`: Fixed an `IndexOutOfRangeException` that triggered when the greedy evaluator attempted to fall back after perfectly reaching the absolute end of an input curve.
- `ccSimplifyCrv`: Added closed-curve seam healing; the evaluator will now wrap around and join perfectly matched segments across the closed seam instead of leaving an artificial split.
- `ccConvertCrvToLine`, `ccConvertCrvToArc`: Fixed premature internal length and bulge checks that were overriding the unified thresholds established by `ccSimplifyCrv`.

## [0.2.5-alpha] - 2026-09-01

### Added
- `ccDrape`: Migrated the legacy Python script into the native C# CADacombs plugin architecture. It features a High-to-Low iterative NURBS fitting algorithm, dynamic Z-axis raycasting over Breps and Meshes, and complex neighbor-extrapolation logic to gracefully resolve raycast misses.
- UI/UX: Added a custom, dark-mode compatible SVG toolbar icon for `ccDrape` depicting the mechanical projection of a surface over a stepped target.## [0.2.4] - 2026-08-30

### Added
- `ccMatchSrf`: Migrated the legacy Python script into the native C# CADacombs plugin architecture.
- `ccEdgeSrf`: Migrated the legacy Python script into C#. It now supports 2, 3, and 4-curve surface generation with mathematically precise NURBS extraction (SumSurfaces and Blends) before applying Coons patch logic.
- **Core Math:** Added `NurbsMatchMath` to handle explicit NURBS geometry manipulation (knot transfer, degree matching, algebraic vector scaling) for true Class A G0, G1, and G2 surface matching without control point refitting.
- **Core Math:** Expanded topological solvers within `NurbsMatchMath` to include automatic curve intersection trimming, closed-loop detection, and a `CornerAdjustment` struct for precise G1/G2 corner averaging.

### Removed
- `ccMatchSrf`: Removed the `UseUnderlyingIsoCrvs` option from the command line prompt to streamline the interface. The tool now automatically and safely extracts underlying `IsoCurves` rather than visual `BrepEdges` to prevent surface generation failures with complex PolyCurves.

## [0.2.3] - 2026-08-20

### Added
- **About Dialog:** Added `Ctrl+C` keyboard shortcut support to quickly copy version, license, and support information to the clipboard.

### Changed
- **Class-A Defaults:** The default continuity constraint for both the picked and opposite ends has been upgraded from G2 to G3 to better support high-end surfacing workflows out of the box.
- **Safer UX:** The default `Linked Ends` state is now set to `Independent` to provide a more predictable and Rhino-idiomatic baseline when selecting asymmetrical geometry.
- **About Dialog:** Redesigned the layout for a more compact UI and added dedicated, clickable links for bug reports and direct forum PMs.

### Fixed
- **UI Sliders:** Resolved an issue where the G2 and G3 jog sliders could become permanently stuck if manipulated via keyboard arrow keys or if the mouse button was released outside the bounds of the dialog.

## [0.2.2] - 2026-08-18

### Added
- `ccEndBulge`: Added a "Reset All Scale and Slide Values" button to the dialog.
- `ccEndBulge`: Added mouse scroll wheel support to text boxes for quick, tactile increment/decrement value adjustments.
- `ccEndBulge`: Added informative hover tooltips to the Scale and Slide controls to clarify their geometric impact.
- `ccAboutCADacombs`: Added a new administrative command to display plugin version and developer information, including a quick link to the Package Manager.

### Changed
- `ccEndBulge`: Restructured the dialog layout to establish a strict top-down hierarchy, moving the "Adjust edges" mode toggle to the absolute top, and adding subtle horizontal dividers to separate rules, manipulation, and display settings.
- `ccEndBulge`: Redesigned "Linked" mode to enforce strict symmetry and support true bi-directional syncing; users can now drive adjustments using controls from either the Picked or Opposite side (mimicking the native `_BlendSrf` dialog).
- `ccEndBulge`: Adjusted the mathematical backend to strictly lock control point translation to the active continuity tier, accurately mimicking Rhino's native `_EndBulge` behavior (e.g., editing G1 tangency strictly isolates p1 and leaves p2 locked).
- `ccEndBulge`: The dialog now dynamically disables, visually grays out (including text labels), and resets Scale and Slide controls if the chosen continuity tier does not mathematically permit their translation.
- `ccEndBulge`: Overhauled the command-line (CLI) interface to parallel the new UI logic. Options have been renamed and reordered for consistency (e.g., `MaintainPicked` is now `PickedEnd`/`PickedEdge`), the opposite continuity prompt is dynamically hidden in "Linked" mode, and real-time bi-directional syncing is now strictly enforced during the interactive command loop.

### Fixed
- `ccEndBulge`: The dialog now properly remembers its screen location and numeric settings between command executions.
- `ccEndBulge`: Fixed an event execution bug that occasionally required users to double-click continuity radio buttons to apply a downgrade.
- `ccEndBulge`: Fixed an issue where "Linked" mode would incorrectly prevent users from downgrading continuity by forcing a snap-back to the unclicked side's higher value.
- `ccEndBulge`: Fixed an issue where the tool would fail to automatically switch to "Independent" mode if an invalid constraint limit forced an internal continuity downgrade.
- `ccEndBulge`: Fixed a visual bug in "Independent" mode where sliders would fail to refresh and disable themselves if a control point shortage triggered an automatic continuity downgrade.

## [0.2.1] - 2026-08-16

### Fixed
- Package Manager: Resolved a display bug where the version string was bloated by .NET 8 auto-injecting Git commit hashes.

## [0.2.0] - 2026-08-16

### Added
- Complete architecture migration from IronPython scripts to C# (`.cs`) with dynamic C# script (`.csx`) hot-loading support.
- Live-reloading test pipeline enabling fast iteration without recompiling binaries or restarting Rhino.
- Multi-file C# structure separating Core logic (`EndBulgeMath`, `EndBulgeOptions`, `EndBulgeConduit`, `EndBulgeDialog`) from Command logic (`EndBulgeCurveLogic`, `EndBulgeSurfaceLogic`, etc.).
- Integrated `Eto.Forms` and `Eto.Drawing` support across C# assemblies.

---

## Legacy History (Python Prototype)

### [0.1.0] - 2026-07-24
- **Plugin Preparation:** Refactored `ccEndBulge_Crv.py`, `ccEndBulge_Srf.py`, and `ccEndBulge.py` to be plugin-friendly.
- **Kernel Extraction:** Created `ccEndBulge_Kernel.py` by extracting shared calculation logic from curve and surface handlers (2026-07-12 – 2026-07-20).
- **Surface Support:** Created `ccEndBulge_Srf.py` to bring dynamic dialog control to natural surface edge isocurves (2026-07-12 – 2026-07-18).
- **Master Command:** Created `ccEndBulge.py` as the main command router (2026-07-20).

### Pre-Release Iterations (2026)
- **2026-07-09 – 2026-07-18:** Added dynamic dialog interface, viewport graphic preview, and refactored core curve logic.
- **2026-04-20 – 2026-04-25:** Initial development of optional dialog interface and live previews for curve manipulation.

### Initial Creation (2021)
- **2021-03-03 – 2021-03-07:** Created original `ccEndBulge_Crv.py` script and core $p_1 / p_2$ mathematical algorithms.