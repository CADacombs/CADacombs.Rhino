# CADacombs for Rhino

A growing collection of NURBS curve and surface modeling and analysis tools for Rhinoceros 3D.

---

## Included Commands

### Curve Commands

#### ccConnectCrv
Smoothly extends or trims curve ends to meet at their intersection.

**Key Features:**
* **Two-Curve & Self-Connect Modes:** Connects two separate open curves or closes a single open curve (`PolyCurve`, `PolylineCurve`, or single-segment curve) onto itself.
* **Pick-Side Trimming:** Uses pick locations to determine which side of an intersection to retain.
* **Closest-Point Fallback:** Optional `ClosestPointFallback` brings 3D skew or non-intersecting curves to their closest approach while rejecting parallel or diverging cases.
* **Primitive & Planarity Preservation:** Preserves `LineCurve`, `ArcCurve` (with a $1.96\pi$ sweep cap), `PolylineCurve`, and `NurbsCurve` types, and enforces strict shared-plane 3D planarity when inputs are coplanar.

#### ccConvertCrvToArc
Converts curves, `BrepEdge`s, or individual `PolyCurve` segments into exact circular `ArcCurve`s within tolerance.

**Key Features:**
* **Flexible Tolerance Controls:** Supports explicit `DevTol` (with `DevTolPresets` and negative-number reset to defaults), length-to-deviation `TolByRatio`, end-tangent angle `TanTol`, `MinArcLength`, and `MinArcBulge`.
* **PolyCurve & Unit Awareness:** Toggle `PolycurveMode` (`Segments` vs. `Whole`), control `DeleteInput`, and automatically rescale sticky distance tolerances across documents with different unit systems.

#### ccConvertCrvToBezier
Converts multi-span NURBS curves, `BrepEdge`s, or `PolyCurve` segments into single-span Bezier curves.

**Key Features:**
* **Multi-Method Degree Solver:** Competes same-degree knot removal, exact uniform-weight de-rationalization, Gauss-Newton/minimax cubic bulge fitting (Degree 3), analytical G2 (Degree $\ge 5$) and 3D G3 (Degree $\ge 7$) Bezier fitters with tolerance-aware control-polygon fairness, and native rebuild fallbacks.
* **End Continuity & Degree Control:** Choose `PreserveEnds` (`Position`, `Tangency`, `Curvature`), specify ascending `TargetDegrees` or enable `MatchInputDegree`, and toggle `ConvertToNonrational`.
* **Object Filtering & PolyCurve Support:** Configure `ObjectFilter` inclusions (`Lines`, `Arcs`, `OtherConical`, `Rational`, `Beziers`), `PolycurveMode` (`Segments` vs. `Whole`), `DevTolPresets`, and automatic cross-document unit rescaling.

#### ccConvertCrvToLine
Converts near-linear curves, `BrepEdge`s, or `PolyCurve` segments into exact `LineCurve`s within tolerance.

**Key Features:**
* **Tolerance & Arc Safeguards:** Supports explicit `DevTol` (with `DevTolPresets`), `TolByRatio`, `MinLineLength`, and a `ProcessArcs` toggle that protects both single `ArcCurve`s and co-circular multi-segment `PolyCurve` arcs.
* **PolyCurve & Unit Awareness:** Toggle `PolycurveMode` (`Segments` vs. `Whole`), control `DeleteInput`, and automatically rescale sticky distance tolerances across documents with different unit systems.

#### ccConvertCrvToUniform
Converts non-uniform or rational NURBS curves, `BrepEdge`s, and `PolyCurve` segments into mathematically uniform NURBS curves while strictly respecting geometric deviation and end-continuity tolerances.

**Key Features:**
* **Multi-Method Uniform Solver:** Competes exact Boehm knot-insertion subdivision, in-place knot regularization (rational and non-rational), OpenNURBS `Rebuild`, and constrained least-squares/Gauss-Newton B-spline refitting.
* **Adaptive Span & Continuity Control:** Choose `PreserveEnds` (`Position`, `Tangency`, `Curvature`), optionally enable `IncreaseSpansAsNeeded` (with `MaxSpans` cap), toggle `ConvertToNonrational`, and filter input types via `ObjectFilter` (`Lines`, `Arcs`, `PolycurveSegs`).

#### ccEndBulgeCrv
An interactive, type-safe alternative to Rhino's native `_EndBulge` command, featuring dialog controls instead of graphics window grip translation for open or non-periodic curves.

**Key Differences from Native `_EndBulge`**
* **Command Line & Dialog Interfaces:**
  * **CLI:** Allows quick changes using predetermined settings directly in the command line.
  * **Dialog:** Allows real-time modifications with live previews and built-in curvature graph analysis.
* **Numeric Value Control:**
  * Adjusts the tangent vector ($p_1 - p_0$) scale relative to its starting position.
  * Adjusts the $G_2$ ($p_2$) tangential sliding scale relative to $p_2$'s starting position (where geometry allows).
  * Adjusts the $G_3$ ($p_3$) tangential sliding scale relative to $p_3$'s starting position (where geometry allows).
* **Dual-End Modification:**
  * Modify the picked end/edge and the opposite end/edge **independently (default)** or **simultaneously (Linked)**.
* **Continuity Control:**
  * Continuities to maintain for both ends are explicitly defined (up to **G3**) and selectable by the user. 
  * Strict mathematical locking ensures control points are only shifted when permitted by the active continuity tier.
  * **Dynamic Degree Upgrades:** Includes one-click buttons to instantly upgrade curve/surface degree to unlock higher mathematical continuity tiers interactively.
* **Universal NURBS Math:**
  * Utilizes exact 4D geometric reparameterization and quotient rules to maintain perfect G2 and G3 continuity on any knot structure or rational geometry, bypassing legacy Bezier limitations.
* **Geometry Modification:**
  * **Curves:** Directly translates the control points at the extreme ends of the open curve.
  * **Surfaces:** The entire natural edge side of the surface is always modified symmetrically (isocurve at domain extreme).

**Key Similarities**
* Core function restricts and modifies $p_1$ and $p_2$ locations predictably.
* Viewport analysis modes (e.g., Zebra, Draft Angle, Shaded Views) remain active and dynamically update during slider adjustments.

#### ccMatchCrv
`ccMatchCrv` is a curve-matching engine for open curves that aligns curve ends across analytical primitives, NURBS curves, and compound curves while minimizing geometric deviation.

**Key Features:**
* **Per-Type Geometry Controls:** Independently configure `Lines` (`Lock`, `Keep as line`, `Convert to NURBS`), `Arcs` (`Lock`, `Keep as arc`, `Convert to NURBS`), and `NURBS` (`Lock`, `Extend/Trim`, `Deform`).
* **Analytical Primitive & Extend/Trim Solvers:** Computes closed-form Line–Line, Arc–Line, Arc–Arc, and hybrid Primitive–NURBS matches, and supports zero-knot-addition `Extend/Trim` NURBS matching that preserves exact knot multiplicities.
* **Compound Curve & 3D Planarity Support:** Unwraps and re-wraps end segments of open `PolylineCurve`s and `PolyCurve`s without breaking internal joints, supports exact 3D G3 boundary matching, and locks strict shared-plane planarity on coplanar 3D inputs.
* **Knot Continuity & Inflection Guards:** Optionally preserves internal multi-knot continuity up through G2 or G3, rejects added inflection points, and ranks candidates (`First`, `Average`, `MinimizeDev`) by lowest average deviation within `Deviation limit`.
* **Interactive UI & CLI:** Features an Eto dialog with live conduit preview, minimum radius and end-segment deviation reporting, and a fully scriptable Command Line Interface.

#### ccRemoveCrvKnots
`ccRemoveCrvKnots` optimizes interior knots while preserving curve shape and endpoint continuity within deviation tolerance.

**Key Features:**
* **Piecewise-Bezier $C^1$ Domain Matching:** Applies $D(M) = D(R) \cdot \frac{L(M)}{L(R)}$ (including rational end-weight ratios) globally across multi-span curves and incrementally across fully multiple interior joints to equalize derivative speeds before knot deletion.
* **Minimum-Shift End Preservation:** Uses exact minimum-shift G1/G2 boundary projection and strict per-end continuity verification so preserving end curvature avoids tangential-acceleration deviation spikes and never silently degrades curvature constraints.
* **Multi-Strategy Solver:** Evaluates direct and domain-matched strategies (Remove All, Singular/Plural Forward/Reverse, and Multiplicity Bracketing) to return the valid curve with the fewest knots and lowest deviation within tolerance.

#### ccSimplifyCrv
`ccSimplifyCrv` performs greedy span evaluation along curve sub-domains to replace qualified sections with lines, arcs, Beziers, or uniform NURBS curves while optionally smoothing internal joints and absorbing micro-segments.

**Key Features:**
* **Upgraded Conversion Pipeline:** Integrates the multi-method Line, Arc, Bezier, Uniform, and joint-smoothing solvers while preserving original `PolyCurve` segment boundaries and global `Min kink angle` corners.
* **Micro-Segment Absorption:** Automatically absorbs short slivers and micro-facets below `Min seg len` into adjacent segments without flattening circular arcs or breaking sharp corners.
* **Granular Control & Priority Modes:** Configures `Max crv dev`, `Min kink angle`, `Min seg len`, `Min arc bulge`, and priority between simpler geometry vs. joint continuity.
* **Integrated Joint Smoothing & Seam Preservation:** Optionally heals internal joints (G1/G2/G3) inside a deviation-bounded sandbox and locks closed-curve seams to prevent geometric drift.
* **Interactive UI & CLI:** Features a live-preview Eto dialog with ground-truth change verification, pre/post segment reporting, and full CLI support.

#### ccSmoothPolycrvJoints
`ccSmoothPolycrvJoints` evaluates and heals internal joints of PolyCurves (and chained curve groups) without rebuilding the entire curve, featuring both an interactive Eto dialog with live viewport preview and a scriptable CLI.

**Key Features:**
* **Targeted Continuity:** Choose between G1, G2, or G3 continuity modes with smart fallback routing when control points are constrained.
* **Per-Type Geometry Controls:** Independently configure how `Lines`, `Arcs`, and `NURBS` segments are handled (`Lock`, keep primitive / extend-trim, or deform/convert).
* **Smart Bypassing & Deviation Bounding:** Skips joints already meeting angular/curvature tolerances, preserves sharp corners above `Min kink angle`, and enforces `Max crv dev` limits.
* **Live Preview & Reporting:** Displays real-time conduit previews and outputs pre/post inflection point counts, minimum radius shifts, and maximum geometric deviation.

---
### Surface Commands

#### ccDrape
`ccDrape` is an advanced alternative to Rhino's native `_Drape` command, utilizing iterative elevation algorithms to fit open, degree-3 NURBS surfaces precisely over target Breps, Meshes, and SubDs.

**Key Features:**
* **Interactive Eto Dialog & CLI:** Features a modern, stateless UI with real-time cached preview updates, robust Add/Remove target toggling, and granular numeric control. Features full Command-Line Interface (CLI) support for rapid, macro-friendly execution.
* **Selectable Fit Methods:** Choose between distinct algorithmic solvers depending on the target geometry:
  * **Drape with skirted borders:** Employs an iterative High-to-Low elevation sorting algorithm. Quarantines border control points to ensure absolute zero clipping, ideal for vertical walls and architectural blocks.
  * **Drape with hugging borders:** Modifies the gravity drape to allow border control points to participate in neighbor translations, allowing the edges to hug meshes tighter.
* **Starting Surface Flexibility:** Automatically generates a starting surface based on the bounding box and span spacing of the target objects, or allows you to select your own custom starting surfaces.
* **Advanced Miss Handling:** Handles "missed" target projections with customizable resolution strategies: fix to the starting surface, use the lowest hit neighbor, or linearly extrapolate from the nearest hits.
* **Non-Destructive Replacement:** The `Delete input` option uses native UUID replacement, perfectly preserving the original object's `ColorSource`, `ObjectColor`, and layer assignments.
* **Flattening Options:** Automatically flattens the generated surface above the target bounding box to guarantee absolute hits, but can be toggled via the `Flatten starting surface` option for true 3D elevation drops.
* **Interruptible Solvers:** Heavy mathematical computations can be safely aborted at any time via the UI's dynamic "Stop" button or the native `Esc` key.

#### ccEdgeSrf
`ccEdgeSrf` is a high-precision alternative to Rhino's native `_EdgeSrf`, capable of establishing face-face continuity (G1 and G2) directly during surface generation, similar to running a restricted `_MatchSrf` immediately after surface creation.

**Key Features:**
* **Flexible Input:** Creates a surface from 2, 3, or 4 open curves.
* **Smart Topology Handling:** 
  * If 3 curves are provided, it automatically calculates the missing 4th curve to close the loop.
  * If 2 curves are provided, it calculates missing bridges, acting like `_ExtrudeCrvAlongCrv` (for adjacent curves via `SumSurface`) or `_BlendEdge` (for opposite curves).
  * Automatically detects overlapping curve intersections and trims them to the exact inner boundaries.
* **Independent Continuity:** Target continuities (G0, G1, G2) can be applied globally to all boundaries or assigned individually per curve.
* **Corner Averaging:** Intelligently averages intersecting G1/G2 adjustments at corners so boundaries flow together seamlessly.
* **NURBS Precision:** The output surface may contain more knot vectors than native `_EdgeSrf` to ensure absolute mathematical compliance with the requested continuity.

#### ccEndBulgeSrf
An interactive, type-safe alternative to Rhino's native `_EndBulge` command, featuring dialog controls instead of graphics window grip translation for open or non-periodic, untrimmed surface edges.

See `ccEndBulgeCrv` under **Curve Commands** for **Key Differences from Native `_EndBulge`**.

#### ccMatchSrf
A precise complement to Rhino's native `_MatchSrf`, designed to strictly preserve input knot and control point structures when matching untrimmed surface edges.

**Key Features:**
* **Structural Fidelity:** Produces surfaces that follow the input knot and point structures as closely as mathematically possible, rather than refitting the entire surface.
* **Continuity Priority:** Strictly targets continuity in order of G0, then G1, then G2, increasing degree or adding spans only when mathematically necessary.
* **Pick-Point Alignment:** Matches parameterization directions based on exactly where you click the edges, rather than attempting automatic alignments.
* **Smart Upgrading:** Automatically transfers unique knots and safely handles matching to reference surfaces of lesser or greater degrees.
* **Non-Destructive Options:** Includes toggles to replace the original surface or add a new one, maintain degree (by adding spans instead), and an echo mode for detailed command-line reporting.

#### ccProjectSrf & ccPullSrf
`ccProjectSrf` and `ccPullSrf` are powerful surface deformation tools that utilize the unified `ConformSrf` physics engine to conform existing NURBS surfaces to target Breps, Meshes, and SubDs.

**Key Features:**
* **Interactive Eto Dialog & CLI:** Both commands share a dynamic, stateless UI with pre-configured defaults depending on the command executed. Full Command-Line Interface (CLI) support exposes solver-specific options for headless scripting.
* **Advanced Solvers:** 
  * **Direct control point:** A fast, direct 1:1 control point projection.
  * **Direct Greville:** A direct point-relaxation solver that produces smooth, low-tension surfaces.
  * **Weighted / relaxed:** A spring-relaxation physics engine with user-defined sampling modes, weight curves (Linear, Hyperbolic, Gaussian), and an automated stagnation check that stops the solver if accuracy fails to improve.
  * **Global least squares & Energy minimization:** Matrix solvers that evaluate the entire surface as a linked mathematical web, optionally utilizing an explicit stiffness exponent for highly rigid conforms.
* **Directional Mapping:** Choose to map geometry via closest-point Pull, Project down (-Z), or Project up (+Z).
* **1D Constraints:** The `Constrain to 1D displacement` option locks lateral control point shifting (X and Y) during Z-axis Matrix projections, causing the solver to act as a strict vertical press and preventing overall surface shrinkage.
* **Robust Feedback:** Comprehensive command-line reporting details exactly why a solver halted (e.g., "Converged", "Timed out", "Geometrically constrained", or "No improvement").

---

### Analysis Commands

#### ccCrvContinuities
Reports geometric continuity levels across all internal span joints of selected curves.
  * **Interactive Preview:** Features a live display conduit that visualizes discontinuities with color-coded text dots before finalizing actions.
  * **Detailed Reporting:** Breaks down discovered discontinuities by their specific sub-tier levels in the command history and displays exact angular deviations (in degrees) for G1 failures directly in the viewport.
  * **Actionable Outputs:** Allows you to automatically place point objects, bake text dots, or physically split the curves at the exact parameters where the target continuity fails.

#### ccCrvDiscontinuities
Locates, marks, and processes curve parameters where continuity drops below a requested target tier.
  * **Interactive Preview:** Features a live display conduit that visualizes discontinuities with color-coded text dots before finalizing actions.
  * **Detailed Reporting:** Breaks down discovered discontinuities by their specific sub-tier levels in the command history and displays exact angular deviations (in degrees) for G1 failures directly in the viewport.
  * **Actionable Outputs:** Allows you to automatically place point objects, bake text dots, or physically split the curves at the exact parameters where the target continuity fails.

#### ccGCon
`ccGCon` measures geometric continuity ($G0$, $G1$, $G2$, $G3$, $G^\infty$) between two curves at a junction using normalized domain scaling and $G3$ geometric matching.

#### ccInflectionPts
`ccInflectionPts` analyzes curves to locate and process points of inflection (parameters where the curve's concavity changes sign). Essential for detecting unwanted structural wobbles or "S-curves" before generating surfaces.
* **Actionable Outputs:** Extracted inflection points can be automatically marked with Point objects, or the curves can be physically split at the exact inflection parameters.
* **Batch Processing:** Handles multiple curve selections simultaneously and includes a `DeleteInput` toggle to keep the document clean after splitting.

#### ccRadiusMinima
`ccRadiusMinima` evaluates curves to calculate and mark the exact points of minimum radius (maximum curvature). Highly useful for identifying manufacturing bottlenecks, checking tooling limits, or finding sharp parametric pinches.
* **Granular Filtering:** Filter results by defining strict Minimum and Maximum radius thresholds to report.
* **Flexible Marking:** Choose to mark all discovered minima, only the absolute minimum per curve, or the single global minimum across all selected curves. 
* **Visual Output:** Generates standard Point objects or readable Text Dots displaying the exact radius value.
* **Topology Support:** Safely handles complex PolyCurves and multi-span NURBS curves, and can optionally extract constant-radius values from internal arc segments.

---

### Selection Commands

#### ccSelUniformNurbsCrv
Selects all mathematically uniform NURBS curves in the active document or within a pre-selected subset of curves.

---

### Utility Commands

#### ccAboutCADacombs
Displays plugin version information, developer credits, and license details.

---

## Support & Service

For bug reports, feature requests, or custom script development, contact **@spb** on the [McNeel Discourse Forum](https://discourse.mcneel.com/).

*Licensed under GNU LGPLv3.*