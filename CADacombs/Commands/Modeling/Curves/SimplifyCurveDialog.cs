using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using Eto.Drawing;
using Eto.Forms;
using Rhino;
using Rhino.Geometry;
using CADacombs.Core;
using CADacombs.Core.Curves;
using CADacombs.Core.Reporting;

namespace CADacombs.Commands.Modeling.Curves
{
    public class SimplifyCrvDialog : CADacombsDialogBase
    {
        private const int FallbackMinWidth = 250;
        private const int FallbackMinHeight = 560;
        private const int MinReportScrollHeight = 110;
        private const int DefaultReportScrollHeight = 170;
        private const int MaxPreviewCacheEntries = 32;
        private const int ProgressStepsPerCurve = 1000;
        private const string OriginalCacheKey = "__ORIGINAL__";

        // Session-only (static, non-persistent) diagnostics and window height state
        public static bool ReportToClipboard { get; set; } = true;
        public static bool PrintDebugLog { get; set; } = false;

        private static int _sessionWindowHeight = -1;

        private readonly List<Curve> _inputCurves;
        private readonly SimplifyCrvConduit _conduit;

        private Control _topSection;
        private TextBox _txtDistTol;
        private TextBox _txtMinSegLen;
        private CheckBox _chkAbsorbMicroSegs;
        private TextBox _txtMinKinkAngle;
        private DropDown _dropPriority;
        private NumericStepper _numPriorityBudgetPct;
        private Label _lblPriorityBudgetPct;

        // 2-row (2+3) tab strip + fixed-height framed tab content host
        private Control _tabSection;
        private Control _tabButtonGrid;
        private ToggleButton[] _tabButtons;
        private Control[] _tabBodies;
        private Panel _tabContentFrame;
        private Panel _tabContentHost;
        private Font _tabActiveFont;
        private Font _tabInactiveFont;
        private int _selectedTabIndex = 0;
        private bool _isSwitchingTab = false;

        private Control _analyticContent;
        private Control _nurbsContent;
        private Control _jointsContent;
        private Control _previewContent;
        private Control _utilityContent;

        // Tab 1: Analytic
        private CheckBox _chkSpansToLines;
        private TextBox _txtLineDistTol;
        private CheckBox _chkSpansToArcs;
        private TextBox _txtArcBulgeTol;
        private CheckBox _chkPolylineOutput;

        private static readonly int[] BezierDegreeValues = { 2, 3, 4, 5, 6, 7 };
        private static readonly int[] UniformDegreeValues = { 3, 4, 5 };

        // Tab 2: NURBS
        private CheckBox _chkSpansToBeziers;
        private CheckBox _chkBezierMatchInputDeg;
        private CheckBox[] _chkBezierDegrees;
        private CheckBox _chkMakeUniform;
        private CheckBox[] _chkUniformDegrees;
        private CheckBox _chkUniformIncreaseSpans;
        private DropDown _dropKnotSplit;
        private CheckBox _chkConvertToNonrational;
        private CheckBox _chkPreserveArcShaped;
        private CheckBox _chkPreserveOtherConics;

        // Tab 3: Joints (aligned with SmoothCrvJointsDialog)
        private CheckBox _chkSmoothJoints;
        private DropDown _dropSmoothMode;
        private DropDown _dropSmoothOpenEnds;
        private DropDown _dropSmoothLineMode;
        private DropDown _dropSmoothArcMode;
        private DropDown _dropSmoothNurbsMode;

        private CheckBox _chkSmoothIncrAsNeeded;
        private RadioButton _rbSmoothDeg;
        private RadioButton _rbSmoothSpan;
        private CheckBox _chkSmoothPreventInflections;
        private CheckBox _chkSmoothPreserveInternalCont;
        private Label _lblSmoothMaxIntThru;
        private RadioButton _rbSmoothIntG2;
        private RadioButton _rbSmoothIntG3;

        // Tab 4: Diagnostics
        private DropDown _dropJointPins;
        private CheckBox _chkInternalKnotDots;
        private CheckBox _chkShowMaxDevCallout;
        private CheckBox _chkShowControlPolygons;
        private Button _btnReport;
        private CheckBox _chkReportToClipboard;
        private CheckBox _chkDebug;
        private Button _btnResetDefaults;

        // Report header (pinned above resizable report scroll area)
        private Control _reportHeaderSection;
        private RadioButtonList _rblConversionState;
        private Panel _statusSlot;
        private Control _statusRow;
        private Control _solvingRow;
        private Control _solvePendingRow;
        private Label _lblProcessedCount;
        private Label _lblMaxDev;
        private Label _lblPendingStatus;
        private ProgressBar _progressBar;
        private Button _btnCancelSolve;
        private Button _btnSolve;

        // Resizable report scroll area (stretches vertically when dialog is resized taller)
        private Scrollable _reportScrollArea;
        private TableLayout _reportTable;
        private readonly List<ReportRowWidgets> _reportRows = new List<ReportRowWidgets>();

        // Preview controls (hosted in Tab 4: Preview) and Bottom pinned action bar
        private Control _actionSection;
        private TextBox _txtPreviewThk;
        private Drawable _btnColorLines;
        private Drawable _btnColorPolylines;
        private Drawable _btnColorArcs;
        private Drawable _btnColorBeziers;
        private Drawable _btnColorNurbs;
        private Font _swatchFont;
        private CheckBox _chkDeleteInput;
        private CheckBox _chkDuplicateAttributes;
        private Button _btnOk;
        private Button _btnCancel;

        private string _initDistTolText;
        private string _initMinSegLenText;
        private string _initLineDistTolText;
        private string _initArcBulgeTolText;

        private bool _savedPreserveArcShaped = true;
        private bool _savedPreserveOtherConics = true;
        private MaxDevCalloutInfo _activeMaxDevCallout = MaxDevCalloutInfo.None;

        private bool _previewPending = false;
        private bool _isUpdatingTextProgrammatically = false;
        private bool _isSuppressingOptionEvents = false;
        private bool _hasAppliedMeasuredSize = false;
        private bool _isUpdatingPreview = false;
        private bool _restartPreviewRequested = false;
        private bool _restartPreviewAutoRun = true;
        private bool _abortPreviewForTyping = false;
        private bool _cancelSolveRequested = false;
        private bool _isClosingOrClosed = false;
        private bool _scheduledAutoRun = true;
        private UITimer _typingTimer;
        private UITimer _solveDelayTimer;

        private readonly Dictionary<string, PreviewCacheEntry> _previewCache =
            new Dictionary<string, PreviewCacheEntry>(StringComparer.Ordinal);
        private readonly LinkedList<string> _previewCacheOrder = new LinkedList<string>();
        private CurveStats _baselineInStats;
        private JointStats _baselineInJoints;
        private string _activeCacheKey;

        private CurveStats _lastInStats;
        private CurveStats _lastOutStats;
        private JointStats _lastInJoints;
        private JointStats _lastOutJoints;
        private int _lastProcessedCount = 0;

        public List<Curve> ResultCurves { get; private set; }
        public double MaxDeviation { get; private set; }

        private bool InputHasPolylines => HasAnyPolylineCurve(_inputCurves);

        private static bool HasAnyPolylineCurve(IList<Curve> curves)
        {
            if (curves == null) return false;
            for (int i = 0; i < curves.Count; i++)
            {
                Curve c = curves[i];
                if (c is PolylineCurve) return true;
                if (c is PolyCurve pc)
                {
                    for (int s = 0; s < pc.SegmentCount; s++)
                    {
                        if (pc.SegmentCurve(s) is PolylineCurve) return true;
                    }
                }
            }
            return false;
        }

        public bool AnyOptionChecked => _chkSpansToLines.Checked == true ||
                                        _chkSpansToArcs.Checked == true ||
                                        _chkSmoothJoints.Checked == true ||
                                        _chkSpansToBeziers.Checked == true ||
                                        _chkMakeUniform.Checked == true ||
                                        _dropKnotSplit.SelectedIndex > 0 ||
                                        _chkPolylineOutput.Checked == true ||
                                        (_chkPolylineOutput.Checked == false && InputHasPolylines) ||
                                        _chkAbsorbMicroSegs.Checked == true;

        public bool HasChanges { get; private set; }
        public bool DeleteInput => _chkDeleteInput?.Checked ?? SimplifyCrvOptions.DeleteInput;
        public bool DuplicateAttributes => _chkDuplicateAttributes?.Checked ?? SimplifyCrvOptions.DuplicateAttributes;

        private sealed class ReportRowWidgets
        {
            public Label Name;
            public Label Init;
            public Label Final;
            public Label Delta;
        }

        private sealed class PreviewCacheEntry : IDisposable
        {
            public List<Curve> Curves;
            public double MaxDev;
            public MaxDevCalloutInfo MaxDevCallout;
            public int ProcessedCount;
            public double SolveTimeSeconds;
            public CurveStats OutStats;
            public JointStats OutJoints;
            public bool HasChanges;
            public List<string> DebugLogs;

            public void Dispose()
            {
                if (Curves != null)
                {
                    foreach (var c in Curves)
                        c?.Dispose();
                    Curves.Clear();
                    Curves = null;
                }
            }
        }

        public SimplifyCrvDialog(List<Curve> inputCurves, SimplifyCrvConduit conduit)
        {
            _inputCurves = inputCurves;
            _conduit = conduit;

            SimplifyCrvOptions.EnsureDefaultsAndSyncUnits(RhinoDoc.ActiveDoc);

            _typingTimer = new UITimer { Interval = 1.0 };
            _typingTimer.Elapsed += OnTypingTimerElapsed;

            _solveDelayTimer = new UITimer { Interval = 0.03 };
            _solveDelayTimer.Elapsed += OnSolveDelayTimerElapsed;

            Title = "CADacombs Simplify Curve";
            AutoSize = false;
            Resizable = true;
            Padding = new Padding(6);

            CreateControls();
            SetupLayout();

            this.MinimumSize = new Size(FallbackMinWidth, FallbackMinHeight);
            this.Size = new Size(FallbackMinWidth + 15, 680);

            // INVARIANT: Intercept Esc while solving (paired with AbortButton = null in UpdatePreview)
            // so Esc cancels the active solve instead of closing the dialog, and clears any queued restart.
            this.KeyDown += (s, e) =>
            {
                if (e.Key == Keys.Escape && _isUpdatingPreview)
                {
                    _cancelSolveRequested = true;
                    _restartPreviewRequested = false;
                    _solveDelayTimer?.Stop();
                    e.Handled = true;
                }
            };

            // INVARIANT: Eto/WPF re-fires Shown on Windows minimize/restore. Keep initial SchedulePreview(true)
            // inside the first-show guard so restoring Rhino never restarts a cancelled solve.
            this.Shown += (s, e) =>
            {
                if (!_hasAppliedMeasuredSize)
                {
                    _hasAppliedMeasuredSize = true;
                    ApplyMeasuredMinimumAndInitialSize();
                    SchedulePreview(true);
                }
            };
        }

        private void ApplyMeasuredMinimumAndInitialSize()
        {
            var inf = new SizeF(float.PositiveInfinity, float.PositiveInfinity);

            SizeF topPref = _topSection.GetPreferredSize(inf);
            SizeF tabGridPref = _tabButtonGrid.GetPreferredSize(inf);
            SizeF reportHeaderPref = _reportHeaderSection.GetPreferredSize(inf);
            SizeF reportTablePref = _reportTable.GetPreferredSize(inf);
            SizeF actionPref = _actionSection.GetPreferredSize(inf);

            // Measure all 4 tab pages (temporarily mounting any unmeasured page into _tabContentHost)
            int origTabIdx = _selectedTabIndex;
            float maxTabContentW = 0f;
            float maxTabContentH = 0f;

            for (int i = 0; i < _tabBodies.Length; i++)
            {
                SizeF sz = _tabBodies[i].GetPreferredSize(inf);
                if (sz.Width <= 1f || sz.Height <= 1f)
                {
                    _tabContentHost.Content = _tabBodies[i];
                    sz = _tabBodies[i].GetPreferredSize(inf);
                }
                if (sz.Width > maxTabContentW) maxTabContentW = sz.Width;
                if (sz.Height > maxTabContentH) maxTabContentH = sz.Height;
            }
            _tabContentHost.Content = _tabBodies[origTabIdx];

            // Measure worst-case 2+3 tab row widths so tabs never force excess dialog width
            float MeasureTabBtnW(string text)
            {
                var probe = new Label { Text = text, Font = _tabActiveFont };
                return probe.GetPreferredSize(inf).Width + 16f;
            }
            float row0TabW = MeasureTabBtnW("Analytic (3/3)") + MeasureTabBtnW("NURBS (3/3)") + 4f;
            float row1TabW = MeasureTabBtnW("Joints (G3/2/1)") + MeasureTabBtnW("Preview") + MeasureTabBtnW("Utility") + 6f;
            float reqTabStripW = Math.Max(tabGridPref.Width, Math.Max(row0TabW, row1TabW));

            // Lock the tab content box height to the tallest tab (Joints) so switching tabs never jumps
            // and stretching the dialog taller gives all extra vertical room to the scrollable report.
            int fixedTabContentH = (int)Math.Ceiling(maxTabContentH) + 8;
            _tabContentFrame.Height = fixedTabContentH;

            int chromeW = Math.Max(14, this.Width - this.ClientSize.Width);
            int chromeH = Math.Max(32, this.Height - this.ClientSize.Height);

            float reqTabW = Math.Max(maxTabContentW + 10f, reqTabStripW);
            float reqReportW = reportTablePref.Width + 28f; // report table + inner padding + vertical scrollbar + border
            float reqClientW = Math.Max(
                Math.Max(topPref.Width, Math.Max(reportHeaderPref.Width, actionPref.Width)),
                Math.Max(reqTabW, reqReportW)) + 12f;
            int measuredMinW = Math.Max(FallbackMinWidth, (int)Math.Ceiling(reqClientW) + chromeW);

            // Minimum scrollable report height shows ~6 rows + a proper draggable scrollbar thumb.
            // Because _reportScrollArea.Height is NOT fixed (only MinimumSize is set), dragging the dialog
            // taller expands _reportScrollArea smoothly until all report rows fit with no vertical scrollbar.
            _reportScrollArea.MinimumSize = new Size(0, MinReportScrollHeight);

            float tabSectionH = tabGridPref.Height + fixedTabContentH + 2f;

            // Root TableLayout: 6 rows (Top, TabSection, Sep, ReportHeader, ReportScroll, ActionSection)
            // 5 gaps * 5px (25px) + 1px sep + 12px dialog padding = ~38px
            int fixedNonReportH = (int)Math.Ceiling(
                topPref.Height + tabSectionH + reportHeaderPref.Height + actionPref.Height + 38f) + chromeH + 4;

            int measuredMinH = Math.Max(FallbackMinHeight, fixedNonReportH + MinReportScrollHeight);

            var screen = this.Screen ?? Screen.PrimaryScreen;
            int maxScreenH = screen != null
                ? Math.Max(460, (int)(screen.WorkingArea.Height * 0.92f))
                : 900;
            int maxScreenW = screen != null
                ? Math.Max(measuredMinW, (int)(screen.WorkingArea.Width * 0.85f))
                : 1200;

            int effMinW = Math.Min(measuredMinW, maxScreenW);
            int effMinH = Math.Min(measuredMinH, maxScreenH);

            this.MinimumSize = new Size(effMinW, effMinH);

            int defaultInitialH = fixedNonReportH + DefaultReportScrollHeight;
            int targetHeight = _sessionWindowHeight >= effMinH
                ? _sessionWindowHeight
                : Math.Max(effMinH, defaultInitialH);
            targetHeight = Math.Max(effMinH, Math.Min(targetHeight, maxScreenH));

            this.Size = new Size(effMinW, targetHeight);
        }

        private static Control CreateCenteredHairline()
        {
            var line = new Drawable { Height = 8 };
            line.Paint += (s, e) =>
            {
                float y = (float)Math.Floor(line.Height * 0.5f) + 0.5f;
                e.Graphics.DrawLine(Colors.LightGrey, 0f, y, line.Width, y);
            };
            return line;
        }

        private static Color ToEtoColor(System.Drawing.Color c) =>
            new Color(c.R / 255f, c.G / 255f, c.B / 255f, 1f);

        private static System.Drawing.Color ToDrawingColor(Color c) =>
            System.Drawing.Color.FromArgb(255, c.Rb, c.Gb, c.Bb);

        private static Color GetContrastingTextColor(Color bg)
        {
            float luma = 0.299f * bg.R + 0.587f * bg.G + 0.114f * bg.B;
            return luma > 0.55f ? Colors.Black : Colors.White;
        }

        private void SyncConduitSettings()
        {
            if (_conduit == null) return;

            _conduit.HighlightLines = CurvePreviewPalette.ShowLines;
            _conduit.HighlightPolylines = CurvePreviewPalette.ShowPolylines;
            _conduit.HighlightArcs = CurvePreviewPalette.ShowArcs;
            _conduit.HighlightBeziers = CurvePreviewPalette.ShowBeziers;
            _conduit.HighlightNurbs = CurvePreviewPalette.ShowNurbs;

            _conduit.LineColor = CurvePreviewPalette.LineColor;
            _conduit.PolylineColor = CurvePreviewPalette.PolylineColor;
            _conduit.ArcColor = CurvePreviewPalette.ArcColor;
            _conduit.BezierColor = CurvePreviewPalette.BezierColor;
            _conduit.NurbsColor = CurvePreviewPalette.NurbsColor;

            _conduit.PreviewThickness = GetPreviewThickness();

            if (_dropJointPins != null)
            {
                int pinIdx = Math.Max(0, Math.Min(2, _dropJointPins.SelectedIndex));
                _conduit.JointPinMode = (ContinuityPinMode)pinIdx;
            }

            if (_chkInternalKnotDots != null)
                _conduit.ShowInternalKnotDots = _chkInternalKnotDots.Checked ?? true;

            if (_chkShowControlPolygons != null)
                _conduit.ShowControlPolygon = _chkShowControlPolygons.Checked ?? true;

            if (_chkShowMaxDevCallout != null)
                _conduit.ShowMaxDevCallout = _chkShowMaxDevCallout.Checked ?? true;

            bool smoothOn = _chkSmoothJoints?.Checked ?? true;
            int smoothMode = _dropSmoothMode != null ? _dropSmoothMode.SelectedIndex : 1;
            _conduit.TargetContinuityLevel = !smoothOn ? 1 : (smoothMode >= 3 ? 3 : (smoothMode >= 1 ? 2 : 1));

            if (_txtMinKinkAngle != null && double.TryParse(_txtMinKinkAngle.Text, out double mk) && mk > 0.0)
                _conduit.MinKinkAngleDeg = mk;
            else
                _conduit.MinKinkAngleDeg = SimplifyCrvOptions.MinKinkAngle > 0.0 ? SimplifyCrvOptions.MinKinkAngle : 5.0;
        }

        private void ApplyConduitCallout(MaxDevCalloutInfo callout, double displayMaxDev)
        {
            _activeMaxDevCallout = callout;
            if (_conduit == null) return;

            if (callout.IsValid && displayMaxDev > RhinoMath.ZeroTolerance)
            {
                int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;
                _conduit.MaxDevCallout = callout;
                _conduit.MaxDevCalloutText = $"Max: {FormatUtils.FormatForReport(displayMaxDev, prec)}";
            }
            else
            {
                _conduit.MaxDevCallout = MaxDevCalloutInfo.None;
                _conduit.MaxDevCalloutText = string.Empty;
            }
        }

        private Drawable CreateColorSwatchButton(
            string letter,
            string labelName,
            Func<Color> getColor,
            Action<Color> setColor,
            Func<bool> getEnabled,
            Action<bool> setEnabled)
        {
            bool isHovered = false;
            var swatch = new Drawable
            {
                Size = new Size(16, 21),
                Cursor = Cursors.Pointer,
                ToolTip = $"{labelName} preview (Left-click: color, Right-click: toggle)"
            };

            swatch.Paint += (s, e) =>
            {
                Color assigned = getColor();
                bool enabled = getEnabled();
                int w = swatch.Width;
                int h = swatch.Height;

                if (enabled)
                {
                    Color fg = GetContrastingTextColor(assigned);
                    Color border = isHovered ? Colors.Black : Colors.Gray;

                    e.Graphics.FillRectangle(assigned, 1, 1, Math.Max(1, w - 2), Math.Max(1, h - 2));
                    e.Graphics.DrawRectangle(border, 0.5f, 0.5f, Math.Max(1f, w - 1f), Math.Max(1f, h - 1f));

                    SizeF textSize = e.Graphics.MeasureString(_swatchFont, letter);
                    float tx = (w - textSize.Width) * 0.5f;
                    float ty = (h - textSize.Height) * 0.5f;
                    e.Graphics.DrawText(_swatchFont, fg, tx, ty, letter);
                }
                else
                {
                    Color offBg = Color.FromGrayscale(0.88f);
                    Color offFg = Color.FromGrayscale(0.45f);
                    Color border = isHovered ? Colors.Black : Colors.DarkGray;

                    e.Graphics.FillRectangle(offBg, 1, 1, Math.Max(1, w - 2), Math.Max(1, h - 2));
                    // Retain a 3px color strip along the bottom edge so the assigned color remains visible while toggled off
                    e.Graphics.FillRectangle(assigned, 1, Math.Max(1, h - 4), Math.Max(1, w - 2), 3);
                    e.Graphics.DrawRectangle(border, 0.5f, 0.5f, Math.Max(1f, w - 1f), Math.Max(1f, h - 1f));

                    SizeF textSize = e.Graphics.MeasureString(_swatchFont, letter);
                    float tx = (w - textSize.Width) * 0.5f;
                    float ty = (h - 3 - textSize.Height) * 0.5f;
                    e.Graphics.DrawText(_swatchFont, offFg, tx, ty, letter);
                }
            };

            swatch.MouseEnter += (s, e) => { isHovered = true; swatch.Invalidate(); };
            swatch.MouseLeave += (s, e) => { isHovered = false; swatch.Invalidate(); };
            swatch.MouseDown += (s, e) =>
            {
                if (e.Buttons == MouseButtons.Primary || e.Buttons == MouseButtons.Alternate)
                {
                    e.Handled = true;
                }
            };
            swatch.MouseUp += (s, e) =>
            {
                if (e.Location.X < 0 || e.Location.X > swatch.Width ||
                    e.Location.Y < 0 || e.Location.Y > swatch.Height)
                    return;

                if (e.Buttons == MouseButtons.Alternate)
                {
                    setEnabled(!getEnabled());
                    SyncConduitSettings();
                    swatch.Invalidate();
                    RhinoDoc.ActiveDoc?.Views.Redraw();
                    e.Handled = true;
                    return;
                }

                if (e.Buttons == MouseButtons.Primary)
                {
                    using (var dlg = new ColorDialog { Color = getColor() })
                    {
                        if (dlg.ShowDialog(this) == DialogResult.Ok)
                        {
                            Color chosen = new Color(dlg.Color.R, dlg.Color.G, dlg.Color.B, 1f);
                            setColor(chosen);
                            setEnabled(true);
                            SyncConduitSettings();
                            swatch.Invalidate();
                            RhinoDoc.ActiveDoc?.Views.Redraw();
                        }
                    }
                    e.Handled = true;
                }
            };

            return swatch;
        }

        protected override Eto.Drawing.Point? LoadSavedLocation() => SimplifyCrvOptions.WindowLocation;
        protected override void SaveCurrentLocation(Eto.Drawing.Point location) => SimplifyCrvOptions.WindowLocation = location;

        private void CreateControls()
        {
            int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;

            _tabActiveFont = new Font(SystemFont.Bold, 9);
            _tabInactiveFont = new Font(SystemFont.Default, 9);

            _initDistTolText = FormatUtils.FormatForInput(SimplifyCrvOptions.DistanceTolerance, prec);
            _initMinSegLenText = FormatUtils.FormatForInput(SimplifyCrvOptions.MinSegmentLength, prec);
            _initLineDistTolText = FormatUtils.FormatForInput(SimplifyCrvOptions.LineDistanceTolerance, prec);
            _initArcBulgeTolText = FormatUtils.FormatForInput(SimplifyCrvOptions.ArcBulgeTolerance, prec);

            // --- TOP GLOBAL CONTROLS ---
            _txtDistTol = new TextBox
            {
                Text = _initDistTolText,
                ToolTip = "Maximum perpendicular distance deviation from the original curve."
            };
            _txtMinSegLen = new TextBox
            {
                Text = _initMinSegLenText,
                ToolTip = "Minimum segment length for newly simplified segments (and threshold for absorbing existing short segments when Absorb existing is checked)."
            };

            _chkAbsorbMicroSegs = new CheckBox
            {
                Text = "Absorb existing",
                Checked = SimplifyCrvOptions.AbsorbMicroSegments,
                ToolTip = "Also absorb existing segments shorter than Min seg len by merging or bridging them into adjacent segments within Max dist dev."
            };

            _txtMinKinkAngle = new TextBox
            {
                Text = SimplifyCrvOptions.MinKinkAngle.ToString("G"),
                ToolTip = "Minimum kink angle (degrees) preserved as an intentional corner across simplification and joint smoothing."
            };

            _dropPriority = new DropDown
            {
                ToolTip = "Choose whether curve simplification or joint continuity takes precedence when both cannot fit within Max dist deviation."
            };
            _dropPriority.Items.Add("Simpler curve types");
            _dropPriority.Items.Add("Joint continuity");
            _dropPriority.SelectedIndex = Math.Max(0, Math.Min(1, SimplifyCrvOptions.PriorityMode));

            _numPriorityBudgetPct = new NumericStepper
            {
                MinValue = 5,
                MaxValue = 95,
                Increment = 5,
                DecimalPlaces = 0,
                Value = Math.Max(5, Math.Min(95, SimplifyCrvOptions.PriorityBudgetPct)),
                Width = 48,
                ToolTip = "Soft-reserve percentage (5-95%) of Max dist dev for the priority stage when both conversions and joint smoothing are enabled (auto-falls back to 100% if needed)."
            };
            _lblPriorityBudgetPct = new Label
            {
                Text = "%",
                VerticalAlignment = VerticalAlignment.Center,
                ToolTip = _numPriorityBudgetPct.ToolTip
            };

            // --- 2-ROW (2+3) TAB BUTTONS ---
            _tabButtons = new ToggleButton[5];
            for (int i = 0; i < 5; i++)
            {
                int tabIdx = i;
                _tabButtons[i] = new ToggleButton
                {
                    Font = (i == 0) ? _tabActiveFont : _tabInactiveFont,
                    Checked = (i == 0)
                };
                _tabButtons[i].Click += (s, e) => SelectTab(tabIdx);
            }
            _tabButtons[3].Text = "Preview";
            _tabButtons[4].Text = "Utility";

            // --- TAB 1: ANALYTIC ---
            _chkSpansToLines = new CheckBox { Text = "Convert spans to lines", Checked = SimplifyCrvOptions.ConvertLines };
            _txtLineDistTol = new TextBox { Text = _initLineDistTolText };

            _chkSpansToArcs = new CheckBox { Text = "Convert spans to arcs", Checked = SimplifyCrvOptions.ConvertArcs };
            _txtArcBulgeTol = new TextBox { Text = _initArcBulgeTolText };

            _chkPolylineOutput = new CheckBox
            {
                Text = "Merge contiguous lines to polylines",
                Checked = SimplifyCrvOptions.MergePolylines,
                ToolTip = "When checked, contiguous line segments are merged into polylines. When unchecked, polylines are split into individual line segments."
            };

            // --- TAB 2: NURBS ---
            _chkSpansToBeziers = new CheckBox { Text = "Convert NURBS sections to Beziers", Checked = SimplifyCrvOptions.ConvertBeziers };

            _chkBezierMatchInputDeg = new CheckBox
            {
                Text = "Match input",
                Checked = SimplifyCrvOptions.BezierMatchInputDegree,
                ToolTip = "Keep each curve or span's existing degree when converting to Bezier."
            };

            _chkBezierDegrees = new CheckBox[BezierDegreeValues.Length];
            for (int i = 0; i < BezierDegreeValues.Length; i++)
            {
                int deg = BezierDegreeValues[i];
                _chkBezierDegrees[i] = new CheckBox
                {
                    Text = deg.ToString(),
                    Checked = SimplifyCrvOptions.TargetDegrees.Contains(deg)
                };
                _chkBezierDegrees[i].CheckedChanged += OnOptionChanged;
            }

            _chkMakeUniform = new CheckBox { Text = "Convert remaining NURBS\nspans to uniform", Checked = SimplifyCrvOptions.MakeUniform };

            _chkUniformDegrees = new CheckBox[UniformDegreeValues.Length];
            for (int i = 0; i < UniformDegreeValues.Length; i++)
            {
                int deg = UniformDegreeValues[i];
                _chkUniformDegrees[i] = new CheckBox
                {
                    Text = deg.ToString(),
                    Checked = SimplifyCrvOptions.UniformTargetDegrees.Contains(deg)
                };
                _chkUniformDegrees[i].CheckedChanged += OnOptionChanged;
            }

            _chkUniformIncreaseSpans = new CheckBox
            {
                Text = "Increase spans as needed",
                Checked = SimplifyCrvOptions.UniformIncreaseSpans,
                ToolTip = "Allow increasing span count when needed to meet Max dist deviation."
            };

            _dropKnotSplit = new DropDown();
            _dropKnotSplit.Items.Add("Do not split");
            _dropKnotSplit.Items.Add("Split at geometric kinks");
            _dropKnotSplit.Items.Add("Split at kinks and curvature breaks");
            _dropKnotSplit.SelectedIndex = Math.Max(0, Math.Min(2, SimplifyCrvOptions.KnotSplitMode));

            _savedPreserveArcShaped = SimplifyCrvOptions.PreserveArcShapedCurves;
            _savedPreserveOtherConics = SimplifyCrvOptions.PreserveOtherRationalConics;
            bool initConvNonRat = SimplifyCrvOptions.ConvertToNonrational;

            _chkConvertToNonrational = new CheckBox
            {
                Text = "Convert to non-rational",
                Checked = initConvNonRat,
                ToolTip = "Convert rational NURBS spans (non-unit weights) to non-rational polynomial NURBS during Bezier and Uniform conversion."
            };

            _chkPreserveArcShaped = new CheckBox
            {
                Text = "Preserve arc-shaped curves",
                Checked = initConvNonRat ? _savedPreserveArcShaped : true,
                ToolTip = "Prevent Bezier and Uniform conversion from modifying curves or spans that are circular arcs within ZeroTolerance."
            };
            _chkPreserveArcShaped.CheckedChanged += (s, e) =>
            {
                if (!_isSuppressingOptionEvents && (_chkConvertToNonrational.Checked ?? false))
                    _savedPreserveArcShaped = _chkPreserveArcShaped.Checked ?? true;
            };

            _chkPreserveOtherConics = new CheckBox
            {
                Text = "Preserve other rational conics",
                Checked = initConvNonRat ? _savedPreserveOtherConics : true,
                ToolTip = "Prevent Bezier and Uniform conversion from modifying rational elliptical, parabolic, or hyperbolic curves or spans within ZeroTolerance."
            };
            _chkPreserveOtherConics.CheckedChanged += (s, e) =>
            {
                if (!_isSuppressingOptionEvents && (_chkConvertToNonrational.Checked ?? false))
                    _savedPreserveOtherConics = _chkPreserveOtherConics.Checked ?? true;
            };

            // --- TAB 3: JOINTS (aligned with SmoothCrvJointsDialog) ---
            _chkSmoothJoints = new CheckBox { Text = "Smooth joints", Checked = SimplifyCrvOptions.SmoothJoints };

            _dropSmoothMode = new DropDown
            {
                ToolTip = "Target joint continuity (single-span double-ended G3 Beziers require degree 7 or Span count increase)."
            };
            _dropSmoothMode.Items.Add("G1 only");
            _dropSmoothMode.Items.Add("G2 w/ G1 fallback");
            _dropSmoothMode.Items.Add("G2 only");
            _dropSmoothMode.Items.Add("G3 w/ G2, G1 fallback");
            _dropSmoothMode.Items.Add("G3 only");
            _dropSmoothMode.SelectedIndex = Math.Max(0, Math.Min(4, SimplifyCrvOptions.SmoothJointsMode));

            _dropSmoothOpenEnds = new DropDown();
            _dropSmoothOpenEnds.Items.Add("None");
            _dropSmoothOpenEnds.Items.Add("Position");
            _dropSmoothOpenEnds.Items.Add("Tangency");
            _dropSmoothOpenEnds.Items.Add("Curvature");
            _dropSmoothOpenEnds.Items.Add("G3");
            _dropSmoothOpenEnds.SelectedIndex = Math.Max(0, Math.Min(4, SimplifyCrvOptions.SmoothPreserveOpenEnds));

            _dropSmoothLineMode = new DropDown();
            _dropSmoothLineMode.Items.Add("Lock");
            _dropSmoothLineMode.Items.Add("Keep as line");
            _dropSmoothLineMode.Items.Add("Convert to NURBS");
            _dropSmoothLineMode.SelectedIndex = Math.Max(0, Math.Min(2, SimplifyCrvOptions.SmoothLineMode));

            _dropSmoothArcMode = new DropDown();
            _dropSmoothArcMode.Items.Add("Lock");
            _dropSmoothArcMode.Items.Add("Keep as arc");
            _dropSmoothArcMode.Items.Add("Convert to NURBS");
            _dropSmoothArcMode.SelectedIndex = Math.Max(0, Math.Min(2, SimplifyCrvOptions.SmoothArcMode));

            _dropSmoothNurbsMode = new DropDown();
            _dropSmoothNurbsMode.Items.Add("Lock");
            _dropSmoothNurbsMode.Items.Add("Extend/Trim");
            _dropSmoothNurbsMode.Items.Add("Deform");
            _dropSmoothNurbsMode.SelectedIndex = Math.Max(0, Math.Min(2, SimplifyCrvOptions.SmoothNurbsMode));

            _chkSmoothIncrAsNeeded = new CheckBox
            {
                Text = "Increase as needed",
                Checked = SimplifyCrvOptions.SmoothIncrAsNeeded != 2
            };
            _rbSmoothDeg = new RadioButton { Text = "Deg" };
            _rbSmoothSpan = new RadioButton(_rbSmoothDeg) { Text = "Span count" };
            if (SimplifyCrvOptions.SmoothIncrAsNeeded == 1) _rbSmoothSpan.Checked = true;
            else _rbSmoothDeg.Checked = true;

            _chkSmoothPreventInflections = new CheckBox
            {
                Text = "Reject added inflections",
                Checked = SimplifyCrvOptions.SmoothPreventExtraInflections
            };

            _chkSmoothPreserveInternalCont = new CheckBox
            {
                Text = "Preserve knot continuity",
                Checked = SimplifyCrvOptions.SmoothPreserveInternalContinuity
            };
            _lblSmoothMaxIntThru = new Label { Text = "up through" };
            _rbSmoothIntG2 = new RadioButton { Text = "G2" };
            _rbSmoothIntG3 = new RadioButton(_rbSmoothIntG2) { Text = "G3" };
            if (SimplifyCrvOptions.SmoothMaxInternalContinuity == 3) _rbSmoothIntG3.Checked = true;
            else _rbSmoothIntG2.Checked = true;

            // --- TAB 4: DIAGNOSTICS & VIEWPORT OVERLAYS ---
            _dropJointPins = new DropDown
            {
                ToolTip = "Filter true-joint continuity dots in the viewport (Unmet / fallback hides intentional sharp corners and joints that reached target continuity)."
            };
            _dropJointPins.Items.Add("All");
            _dropJointPins.Items.Add("Unmet / fallback");
            _dropJointPins.Items.Add("Off");
            _dropJointPins.SelectedIndex = Math.Max(0, Math.Min(2, SimplifyCrvOptions.JointPinMode));
            _dropJointPins.SelectedIndexChanged += OnOverlaySettingChanged;

            _chkInternalKnotDots = new CheckBox
            {
                Text = "Internal knots",
                Checked = SimplifyCrvOptions.ShowInternalKnotDots,
                ToolTip = "Show continuity dots at internal knots of multi-span NURBS segments."
            };
            _chkInternalKnotDots.CheckedChanged += OnOverlaySettingChanged;

            _chkShowMaxDevCallout = new CheckBox
            {
                Text = "Show max dev callout",
                Checked = SimplifyCrvOptions.ShowMaxDevCallout,
                ToolTip = "Draw a marker, deviation vector, and label at the worst-case deviation point in the viewport."
            };
            _chkShowMaxDevCallout.CheckedChanged += OnOverlaySettingChanged;

            _chkShowControlPolygons = new CheckBox
            {
                Text = "Show control polygons",
                Checked = SimplifyCrvOptions.ShowControlPolygons,
                ToolTip = "Draw control polygons and control points on previewed Bezier and NURBS segments."
            };
            _chkShowControlPolygons.CheckedChanged += OnOverlaySettingChanged;

            _btnReport = new Button
            {
                Text = "Report",
                Width = 54,
                ToolTip = "Print current settings and results to Command History (and optionally Clipboard)."
            };
            _btnReport.Click += OnReportClicked;

            _chkReportToClipboard = new CheckBox
            {
                Text = "+ Clipboard",
                Checked = ReportToClipboard,
                ToolTip = "Also copy the report text to the system Clipboard."
            };
            _chkReportToClipboard.CheckedChanged += (s, e) => ReportToClipboard = _chkReportToClipboard.Checked ?? true;

            _chkDebug = new CheckBox
            {
                Text = "Print debug log",
                Checked = PrintDebugLog,
                ToolTip = "Print per-curve pipeline timing and result details to Command History."
            };
            _chkDebug.CheckedChanged += (s, e) =>
            {
                PrintDebugLog = _chkDebug.Checked ?? false;
                if (PrintDebugLog && !_previewPending && _activeCacheKey != null &&
                    _previewCache.TryGetValue(_activeCacheKey, out var cached) &&
                    cached.DebugLogs != null)
                {
                    foreach (var line in cached.DebugLogs)
                        RhinoApp.WriteLine($"{line} [Cached]");
                }
            };

            _btnResetDefaults = new Button
            {
                Text = "Reset defaults",
                ToolTip = "Restore all options and tolerances to their default values for the active document."
            };
            _btnResetDefaults.Click += OnResetDefaultsClicked;

            // --- REPORT HEADER & BOTTOM ACTION CONTROLS ---
            _rblConversionState = new RadioButtonList { Orientation = Orientation.Horizontal, Spacing = new Size(10, 0) };
            _rblConversionState.Items.Add(new ListItem { Text = "Apply conversions", Key = "On" });
            _rblConversionState.Items.Add(new ListItem { Text = "Original", Key = "Off" });
            _rblConversionState.SelectedKey = "On";

            _lblProcessedCount = new Label { Text = "Processed 0 curve(s).", VerticalAlignment = VerticalAlignment.Center };
            _lblMaxDev = new Label
            {
                Text = "Max dev: 0.0",
                TextColor = Colors.DimGray,
                VerticalAlignment = VerticalAlignment.Center,
                Cursor = Cursors.Pointer,
                ToolTip = "Left-click: toggle Max dev viewport callout. Right-click: zoom active viewport to Max dev location."
            };
            _lblMaxDev.MouseUp += OnMaxDevLabelMouseUp;
            _lblPendingStatus = new Label { Text = "Cancelled.", VerticalAlignment = VerticalAlignment.Center };
            _progressBar = new ProgressBar { MinValue = 0, MaxValue = Math.Max(1, _inputCurves.Count * ProgressStepsPerCurve), Value = 0, Height = 14 };

            _btnCancelSolve = new Button
            {
                Text = "Cancel",
                MinimumSize = new Size(46, 21),
                Width = 52,
                ToolTip = "Cancel the current solve without closing the dialog."
            };
            _btnCancelSolve.Click += (s, e) =>
            {
                _restartPreviewRequested = false;
                _solveDelayTimer?.Stop();
                if (_isUpdatingPreview)
                    _cancelSolveRequested = true;
            };

            _btnSolve = new Button
            {
                Text = "Solve",
                MinimumSize = new Size(44, 21),
                Width = 48,
                TextColor = Colors.Red,
                Font = new Font(SystemFont.Bold, SystemFonts.Default().Size),
                ToolTip = "Run the simplify solver."
            };
            _btnSolve.Click += (s, e) => SchedulePreview(false);

            _swatchFont = new Font(SystemFont.Bold, 8);

            _txtPreviewThk = new TextBox
            {
                Text = SimplifyCrvOptions.PreviewThickness.ToString(),
                Width = 26,
                ToolTip = "Preview curve thickness (1-100)."
            };

            _btnColorLines = CreateColorSwatchButton(
                "L", "Lines",
                () => ToEtoColor(CurvePreviewPalette.LineColor),
                c => CurvePreviewPalette.LineColor = ToDrawingColor(c),
                () => CurvePreviewPalette.ShowLines,
                b => CurvePreviewPalette.ShowLines = b);

            _btnColorPolylines = CreateColorSwatchButton(
                "P", "Polylines",
                () => ToEtoColor(CurvePreviewPalette.PolylineColor),
                c => CurvePreviewPalette.PolylineColor = ToDrawingColor(c),
                () => CurvePreviewPalette.ShowPolylines,
                b => CurvePreviewPalette.ShowPolylines = b);

            _btnColorArcs = CreateColorSwatchButton(
                "A", "Arcs",
                () => ToEtoColor(CurvePreviewPalette.ArcColor),
                c => CurvePreviewPalette.ArcColor = ToDrawingColor(c),
                () => CurvePreviewPalette.ShowArcs,
                b => CurvePreviewPalette.ShowArcs = b);

            _btnColorBeziers = CreateColorSwatchButton(
                "B", "Beziers",
                () => ToEtoColor(CurvePreviewPalette.BezierColor),
                c => CurvePreviewPalette.BezierColor = ToDrawingColor(c),
                () => CurvePreviewPalette.ShowBeziers,
                b => CurvePreviewPalette.ShowBeziers = b);

            _btnColorNurbs = CreateColorSwatchButton(
                "N", "NURBS",
                () => ToEtoColor(CurvePreviewPalette.NurbsColor),
                c => CurvePreviewPalette.NurbsColor = ToDrawingColor(c),
                () => CurvePreviewPalette.ShowNurbs,
                b => CurvePreviewPalette.ShowNurbs = b);

            _chkDeleteInput = new CheckBox
            {
                Text = "Delete input",
                Checked = SimplifyCrvOptions.DeleteInput
            };

            _chkDuplicateAttributes = new CheckBox
            {
                Text = "Duplicate attributes",
                Checked = SimplifyCrvOptions.DuplicateAttributes,
                Enabled = !(_chkDeleteInput.Checked ?? true),
                ToolTip = "When Delete input is unchecked, copy the input curve's layer and object attributes to the new curve. When unchecked, use default attributes on the current layer."
            };
            _chkDeleteInput.CheckedChanged += (s, e) =>
            {
                _chkDuplicateAttributes.Enabled = !(_chkDeleteInput.Checked ?? false);
            };

            _btnOk = new Button { Text = "OK", Enabled = false };
            _btnOk.Click += (s, e) =>
            {
                // INVARIANT: Never commit while UpdatePreview is active (ResultCurves is cleared/partial mid-solve).
                if (_isUpdatingPreview || _isClosingOrClosed) return;
                if (!ValidateTolerances())
                {
                    RhinoApp.WriteLine("Invalid tolerances entered. Please wait for validation or correct them.");
                    return;
                }

                _solveDelayTimer?.Stop();
                if (_previewPending)
                {
                    bool success = UpdatePreview(false);
                    if (!success || !HasChanges) return;
                }
                Result = true;
                Close();
            };

            _btnCancel = new Button { Text = "Cancel" };
            _btnCancel.Click += (s, e) => { Result = false; Close(); };

            // --- EVENT WIRING ---
            _txtDistTol.TextChanged += OnToleranceTextChanged;
            _txtMinKinkAngle.TextChanged += OnToleranceTextChanged;
            _txtLineDistTol.TextChanged += OnToleranceTextChanged;
            _txtArcBulgeTol.TextChanged += OnToleranceTextChanged;
            _txtMinSegLen.TextChanged += OnToleranceTextChanged;

            _txtPreviewThk.TextChanged += OnPreviewThkChanged;

            _rblConversionState.SelectedIndexChanged += OnOptionChanged;
            _dropPriority.SelectedIndexChanged += OnOptionChanged;
            _numPriorityBudgetPct.ValueChanged += OnOptionChanged;

            _chkSpansToLines.CheckedChanged += OnOptionChanged;
            _chkSpansToArcs.CheckedChanged += OnOptionChanged;
            _chkPolylineOutput.CheckedChanged += OnOptionChanged;
            _chkAbsorbMicroSegs.CheckedChanged += OnOptionChanged;

            _chkSpansToBeziers.CheckedChanged += OnOptionChanged;
            _chkBezierMatchInputDeg.CheckedChanged += OnOptionChanged;
            _chkMakeUniform.CheckedChanged += OnOptionChanged;
            _chkUniformIncreaseSpans.CheckedChanged += OnOptionChanged;
            _dropKnotSplit.SelectedIndexChanged += OnOptionChanged;
            _chkConvertToNonrational.CheckedChanged += OnOptionChanged;
            _chkPreserveArcShaped.CheckedChanged += OnOptionChanged;
            _chkPreserveOtherConics.CheckedChanged += OnOptionChanged;

            _chkSmoothJoints.CheckedChanged += OnOptionChanged;
            _dropSmoothMode.SelectedIndexChanged += OnOptionChanged;
            _dropSmoothOpenEnds.SelectedIndexChanged += OnOptionChanged;
            _dropSmoothLineMode.SelectedIndexChanged += OnOptionChanged;
            _dropSmoothArcMode.SelectedIndexChanged += OnOptionChanged;
            _dropSmoothNurbsMode.SelectedIndexChanged += OnOptionChanged;
            _chkSmoothIncrAsNeeded.CheckedChanged += OnOptionChanged;
            _rbSmoothDeg.CheckedChanged += OnOptionChanged;
            _rbSmoothSpan.CheckedChanged += OnOptionChanged;
            _chkSmoothPreventInflections.CheckedChanged += OnOptionChanged;
            _chkSmoothPreserveInternalCont.CheckedChanged += OnOptionChanged;
            _rbSmoothIntG2.CheckedChanged += OnOptionChanged;
            _rbSmoothIntG3.CheckedChanged += OnOptionChanged;

            DefaultButton = _btnOk;
            AbortButton = _btnCancel;

            UpdateControlEnableStates();
        }

        private void SelectTab(int index)
        {
            if (_isSwitchingTab || index < 0 || index >= _tabButtons.Length) return;

            _isSwitchingTab = true;
            try
            {
                _selectedTabIndex = index;
                for (int i = 0; i < _tabButtons.Length; i++)
                {
                    bool active = (i == index);
                    _tabButtons[i].Checked = active;
                    _tabButtons[i].Font = active ? _tabActiveFont : _tabInactiveFont;
                }

                if (_tabContentHost != null && _tabBodies != null && !ReferenceEquals(_tabContentHost.Content, _tabBodies[index]))
                {
                    _tabContentHost.Content = _tabBodies[index];
                }
            }
            finally
            {
                _isSwitchingTab = false;
            }
        }

        private void SetupLayout()
        {
            // 1. TOP FIXED SECTION
            var minSegValAndAbsorb = new TableLayout
            {
                Spacing = new Size(6, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(_txtMinSegLen, true),
                        new TableCell(_chkAbsorbMicroSegs, false)
                    )
                }
            };

            var topGrid = new TableLayout { Spacing = new Size(5, 3) };
            topGrid.Rows.Add(new TableRow(
                new TableCell(new Label { Text = "Max dist dev", VerticalAlignment = VerticalAlignment.Center, ToolTip = "Maximum perpendicular distance deviation from the original curve." }, false),
                new TableCell(_txtDistTol, true)
            ));
            topGrid.Rows.Add(new TableRow(
                new TableCell(new Label { Text = "Min seg len", VerticalAlignment = VerticalAlignment.Center, ToolTip = "Minimum segment length for newly simplified segments and existing short-segment absorption." }, false),
                new TableCell(minSegValAndAbsorb, true)
            ));
            topGrid.Rows.Add(new TableRow(
                new TableCell(new Label { Text = "Min kink (°)", VerticalAlignment = VerticalAlignment.Center, ToolTip = "Minimum kink angle (degrees) preserved as an intentional corner across simplification and joint smoothing." }, false),
                new TableCell(_txtMinKinkAngle, true)
            ));
            var priorityValAndBudget = new TableLayout
            {
                Spacing = new Size(4, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(_dropPriority, true),
                        new TableCell(_numPriorityBudgetPct, false),
                        new TableCell(_lblPriorityBudgetPct, false)
                    )
                }
            };

            topGrid.Rows.Add(new TableRow(
                new TableCell(new Label { Text = "Priority", VerticalAlignment = VerticalAlignment.Center, ToolTip = "Choose whether curve simplification or joint continuity takes precedence when both cannot fit within Max dist deviation." }, false),
                new TableCell(priorityValAndBudget, true)
            ));
            _topSection = topGrid;

            // 2. TAB 1: ANALYTIC
            var lineTolRow = new TableLayout
            {
                Padding = new Padding(16, 0, 0, 0),
                Spacing = new Size(6, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(new Label { Text = "Dev tol", VerticalAlignment = VerticalAlignment.Center }, false),
                        new TableCell(_txtLineDistTol, true)
                    )
                }
            };

            var arcTolRow = new TableLayout
            {
                Padding = new Padding(16, 0, 0, 0),
                Spacing = new Size(6, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(new Label { Text = "Min arc bulge", VerticalAlignment = VerticalAlignment.Center }, false),
                        new TableCell(_txtArcBulgeTol, true)
                    )
                }
            };

            _analyticContent = new StackLayout
            {
                Padding = new Padding(7),
                Spacing = 5,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    _chkSpansToLines,
                    lineTolRow,
                    _chkSpansToArcs,
                    arcTolRow,
                    CreateCenteredHairline(),
                    _chkPolylineOutput
                }
            };

            // 3. TAB 2: NURBS (compact Bezier 2-7 + Match input, Uniform 3-5 + Increase spans, Knot splitting, and rationality/conic guards)
            var bezierDegRow = new StackLayout { Orientation = Orientation.Horizontal, Spacing = 5 };
            for (int i = 0; i < _chkBezierDegrees.Length; i++) bezierDegRow.Items.Add(_chkBezierDegrees[i]);

            var bezierDegHeaderRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 10,
                VerticalContentAlignment = VerticalAlignment.Center,
                Items =
                {
                    new Label { Text = "Degrees", VerticalAlignment = VerticalAlignment.Center },
                    _chkBezierMatchInputDeg
                }
            };

            var bezierDegBlock = new StackLayout
            {
                Padding = new Padding(16, 0, 0, 2),
                Spacing = 2,
                Items =
                {
                    bezierDegHeaderRow,
                    new Panel { Padding = new Padding(6, 0, 0, 0), Content = bezierDegRow }
                }
            };

            var uniformDegInlineRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 6,
                VerticalContentAlignment = VerticalAlignment.Center,
                Items = { new Label { Text = "Degrees", VerticalAlignment = VerticalAlignment.Center } }
            };
            for (int i = 0; i < _chkUniformDegrees.Length; i++) uniformDegInlineRow.Items.Add(_chkUniformDegrees[i]);

            var uniformDegBlock = new StackLayout
            {
                Padding = new Padding(16, 0, 0, 2),
                Spacing = 3,
                Items =
                {
                    uniformDegInlineRow,
                    _chkUniformIncreaseSpans
                }
            };

            var knotSplitDropRow = new Panel
            {
                Padding = new Padding(16, 0, 0, 0),
                Content = _dropKnotSplit
            };

            _nurbsContent = new StackLayout
            {
                Padding = new Padding(7),
                Spacing = 4,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    _chkSpansToBeziers,
                    bezierDegBlock,
                    _chkMakeUniform,
                    uniformDegBlock,
                    new Label { Text = "Knot splitting" },
                    knotSplitDropRow,
                    CreateCenteredHairline(),
                    _chkConvertToNonrational,
                    new StackLayout
                    {
                        Padding = new Padding(16, 0, 0, 0),
                        Spacing = 4,
                        Items =
                        {
                            _chkPreserveArcShaped,
                            _chkPreserveOtherConics
                        }
                    }
                }
            };

            // 4. TAB 3: JOINTS (matches SmoothCrvJointsDialog row order and 2-row indented controls)
            var smoothGrid = new TableLayout { Spacing = new Size(5, 3), Padding = new Padding(0, 0, 1, 0) };
            smoothGrid.Rows.Add(new TableRow(new TableCell(_chkSmoothJoints, false), new TableCell(_dropSmoothMode, true)));
            smoothGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Open ends", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_dropSmoothOpenEnds, true)));
            smoothGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Lines", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_dropSmoothLineMode, true)));
            smoothGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Arcs", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_dropSmoothArcMode, true)));
            smoothGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "NURBS", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_dropSmoothNurbsMode, true)));

            var incrChoicesRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 10,
                Padding = new Padding(14, 0, 0, 0),
                Items = { _rbSmoothDeg, _rbSmoothSpan }
            };

            var intContChoicesRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 6,
                VerticalContentAlignment = VerticalAlignment.Center,
                Padding = new Padding(14, 0, 0, 0),
                Items = { _lblSmoothMaxIntThru, _rbSmoothIntG2, _rbSmoothIntG3 }
            };

            _jointsContent = new StackLayout
            {
                Padding = new Padding(7),
                Spacing = 4,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    smoothGrid,
                    CreateCenteredHairline(),
                    _chkSmoothIncrAsNeeded,
                    incrChoicesRow,
                    _chkSmoothPreventInflections,
                    _chkSmoothPreserveInternalCont,
                    intContChoicesRow
                }
            };

            // 5. TAB 4: PREVIEW (all viewport curve & diagnostic overlay controls unified)
            var thkPair = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 3,
                VerticalContentAlignment = VerticalAlignment.Center,
                Items = { new Label { Text = "Thk", VerticalAlignment = VerticalAlignment.Center }, _txtPreviewThk }
            };

            var colorBtnGroup = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 2,
                VerticalContentAlignment = VerticalAlignment.Center,
                Items = { _btnColorLines, _btnColorPolylines, _btnColorArcs, _btnColorBeziers, _btnColorNurbs }
            };

            var previewDisplayBar = new TableLayout
            {
                Spacing = new Size(4, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(new Label { Text = "Curves", VerticalAlignment = VerticalAlignment.Center }, false),
                        new TableCell(thkPair, false),
                        new TableCell(null, true),
                        new TableCell(colorBtnGroup, false)
                    )
                }
            };

            var jointDotsRow = new TableLayout
            {
                Spacing = new Size(6, 0),
                Padding = new Padding(14, 0, 1, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(new Label { Text = "Joint", VerticalAlignment = VerticalAlignment.Center }, false),
                        new TableCell(_dropJointPins, true)
                    )
                }
            };

            var continuityDotsBlock = new StackLayout
            {
                Spacing = 4,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    new Label { Text = "Continuity dots" },
                    jointDotsRow,
                    new Panel { Padding = new Padding(14, 0, 0, 0), Content = _chkInternalKnotDots }
                }
            };

            _previewContent = new StackLayout
            {
                Padding = new Padding(7),
                Spacing = 5,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    previewDisplayBar,
                    CreateCenteredHairline(),
                    continuityDotsBlock,
                    CreateCenteredHairline(),
                    _chkShowMaxDevCallout,
                    _chkShowControlPolygons
                }
            };

            // 6. TAB 5: UTILITY (reporting, debug log, reset)
            var reportRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 6,
                VerticalContentAlignment = VerticalAlignment.Center,
                Items = { _btnReport, _chkReportToClipboard }
            };

            var resetRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Items = { _btnResetDefaults }
            };

            _utilityContent = new StackLayout
            {
                Padding = new Padding(7),
                Spacing = 5,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    reportRow,
                    _chkDebug,
                    CreateCenteredHairline(),
                    resetRow
                }
            };

            _tabBodies = new Control[] { _analyticContent, _nurbsContent, _jointsContent, _previewContent, _utilityContent };

            // 2-row tab header strip: Row 0 = Analytic | NURBS, Row 1 = Joints | Preview | Utility
            var tabRow0 = new TableLayout
            {
                Spacing = new Size(2, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(_tabButtons[0], true),
                        new TableCell(_tabButtons[1], true)
                    )
                }
            };
            var tabRow1 = new TableLayout
            {
                Spacing = new Size(2, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(_tabButtons[2], true),
                        new TableCell(_tabButtons[3], true),
                        new TableCell(_tabButtons[4], true)
                    )
                }
            };
            _tabButtonGrid = new StackLayout
            {
                Spacing = 2,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items = { tabRow0, tabRow1 }
            };

            _tabContentHost = new Panel
            {
                BackgroundColor = SystemColors.ControlBackground,
                Content = _tabBodies[0]
            };
            _tabContentFrame = new Panel
            {
                BackgroundColor = Colors.Gray,
                Padding = new Padding(1),
                Content = _tabContentHost
            };

            _tabSection = new StackLayout
            {
                Spacing = 2,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items = { _tabButtonGrid, _tabContentFrame }
            };

            UpdateTabHeaders();

            // 7. REPORT HEADER (FIXED ABOVE STRETCHING REPORT BOX)
            _statusRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 6,
                VerticalContentAlignment = VerticalAlignment.Center,
                Items = { _lblProcessedCount, _lblMaxDev }
            };

            _solvingRow = new TableLayout
            {
                Spacing = new Size(6, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(new Panel { Padding = new Padding(0, 4, 0, 4), Content = _progressBar }, true),
                        new TableCell(_btnCancelSolve, false)
                    )
                }
            };

            _solvePendingRow = new TableLayout
            {
                Spacing = new Size(6, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(_lblPendingStatus, true),
                        new TableCell(_btnSolve, false)
                    )
                }
            };

            _statusSlot = new Panel
            {
                Height = 24,
                Content = _statusRow
            };

            _reportHeaderSection = new StackLayout
            {
                Spacing = 3,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    _rblConversionState,
                    CreateCenteredHairline(),
                    _statusSlot
                }
            };

            // 8. STRETCHING REPORT SCROLL AREA (grows vertically with dialog height; hides scrollbar when all rows fit)
            _reportTable = BuildFixedReportTable();
            _reportScrollArea = new Scrollable
            {
                Border = BorderType.Line,
                ExpandContentWidth = true,
                ExpandContentHeight = false,
                MinimumSize = new Size(0, MinReportScrollHeight),
                Content = new Panel { Padding = new Padding(4, 3, 6, 3), Content = _reportTable }
            };

            // 9. BOTTOM PINNED ACTION SECTION (slim: Delete input / Duplicate attributes + OK / Cancel)
            var okCancelRow = new TableLayout
            {
                Spacing = new Size(8, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(_btnOk, true),
                        new TableCell(_btnCancel, true)
                    )
                }
            };

            var outputOptsRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 12,
                VerticalContentAlignment = VerticalAlignment.Center,
                Items = { _chkDeleteInput, _chkDuplicateAttributes }
            };

            _actionSection = new StackLayout
            {
                Spacing = 4,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    outputOptsRow,
                    okCancelRow
                }
            };

            // Root layout: Fixed Top | Fixed 2-Row Tabs | Sep | Fixed Report Header | Stretching Report Box | Fixed Bottom Actions
            Content = new TableLayout
            {
                Spacing = new Size(0, 5),
                Rows =
                {
                    new TableRow(new TableCell(_topSection, true)),
                    new TableRow(new TableCell(_tabSection, true)),
                    new TableRow(new Panel { Height = 1, BackgroundColor = Colors.LightGrey }),
                    new TableRow(new TableCell(_reportHeaderSection, true)),
                    new TableRow(new TableCell(_reportScrollArea, true)) { ScaleHeight = true },
                    new TableRow(new TableCell(_actionSection, true))
                }
            };
        }

        private TableLayout BuildFixedReportTable()
        {
            _reportRows.Clear();
            var table = new TableLayout { Spacing = new Size(8, 1) };

            Font regFont = new Font(SystemFont.Default, 9);
            Font boldFont = new Font(SystemFont.Bold, 9);

            table.Rows.Add(new TableRow(
                new Label { Text = "Type", Font = boldFont },
                new Label { Text = "Init", Font = boldFont, TextAlignment = TextAlignment.Right },
                new Label { Text = "Final", Font = boldFont, TextAlignment = TextAlignment.Right },
                new Label { Text = "Delta", Font = boldFont, TextAlignment = TextAlignment.Right },
                null
            ));

            void AddSectionHeader(string title)
            {
                table.Rows.Add(new TableRow(
                    new Label { Text = title, Font = boldFont },
                    new Label { Text = "" },
                    new Label { Text = "" },
                    new Label { Text = "" },
                    null
                ));
            }

            void AddDataRow(string name, int indentLevel)
            {
                string prefix = new string(' ', indentLevel * 2);
                var w = new ReportRowWidgets
                {
                    Name = new Label { Text = prefix + name, Font = regFont, TextColor = Colors.Gray },
                    Init = new Label { Text = "0", Font = regFont, TextAlignment = TextAlignment.Right, TextColor = Colors.Gray },
                    Final = new Label { Text = "0", Font = regFont, TextAlignment = TextAlignment.Right, TextColor = Colors.Gray },
                    Delta = new Label { Text = "0", Font = regFont, TextAlignment = TextAlignment.Right, TextColor = Colors.Gray }
                };
                _reportRows.Add(w);
                table.Rows.Add(new TableRow(w.Name, w.Init, w.Final, w.Delta, null));
            }

            // Indices 0..6: Top-level objects
            AddSectionHeader("Top-level objects");
            AddDataRow("Lines", 1);
            AddDataRow("Polylines", 1);
            AddDataRow("Segments", 2);
            AddDataRow("Arcs", 1);
            AddDataRow("NURBS curves", 1);
            AddDataRow("Beziers", 2);
            AddDataRow("Polycurves", 1);

            // Indices 7..13: Polycurve segments
            AddSectionHeader("Polycurve segments");
            AddDataRow("Total segments", 1);
            AddDataRow("Lines", 1);
            AddDataRow("Polylines", 1);
            AddDataRow("Segments", 2);
            AddDataRow("Arcs", 1);
            AddDataRow("NURBS curves", 1);
            AddDataRow("Beziers", 2);

            // Indices 14..19: True joint continuity counts (segment joins, closed seams, polyline vertices)
            AddSectionHeader("Joints");
            AddDataRow("Gap", 1);
            AddDataRow("G0", 1);
            AddDataRow("G1", 1);
            AddDataRow("G2", 1);
            AddDataRow("G3+", 1);
            AddDataRow("G∞", 1);

            // Indices 20..24: Internal NURBS knot continuity counts
            AddSectionHeader("Internal knots");
            AddDataRow("G0", 1);
            AddDataRow("G1", 1);
            AddDataRow("G2", 1);
            AddDataRow("G3+", 1);
            AddDataRow("G∞", 1);

            return table;
        }

        private void UpdateFixedReportTable(CurveStats inStats, CurveStats outStats, JointStats inJ, JointStats outJ)
        {
            if (inStats == null || outStats == null || inJ == null || outJ == null) return;

            int[] initVals =
            {
                inStats.TopLines,
                inStats.TopPolylines,
                inStats.TopPolylineSegments,
                inStats.TopArcs,
                inStats.TopNurbs + inStats.TopBeziers,
                inStats.TopBeziers,
                inStats.TopPolyCurves,

                inStats.PcSgTotal,
                inStats.PcSgLines,
                inStats.PcSgPolylines,
                inStats.PcSgPolylineSegments,
                inStats.PcSgArcs,
                inStats.PcSgNurbs + inStats.PcSgBeziers,
                inStats.PcSgBeziers,

                inJ.Gap,
                inJ.G0,
                inJ.G1,
                inJ.G2,
                inJ.G3Plus,
                inJ.GInf,

                inJ.KnotG0,
                inJ.KnotG1,
                inJ.KnotG2,
                inJ.KnotG3Plus,
                inJ.KnotGInf
            };

            int[] finalVals =
            {
                outStats.TopLines,
                outStats.TopPolylines,
                outStats.TopPolylineSegments,
                outStats.TopArcs,
                outStats.TopNurbs + outStats.TopBeziers,
                outStats.TopBeziers,
                outStats.TopPolyCurves,

                outStats.PcSgTotal,
                outStats.PcSgLines,
                outStats.PcSgPolylines,
                outStats.PcSgPolylineSegments,
                outStats.PcSgArcs,
                outStats.PcSgNurbs + outStats.PcSgBeziers,
                outStats.PcSgBeziers,

                outJ.Gap,
                outJ.G0,
                outJ.G1,
                outJ.G2,
                outJ.G3Plus,
                outJ.GInf,

                outJ.KnotG0,
                outJ.KnotG1,
                outJ.KnotG2,
                outJ.KnotG3Plus,
                outJ.KnotGInf
            };

            for (int i = 0; i < _reportRows.Count && i < initVals.Length; i++)
            {
                int v0 = initVals[i];
                int v1 = finalVals[i];
                int delta = v1 - v0;
                string deltaStr = delta > 0 ? $"+{delta}" : delta.ToString();

                bool isEmpty = (v0 == 0 && v1 == 0);
                Color rowColor = isEmpty ? Colors.Gray : SystemColors.ControlText;

                var w = _reportRows[i];
                w.Name.TextColor = rowColor;
                w.Init.Text = v0.ToString();
                w.Init.TextColor = rowColor;
                w.Final.Text = v1.ToString();
                w.Final.TextColor = rowColor;
                w.Delta.Text = deltaStr;
                w.Delta.TextColor = rowColor;
            }
        }

        private void DimReportTablePending()
        {
            foreach (var w in _reportRows)
            {
                w.Name.TextColor = Colors.Gray;
                w.Init.TextColor = Colors.Gray;
                w.Final.TextColor = Colors.Gray;
                w.Delta.TextColor = Colors.Gray;
            }
        }

        private void UpdateTabHeaders()
        {
            if (_tabButtons == null || _tabButtons.Length < 5) return;

            int analyticCount = 0;
            if (_chkSpansToLines.Checked == true) analyticCount++;
            if (_chkSpansToArcs.Checked == true) analyticCount++;
            if (_chkPolylineOutput.Checked == true) analyticCount++;
            _tabButtons[0].Text = $"Analytic ({analyticCount}/3)";

            int nurbsCount = 0;
            if (_chkSpansToBeziers.Checked == true) nurbsCount++;
            if (_chkMakeUniform.Checked == true) nurbsCount++;
            if (_dropKnotSplit.SelectedIndex > 0) nurbsCount++;
            _tabButtons[1].Text = $"NURBS ({nurbsCount}/3)";

            if (_chkSmoothJoints.Checked == true)
            {
                string modeTag = _dropSmoothMode.SelectedIndex == 0 ? "G1"
                    : _dropSmoothMode.SelectedIndex == 1 ? "G2/1"
                    : _dropSmoothMode.SelectedIndex == 2 ? "G2"
                    : _dropSmoothMode.SelectedIndex == 3 ? "G3/2/1"
                    : "G3";
                _tabButtons[2].Text = $"Joints ({modeTag})";
            }
            else
            {
                _tabButtons[2].Text = "Joints (Off)";
            }

            _tabButtons[3].Text = "Preview";
            _tabButtons[4].Text = "Utility";
        }

        private int GetPriorityBudgetPct()
        {
            if (_numPriorityBudgetPct != null)
            {
                int v = (int)Math.Round(_numPriorityBudgetPct.Value);
                return Math.Max(5, Math.Min(95, v));
            }
            return Math.Max(5, Math.Min(95, SimplifyCrvOptions.PriorityBudgetPct));
        }

        private bool IsBudgetShareActive()
        {
            bool hasBezTargets = (_chkBezierMatchInputDeg?.Checked ?? false) ||
                                 (_chkBezierDegrees != null && Array.Exists(_chkBezierDegrees, c => c.Checked == true));
            bool hasUniTargets = _chkUniformDegrees != null && Array.Exists(_chkUniformDegrees, c => c.Checked == true);
            bool hasDistTolConv = (_chkSpansToArcs.Checked ?? false) ||
                                  ((_chkSpansToBeziers.Checked ?? false) && hasBezTargets) ||
                                  ((_chkMakeUniform.Checked ?? false) && hasUniTargets);
            return (_chkSmoothJoints.Checked ?? false) && hasDistTolConv;
        }

        private int GetPreviewThickness()
        {
            if (int.TryParse(_txtPreviewThk.Text, out int v) && v >= 1 && v <= 100)
                return v;
            return SimplifyCrvOptions.PreviewThickness;
        }

        private void OnPreviewThkChanged(object sender, EventArgs e)
        {
            if (_isUpdatingTextProgrammatically) return;
            if (int.TryParse(_txtPreviewThk.Text, out int val) && val >= 1 && val <= 100)
            {
                _txtPreviewThk.BackgroundColor = Colors.White;
                SimplifyCrvOptions.PreviewThickness = val;
                SyncConduitSettings();
                RhinoDoc.ActiveDoc?.Views.Redraw();
            }
            else
            {
                _txtPreviewThk.BackgroundColor = Colors.LightPink;
            }
        }

        private void OnToleranceTextChanged(object sender, EventArgs e)
        {
            if (_isUpdatingTextProgrammatically || _isClosingOrClosed) return;

            _solveDelayTimer?.Stop();
            if (_isUpdatingPreview)
            {
                _abortPreviewForTyping = true;
                _restartPreviewRequested = false;
            }

            _previewPending = true;
            _btnOk.Enabled = false;

            _statusSlot.Content = _statusRow;
            _lblProcessedCount.Text = "Waiting for input...";
            _lblMaxDev.Text = "";
            DimReportTablePending();

            _typingTimer.Stop();
            _typingTimer.Start();
        }

        private double GetEffectiveTolerance(TextBox tb, string initialFormattedText, double exactOptionValue)
        {
            if (tb.Text == initialFormattedText) return exactOptionValue;
            return double.Parse(tb.Text);
        }

        private void OnTypingTimerElapsed(object sender, EventArgs e)
        {
            _typingTimer.Stop();

            Application.Instance.AsyncInvoke(() =>
            {
                bool allValid = true;
                _isUpdatingTextProgrammatically = true;
                int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;

                bool ProcessExactBox(TextBox tb, ref string initText, ref double backingVal, double defaultVal)
                {
                    if (!double.TryParse(tb.Text, out double val))
                    {
                        tb.BackgroundColor = Colors.LightPink;
                        return false;
                    }

                    bool changed = false;

                    if (val < 0.0)
                    {
                        val = defaultVal;
                        changed = true;
                    }
                    else if (val < RhinoMath.ZeroTolerance)
                    {
                        val = RhinoMath.ZeroTolerance;
                        changed = true;
                    }

                    if (changed)
                    {
                        backingVal = val;
                        initText = FormatUtils.FormatForInput(val, prec);
                        tb.Text = initText;
                        tb.CaretIndex = 0;
                    }

                    tb.BackgroundColor = Colors.White;
                    return true;
                }

                bool ProcessSimpleBox(TextBox tb, double defaultVal)
                {
                    if (!double.TryParse(tb.Text, out double val))
                    {
                        tb.BackgroundColor = Colors.LightPink;
                        return false;
                    }

                    bool changed = false;

                    if (val < 0.0)
                    {
                        val = defaultVal;
                        changed = true;
                    }
                    else if (val < RhinoMath.ZeroTolerance)
                    {
                        val = RhinoMath.ZeroTolerance;
                        changed = true;
                    }

                    if (changed)
                    {
                        tb.Text = val.ToString("G");
                        tb.CaretIndex = 0;
                    }

                    tb.BackgroundColor = Colors.White;
                    return true;
                }

                double distOpt = SimplifyCrvOptions.DistanceTolerance;
                double lineOpt = SimplifyCrvOptions.LineDistanceTolerance;
                double arcBulgeOpt = SimplifyCrvOptions.ArcBulgeTolerance;
                double minSegOpt = SimplifyCrvOptions.MinSegmentLength;

                allValid &= ProcessExactBox(_txtDistTol, ref _initDistTolText, ref distOpt, SimplifyCrvOptions.GetDefaultDistTol());
                allValid &= ProcessSimpleBox(_txtMinKinkAngle, 5.0);
                allValid &= ProcessExactBox(_txtLineDistTol, ref _initLineDistTolText, ref lineOpt, SimplifyCrvOptions.GetDefaultLineTol());
                allValid &= ProcessExactBox(_txtArcBulgeTol, ref _initArcBulgeTolText, ref arcBulgeOpt, SimplifyCrvOptions.GetDefaultArcBulgeTol());
                allValid &= ProcessExactBox(_txtMinSegLen, ref _initMinSegLenText, ref minSegOpt, SimplifyCrvOptions.GetDefaultMinSegLength());

                SimplifyCrvOptions.DistanceTolerance = distOpt;
                SimplifyCrvOptions.LineDistanceTolerance = lineOpt;
                SimplifyCrvOptions.ArcBulgeTolerance = arcBulgeOpt;
                SimplifyCrvOptions.MinSegmentLength = minSegOpt;

                _isUpdatingTextProgrammatically = false;

                if (allValid)
                {
                    SchedulePreview(true);
                }
                else
                {
                    SetPreviewRequired("Invalid tolerance.", canSolve: false);
                }
            });
        }

        private bool ValidateTolerances()
        {
            return double.TryParse(_txtDistTol.Text, out _) &&
                   double.TryParse(_txtMinKinkAngle.Text, out _) &&
                   double.TryParse(_txtLineDistTol.Text, out _) &&
                   double.TryParse(_txtArcBulgeTol.Text, out _) &&
                   double.TryParse(_txtMinSegLen.Text, out _);
        }

        private void UpdateControlEnableStates()
        {
            bool globalEnabled = _rblConversionState.SelectedKey == "On";

            bool hasTypeConversion = (_chkSpansToLines.Checked ?? false) ||
                                     (_chkSpansToArcs.Checked ?? false) ||
                                     (_chkSpansToBeziers.Checked ?? false) ||
                                     (_chkMakeUniform.Checked ?? false);

            _txtDistTol.Enabled = globalEnabled;
            _txtMinSegLen.Enabled = globalEnabled;
            _txtMinKinkAngle.Enabled = globalEnabled;
            _dropPriority.Enabled = globalEnabled && hasTypeConversion;

            bool budgetActive = globalEnabled && IsBudgetShareActive();
            if (_numPriorityBudgetPct != null) _numPriorityBudgetPct.Enabled = budgetActive;
            if (_lblPriorityBudgetPct != null) _lblPriorityBudgetPct.Enabled = budgetActive;

            _chkSpansToLines.Enabled = globalEnabled;
            _chkSpansToArcs.Enabled = globalEnabled;
            _chkSpansToBeziers.Enabled = globalEnabled;
            _chkMakeUniform.Enabled = globalEnabled;
            _dropKnotSplit.Enabled = globalEnabled;
            _chkSmoothJoints.Enabled = globalEnabled;
            _chkPolylineOutput.Enabled = globalEnabled;
            _chkAbsorbMicroSegs.Enabled = globalEnabled;

            _txtLineDistTol.Enabled = globalEnabled && (_chkSpansToLines.Checked ?? false);
            _txtArcBulgeTol.Enabled = globalEnabled && (_chkSpansToArcs.Checked ?? false);

            bool bezEnabled = globalEnabled && (_chkSpansToBeziers.Checked ?? false);
            if (_chkBezierMatchInputDeg != null)
                _chkBezierMatchInputDeg.Enabled = bezEnabled;

            bool bezDegListEnabled = bezEnabled && !(_chkBezierMatchInputDeg?.Checked ?? false);
            if (_chkBezierDegrees != null)
            {
                foreach (var chk in _chkBezierDegrees) chk.Enabled = bezDegListEnabled;
            }

            bool uniformEnabled = globalEnabled && (_chkMakeUniform.Checked ?? false);
            if (_chkUniformDegrees != null)
            {
                foreach (var chk in _chkUniformDegrees) chk.Enabled = uniformEnabled;
            }
            if (_chkUniformIncreaseSpans != null)
                _chkUniformIncreaseSpans.Enabled = uniformEnabled;

            bool anyNurbsConversion = bezEnabled || uniformEnabled;
            if (_chkConvertToNonrational != null)
                _chkConvertToNonrational.Enabled = anyNurbsConversion;

            bool convNonRat = _chkConvertToNonrational?.Checked ?? true;
            if (_chkPreserveArcShaped != null && _chkPreserveOtherConics != null)
            {
                bool prevSuppress = _isSuppressingOptionEvents;
                _isSuppressingOptionEvents = true;
                try
                {
                    if (!convNonRat)
                    {
                        _chkPreserveArcShaped.Checked = true;
                        _chkPreserveOtherConics.Checked = true;
                    }
                    else
                    {
                        _chkPreserveArcShaped.Checked = _savedPreserveArcShaped;
                        _chkPreserveOtherConics.Checked = _savedPreserveOtherConics;
                    }
                }
                finally
                {
                    _isSuppressingOptionEvents = prevSuppress;
                }

                _chkPreserveArcShaped.Enabled = anyNurbsConversion && convNonRat;
                _chkPreserveOtherConics.Enabled = anyNurbsConversion && convNonRat;
            }

            if (_chkDuplicateAttributes != null)
                _chkDuplicateAttributes.Enabled = !(_chkDeleteInput?.Checked ?? true);

            bool smoothEnabled = globalEnabled && (_chkSmoothJoints.Checked ?? false);
            _dropSmoothMode.Enabled = smoothEnabled;
            _dropSmoothOpenEnds.Enabled = smoothEnabled;
            _dropSmoothLineMode.Enabled = smoothEnabled;
            _dropSmoothArcMode.Enabled = smoothEnabled;
            _dropSmoothNurbsMode.Enabled = smoothEnabled;

            bool canDeformNurbs = smoothEnabled &&
                                  (_dropSmoothNurbsMode.SelectedIndex == 2 ||
                                   _dropSmoothLineMode.SelectedIndex == 2 ||
                                   _dropSmoothArcMode.SelectedIndex == 2);

            _chkSmoothIncrAsNeeded.Enabled = canDeformNurbs;
            bool incrChecked = canDeformNurbs && (_chkSmoothIncrAsNeeded.Checked ?? false);
            _rbSmoothDeg.Enabled = incrChecked;
            _rbSmoothSpan.Enabled = incrChecked;

            _chkSmoothPreventInflections.Enabled = canDeformNurbs;
            _chkSmoothPreserveInternalCont.Enabled = canDeformNurbs;

            bool preserveChecked = canDeformNurbs && (_chkSmoothPreserveInternalCont.Checked ?? false);
            _lblSmoothMaxIntThru.Enabled = preserveChecked;
            _rbSmoothIntG2.Enabled = preserveChecked;
            _rbSmoothIntG3.Enabled = preserveChecked;

            _chkDebug.Enabled = globalEnabled;

            UpdateTabHeaders();
        }

        protected override void OnClosed(EventArgs e)
        {
            _isClosingOrClosed = true;
            _restartPreviewRequested = false;

            if (_typingTimer != null)
            {
                _typingTimer.Stop();
                _typingTimer.Dispose();
            }

            if (_solveDelayTimer != null)
            {
                _solveDelayTimer.Stop();
                _solveDelayTimer.Dispose();
            }

            if (_txtDistTol.Text != _initDistTolText && double.TryParse(_txtDistTol.Text, out double dTol))
                SimplifyCrvOptions.DistanceTolerance = dTol;
            if (_txtLineDistTol.Text != _initLineDistTolText && double.TryParse(_txtLineDistTol.Text, out double lTol))
                SimplifyCrvOptions.LineDistanceTolerance = lTol;
            if (_txtMinSegLen.Text != _initMinSegLenText && double.TryParse(_txtMinSegLen.Text, out double sTol))
                SimplifyCrvOptions.MinSegmentLength = sTol;
            if (_txtArcBulgeTol.Text != _initArcBulgeTolText && double.TryParse(_txtArcBulgeTol.Text, out double abTol))
                SimplifyCrvOptions.ArcBulgeTolerance = abTol;
            if (double.TryParse(_txtMinKinkAngle.Text, out double aTol))
                SimplifyCrvOptions.MinKinkAngle = aTol;

            SimplifyCrvOptions.PriorityMode = Math.Max(0, Math.Min(1, _dropPriority.SelectedIndex));
            SimplifyCrvOptions.PriorityBudgetPct = GetPriorityBudgetPct();

            SimplifyCrvOptions.PreviewThickness = GetPreviewThickness();

            SimplifyCrvOptions.ConvertLines = _chkSpansToLines.Checked ?? false;
            SimplifyCrvOptions.ConvertArcs = _chkSpansToArcs.Checked ?? false;
            SimplifyCrvOptions.ConvertBeziers = _chkSpansToBeziers.Checked ?? false;
            SimplifyCrvOptions.MakeUniform = _chkMakeUniform.Checked ?? false;

            SimplifyCrvOptions.BezierMatchInputDegree = _chkBezierMatchInputDeg.Checked ?? false;
            SimplifyCrvOptions.TargetDegrees.Clear();
            for (int i = 0; i < BezierDegreeValues.Length; i++)
            {
                if (_chkBezierDegrees[i].Checked == true)
                    SimplifyCrvOptions.TargetDegrees.Add(BezierDegreeValues[i]);
            }

            SimplifyCrvOptions.UniformTargetDegrees.Clear();
            for (int i = 0; i < UniformDegreeValues.Length; i++)
            {
                if (_chkUniformDegrees[i].Checked == true)
                    SimplifyCrvOptions.UniformTargetDegrees.Add(UniformDegreeValues[i]);
            }
            SimplifyCrvOptions.UniformIncreaseSpans = _chkUniformIncreaseSpans.Checked ?? true;

            bool closedConvNonRat = _chkConvertToNonrational.Checked ?? true;
            SimplifyCrvOptions.ConvertToNonrational = closedConvNonRat;
            SimplifyCrvOptions.PreserveArcShapedCurves = closedConvNonRat
                ? (_chkPreserveArcShaped.Checked ?? true)
                : _savedPreserveArcShaped;
            SimplifyCrvOptions.PreserveOtherRationalConics = closedConvNonRat
                ? (_chkPreserveOtherConics.Checked ?? true)
                : _savedPreserveOtherConics;

            SimplifyCrvOptions.JointPinMode = Math.Max(0, Math.Min(2, _dropJointPins.SelectedIndex));
            SimplifyCrvOptions.ShowInternalKnotDots = _chkInternalKnotDots.Checked ?? true;
            SimplifyCrvOptions.ShowMaxDevCallout = _chkShowMaxDevCallout.Checked ?? true;
            SimplifyCrvOptions.ShowControlPolygons = _chkShowControlPolygons.Checked ?? true;

            SimplifyCrvOptions.DeleteInput = _chkDeleteInput.Checked ?? true;
            SimplifyCrvOptions.DuplicateAttributes = _chkDuplicateAttributes.Checked ?? true;

            SimplifyCrvOptions.KnotSplitMode = _dropKnotSplit.SelectedIndex;

            SimplifyCrvOptions.SmoothJoints = _chkSmoothJoints.Checked ?? false;
            SimplifyCrvOptions.SmoothJointsMode = _dropSmoothMode.SelectedIndex;
            SimplifyCrvOptions.SmoothLineMode = _dropSmoothLineMode.SelectedIndex;
            SimplifyCrvOptions.SmoothArcMode = _dropSmoothArcMode.SelectedIndex;
            SimplifyCrvOptions.SmoothNurbsMode = _dropSmoothNurbsMode.SelectedIndex;
            SimplifyCrvOptions.SmoothIncrAsNeeded = (_chkSmoothIncrAsNeeded.Checked ?? false)
                ? (_rbSmoothDeg.Checked ? 0 : 1)
                : 2;
            SimplifyCrvOptions.SmoothPreserveOpenEnds = _dropSmoothOpenEnds.SelectedIndex;
            SimplifyCrvOptions.SmoothPreventExtraInflections = _chkSmoothPreventInflections.Checked ?? true;
            SimplifyCrvOptions.SmoothPreserveInternalContinuity = _chkSmoothPreserveInternalCont.Checked ?? true;
            SimplifyCrvOptions.SmoothMaxInternalContinuity = _rbSmoothIntG3.Checked ? 3 : 2;

            SimplifyCrvOptions.MergePolylines = _chkPolylineOutput.Checked ?? false;
            SimplifyCrvOptions.AbsorbMicroSegments = _chkAbsorbMicroSegs.Checked ?? true;

            // Session-only static diagnostics and height state (not persisted to Rhino settings)
            ReportToClipboard = _chkReportToClipboard.Checked ?? true;
            PrintDebugLog = _chkDebug.Checked ?? false;
            if (this.Height >= this.MinimumSize.Height)
                _sessionWindowHeight = this.Height;

            // INVARIANT: Dispose native preview curves on cancel-close so dialog cleanup is self-contained.
            if (Result != true)
            {
                DisposePreviousResults();
            }

            DisposePreviewCache();

            base.OnClosed(e);
        }

        private void OnOptionChanged(object sender, EventArgs e)
        {
            if (_isSuppressingOptionEvents || _isClosingOrClosed) return;
            UpdateControlEnableStates();
            SchedulePreview(true);
        }

        private void OnOverlaySettingChanged(object sender, EventArgs e)
        {
            if (_isSuppressingOptionEvents || _isClosingOrClosed) return;
            SimplifyCrvOptions.JointPinMode = Math.Max(0, Math.Min(2, _dropJointPins.SelectedIndex));
            SimplifyCrvOptions.ShowInternalKnotDots = _chkInternalKnotDots.Checked ?? true;
            SimplifyCrvOptions.ShowMaxDevCallout = _chkShowMaxDevCallout.Checked ?? true;
            SimplifyCrvOptions.ShowControlPolygons = _chkShowControlPolygons.Checked ?? true;
            SyncConduitSettings();
            RhinoDoc.ActiveDoc?.Views.Redraw();
        }

        private void OnMaxDevLabelMouseUp(object sender, MouseEventArgs e)
        {
            if (e.Buttons == MouseButtons.Alternate)
            {
                if (_activeMaxDevCallout.IsValid)
                {
                    CurvePreviewOverlayHelper.ZoomViewportToCallout(RhinoDoc.ActiveDoc, _activeMaxDevCallout, ResultCurves);
                    e.Handled = true;
                }
            }
            else if (e.Buttons == MouseButtons.Primary)
            {
                _chkShowMaxDevCallout.Checked = !(_chkShowMaxDevCallout.Checked ?? true);
                e.Handled = true;
            }
        }

        private void OnResetDefaultsClicked(object sender, EventArgs e)
        {
            _typingTimer.Stop();
            SimplifyCrvOptions.ResetToDefaults(RhinoDoc.ActiveDoc);

            int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;

            _isUpdatingTextProgrammatically = true;
            _isSuppressingOptionEvents = true;
            try
            {
                _initDistTolText = FormatUtils.FormatForInput(SimplifyCrvOptions.DistanceTolerance, prec);
                _initMinSegLenText = FormatUtils.FormatForInput(SimplifyCrvOptions.MinSegmentLength, prec);
                _initLineDistTolText = FormatUtils.FormatForInput(SimplifyCrvOptions.LineDistanceTolerance, prec);
                _initArcBulgeTolText = FormatUtils.FormatForInput(SimplifyCrvOptions.ArcBulgeTolerance, prec);

                _txtDistTol.Text = _initDistTolText;
                _txtDistTol.BackgroundColor = Colors.White;
                _txtMinSegLen.Text = _initMinSegLenText;
                _txtMinSegLen.BackgroundColor = Colors.White;
                _txtMinKinkAngle.Text = SimplifyCrvOptions.MinKinkAngle.ToString("G");
                _txtMinKinkAngle.BackgroundColor = Colors.White;
                _txtLineDistTol.Text = _initLineDistTolText;
                _txtLineDistTol.BackgroundColor = Colors.White;
                _txtArcBulgeTol.Text = _initArcBulgeTolText;
                _txtArcBulgeTol.BackgroundColor = Colors.White;

                _dropPriority.SelectedIndex = Math.Max(0, Math.Min(1, SimplifyCrvOptions.PriorityMode));
                _numPriorityBudgetPct.Value = Math.Max(5, Math.Min(95, SimplifyCrvOptions.PriorityBudgetPct));
                _rblConversionState.SelectedKey = "On";

                _chkSpansToLines.Checked = SimplifyCrvOptions.ConvertLines;
                _chkSpansToArcs.Checked = SimplifyCrvOptions.ConvertArcs;
                _chkPolylineOutput.Checked = SimplifyCrvOptions.MergePolylines;
                _chkAbsorbMicroSegs.Checked = SimplifyCrvOptions.AbsorbMicroSegments;

                _chkSpansToBeziers.Checked = SimplifyCrvOptions.ConvertBeziers;
                _chkBezierMatchInputDeg.Checked = SimplifyCrvOptions.BezierMatchInputDegree;
                for (int i = 0; i < BezierDegreeValues.Length; i++)
                    _chkBezierDegrees[i].Checked = SimplifyCrvOptions.TargetDegrees.Contains(BezierDegreeValues[i]);

                _chkMakeUniform.Checked = SimplifyCrvOptions.MakeUniform;
                for (int i = 0; i < UniformDegreeValues.Length; i++)
                    _chkUniformDegrees[i].Checked = SimplifyCrvOptions.UniformTargetDegrees.Contains(UniformDegreeValues[i]);
                _chkUniformIncreaseSpans.Checked = SimplifyCrvOptions.UniformIncreaseSpans;

                _dropKnotSplit.SelectedIndex = Math.Max(0, Math.Min(2, SimplifyCrvOptions.KnotSplitMode));
                _savedPreserveArcShaped = SimplifyCrvOptions.PreserveArcShapedCurves;
                _savedPreserveOtherConics = SimplifyCrvOptions.PreserveOtherRationalConics;
                _chkConvertToNonrational.Checked = SimplifyCrvOptions.ConvertToNonrational;
                _chkPreserveArcShaped.Checked = SimplifyCrvOptions.PreserveArcShapedCurves;
                _chkPreserveOtherConics.Checked = SimplifyCrvOptions.PreserveOtherRationalConics;

                _dropJointPins.SelectedIndex = Math.Max(0, Math.Min(2, SimplifyCrvOptions.JointPinMode));
                _chkInternalKnotDots.Checked = SimplifyCrvOptions.ShowInternalKnotDots;
                _chkShowMaxDevCallout.Checked = SimplifyCrvOptions.ShowMaxDevCallout;
                _chkShowControlPolygons.Checked = SimplifyCrvOptions.ShowControlPolygons;

                _chkSmoothJoints.Checked = SimplifyCrvOptions.SmoothJoints;
                _dropSmoothMode.SelectedIndex = Math.Max(0, Math.Min(4, SimplifyCrvOptions.SmoothJointsMode));
                _dropSmoothOpenEnds.SelectedIndex = Math.Max(0, Math.Min(4, SimplifyCrvOptions.SmoothPreserveOpenEnds));
                _dropSmoothLineMode.SelectedIndex = Math.Max(0, Math.Min(2, SimplifyCrvOptions.SmoothLineMode));
                _dropSmoothArcMode.SelectedIndex = Math.Max(0, Math.Min(2, SimplifyCrvOptions.SmoothArcMode));
                _dropSmoothNurbsMode.SelectedIndex = Math.Max(0, Math.Min(2, SimplifyCrvOptions.SmoothNurbsMode));

                _chkSmoothIncrAsNeeded.Checked = SimplifyCrvOptions.SmoothIncrAsNeeded != 2;
                if (SimplifyCrvOptions.SmoothIncrAsNeeded == 1) _rbSmoothSpan.Checked = true;
                else _rbSmoothDeg.Checked = true;

                _chkSmoothPreventInflections.Checked = SimplifyCrvOptions.SmoothPreventExtraInflections;
                _chkSmoothPreserveInternalCont.Checked = SimplifyCrvOptions.SmoothPreserveInternalContinuity;
                if (SimplifyCrvOptions.SmoothMaxInternalContinuity == 3) _rbSmoothIntG3.Checked = true;
                else _rbSmoothIntG2.Checked = true;

                _txtPreviewThk.Text = SimplifyCrvOptions.PreviewThickness.ToString();
                _txtPreviewThk.BackgroundColor = Colors.White;

                _chkDeleteInput.Checked = SimplifyCrvOptions.DeleteInput;
                _chkDuplicateAttributes.Checked = SimplifyCrvOptions.DuplicateAttributes;
            }
            finally
            {
                _isSuppressingOptionEvents = false;
                _isUpdatingTextProgrammatically = false;
            }

            UpdateControlEnableStates();
            SyncConduitSettings();
            SchedulePreview(true);
        }

        private void OnReportClicked(object sender, EventArgs e)
        {
            string report = BuildDiagnosticReport();
            RhinoApp.WriteLine(report);

            if (_chkReportToClipboard.Checked == true)
            {
                try
                {
                    using (var cb = new Clipboard())
                    {
                        cb.Text = report;
                    }
                    RhinoApp.WriteLine("[Report copied to Clipboard.]");
                }
                catch (Exception ex)
                {
                    RhinoApp.WriteLine($"[Warn] Could not copy report to Clipboard: {ex.Message}");
                }
            }
        }

        private string BuildDiagnosticReport()
        {
            var doc = RhinoDoc.ActiveDoc;
            double docAbsTol = doc != null ? doc.ModelAbsoluteTolerance : 0.001;
            double docAngTol = doc != null ? doc.ModelAngleToleranceDegrees : 1.0;
            string units = doc != null ? doc.ModelUnitSystem.ToString() : "Unknown";
            int prec = doc != null ? doc.ModelDistanceDisplayPrecision : 4;

            var bezDegs = new List<string>();
            for (int i = 0; i < BezierDegreeValues.Length; i++)
            {
                if (_chkBezierDegrees[i].Checked == true) bezDegs.Add(BezierDegreeValues[i].ToString());
            }

            var uniDegs = new List<string>();
            for (int i = 0; i < UniformDegreeValues.Length; i++)
            {
                if (_chkUniformDegrees[i].Checked == true) uniDegs.Add(UniformDegreeValues[i].ToString());
            }

            string[] knotSplitNames = { "DoNotSplit", "Kinks", "KinksAndCurvBreaks" };
            string[] smoothModeNames = { "G1Only", "G2wG1Fallback", "G2Only", "G3wFallback", "G3Only" };
            string[] lineModeNames = { "Lock", "KeepAsLine", "ConvertToNURBS" };
            string[] arcModeNames = { "Lock", "KeepAsArc", "ConvertToNURBS" };
            string[] nurbsModeNames = { "Lock", "ExtendTrim", "Deform" };
            string[] openEndNames = { "None", "Position", "Tangency", "Curvature", "G3" };

            int incrIdx = (_chkSmoothIncrAsNeeded.Checked ?? false) ? (_rbSmoothDeg.Checked ? 0 : 1) : 2;
            string[] incrNames = { "Deg", "SpanCount", "None" };

            var sb = new StringBuilder();
            sb.AppendLine("=== CADacombs ccSimplifyCrv Report (v0.2.12-alpha) ===");
            sb.AppendLine($"Doc      : AbsTol={docAbsTol:G} | AngleTol={docAngTol:G} deg | Units={units} | InputCurves={_inputCurves.Count}");
            string priorityName = _dropPriority.SelectedIndex == 1 ? "JointContinuity" : "SimplerCurveTypes";
            string budgetDesc = IsBudgetShareActive() ? $"{GetPriorityBudgetPct()}%" : "100%";
            string bezTargetDesc = (_chkBezierMatchInputDeg.Checked == true) ? "MatchInput" : $"[{string.Join(",", bezDegs)}]";
            sb.AppendLine($"Global   : Mode={(_rblConversionState.SelectedKey == "On" ? "Apply" : "Original")} | MaxDistDev={_txtDistTol.Text} | MinSegLen={_txtMinSegLen.Text} (AbsorbExisting={OnOff(_chkAbsorbMicroSegs)}) | MinKink={_txtMinKinkAngle.Text} deg | Priority={priorityName} ({budgetDesc}) | DeleteInput={OnOff(_chkDeleteInput)} (DupAttr={OnOff(_chkDuplicateAttributes)})");
            sb.AppendLine($"Analytic : Lines={OnOff(_chkSpansToLines)} (Tol={_txtLineDistTol.Text}) | Arcs={OnOff(_chkSpansToArcs)} (MinBulge={_txtArcBulgeTol.Text}) | MergePolylines={OnOff(_chkPolylineOutput)}");
            sb.AppendLine($"NURBS    : Beziers={OnOff(_chkSpansToBeziers)} {bezTargetDesc} | MakeUniform={OnOff(_chkMakeUniform)} [{string.Join(",", uniDegs)}] (IncrSpans={OnOff(_chkUniformIncreaseSpans)}) | KnotSplit={SafeName(knotSplitNames, _dropKnotSplit.SelectedIndex)}");
            sb.AppendLine($"           ConvertToNonRational={OnOff(_chkConvertToNonrational)} | PreserveArcShaped={OnOff(_chkPreserveArcShaped)} | PreserveOtherConics={OnOff(_chkPreserveOtherConics)}");
            sb.AppendLine($"Joints   : Smooth={OnOff(_chkSmoothJoints)} ({SafeName(smoothModeNames, _dropSmoothMode.SelectedIndex)}) | OpenEnds={SafeName(openEndNames, _dropSmoothOpenEnds.SelectedIndex)}");
            sb.AppendLine($"           Lines={SafeName(lineModeNames, _dropSmoothLineMode.SelectedIndex)} | Arcs={SafeName(arcModeNames, _dropSmoothArcMode.SelectedIndex)} | NURBS={SafeName(nurbsModeNames, _dropSmoothNurbsMode.SelectedIndex)} | Incr={incrNames[incrIdx]}");
            sb.AppendLine($"           RejectInflections={OnOff(_chkSmoothPreventInflections)} | PreserveKnotCont={OnOff(_chkSmoothPreserveInternalCont)} (thru {(_rbSmoothIntG3.Checked ? "G3" : "G2")})");
            string[] pinModeNames = { "All", "UnmetFallback", "Off" };
            sb.AppendLine($"Preview  : Thk={GetPreviewThickness()} | ContinuityDots=Joint:{SafeName(pinModeNames, _dropJointPins.SelectedIndex)},InternalKnots:{OnOff(_chkInternalKnotDots)} | MaxDevCallout={OnOff(_chkShowMaxDevCallout)} | CtrlPolygons={OnOff(_chkShowControlPolygons)}");
            sb.AppendLine($"Utility  : Clipboard={OnOff(_chkReportToClipboard)} | DebugLog={OnOff(_chkDebug)}");
            string maxLocNote = _activeMaxDevCallout.IsValid
                ? $" | MaxDevAt=Crv#{_activeMaxDevCallout.CurveIndex + 1} ({_activeMaxDevCallout.PreviewPoint.X:F3},{_activeMaxDevCallout.PreviewPoint.Y:F3},{_activeMaxDevCallout.PreviewPoint.Z:F3})"
                : string.Empty;
            sb.AppendLine($"Results  : PreviewPending={_previewPending} | Processed={_lastProcessedCount}/{_inputCurves.Count} | HasChanges={HasChanges} | MaxDev={FormatUtils.FormatForReport(MaxDeviation, prec)} ({MaxDeviation:E3}){maxLocNote}");

            if (_lastInStats != null && _lastOutStats != null)
            {
                var topParts = new List<string>();
                AppendDelta(topParts, "Lines", _lastInStats.TopLines, _lastOutStats.TopLines);
                AppendDelta(topParts, "Polylines", _lastInStats.TopPolylines, _lastOutStats.TopPolylines);
                AppendDelta(topParts, "Arcs", _lastInStats.TopArcs, _lastOutStats.TopArcs);
                AppendDelta(topParts, "NURBS", _lastInStats.TopNurbs + _lastInStats.TopBeziers, _lastOutStats.TopNurbs + _lastOutStats.TopBeziers);
                AppendDelta(topParts, "Beziers", _lastInStats.TopBeziers, _lastOutStats.TopBeziers);
                AppendDelta(topParts, "PolyCurves", _lastInStats.TopPolyCurves, _lastOutStats.TopPolyCurves);
                sb.AppendLine($"  Top    : {string.Join(", ", topParts)}");

                if (_lastInStats.PcSgTotal > 0 || _lastOutStats.PcSgTotal > 0)
                {
                    var segParts = new List<string>();
                    AppendDelta(segParts, "Total", _lastInStats.PcSgTotal, _lastOutStats.PcSgTotal);
                    AppendDelta(segParts, "Lines", _lastInStats.PcSgLines, _lastOutStats.PcSgLines);
                    AppendDelta(segParts, "Polylines", _lastInStats.PcSgPolylines, _lastOutStats.PcSgPolylines);
                    AppendDelta(segParts, "Arcs", _lastInStats.PcSgArcs, _lastOutStats.PcSgArcs);
                    AppendDelta(segParts, "NURBS", _lastInStats.PcSgNurbs + _lastInStats.PcSgBeziers, _lastOutStats.PcSgNurbs + _lastOutStats.PcSgBeziers);
                    AppendDelta(segParts, "Beziers", _lastInStats.PcSgBeziers, _lastOutStats.PcSgBeziers);
                    sb.AppendLine($"  Segs   : {string.Join(", ", segParts)}");
                }
            }

            if (_lastInJoints != null && _lastOutJoints != null)
            {
                sb.AppendLine($"  Joints : {JointStats.FormatDeltaSummary(_lastInJoints, _lastOutJoints)}");
                string knotSummary = JointStats.FormatInternalKnotDeltaSummary(_lastInJoints, _lastOutJoints);
                if (!string.IsNullOrEmpty(knotSummary))
                    sb.AppendLine($"  Knots  : {knotSummary}");
            }

            sb.Append("======================================================");
            return sb.ToString();
        }

        private static string OnOff(CheckBox chk) => (chk.Checked ?? false) ? "On" : "Off";

        private static string SafeName(string[] arr, int idx) =>
            (idx >= 0 && idx < arr.Length) ? arr[idx] : idx.ToString();

        private static void AppendDelta(List<string> list, string label, int a, int b)
        {
            if (a == 0 && b == 0) return;
            int d = b - a;
            string ds = d > 0 ? $"+{d}" : d.ToString();
            list.Add($"{label} {a}->{b} ({ds})");
        }

        private void DisposePreviousResults()
        {
            _conduit.PreviewCurves = null;
            ApplyConduitCallout(MaxDevCalloutInfo.None, 0.0);
            if (ResultCurves != null)
            {
                foreach (var c in ResultCurves)
                {
                    if (c != null && !_inputCurves.Contains(c))
                        c.Dispose();
                }
                ResultCurves.Clear();
            }
        }

        private void SetPreviewRequired(string message, bool canSolve = true)
        {
            _previewPending = true;
            _btnOk.Enabled = false;
            ApplyConduitCallout(MaxDevCalloutInfo.None, 0.0);

            _lblPendingStatus.Text = message;
            _btnSolve.Enabled = canSolve;
            _statusSlot.Content = _solvePendingRow;
            DimReportTablePending();
        }

        private void ClearPreviewPending(int processedCount, double maxDev, double solveTimeSeconds = -1.0)
        {
            _previewPending = false;

            int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;
            _statusSlot.Content = _statusRow;
            if (solveTimeSeconds >= 0.0)
            {
                string timeText = solveTimeSeconds < 0.05
                    ? "<0.1"
                    : solveTimeSeconds.ToString("F1", CultureInfo.InvariantCulture);
                _lblProcessedCount.Text = $"Processed {processedCount} curve(s) in {timeText} s.";
            }
            else
            {
                _lblProcessedCount.Text = $"Processed {processedCount} curve(s).";
            }
            _lblMaxDev.Text = $"Max dev: {FormatUtils.FormatForReport(maxDev, prec)}";
        }

        private void EnsureBaselineStats()
        {
            if (_baselineInStats == null)
                _baselineInStats = CurveStats.Analyze(_inputCurves);
            if (_baselineInJoints == null)
                _baselineInJoints = JointStats.Analyze(_inputCurves);
        }

        private static List<Curve> CloneCurveList(IList<Curve> source)
        {
            var clones = new List<Curve>(source?.Count ?? 0);
            if (source == null) return clones;
            for (int i = 0; i < source.Count; i++)
                clones.Add(source[i]?.DuplicateCurve());
            return clones;
        }

        private void TouchCacheKey(string key)
        {
            var node = _previewCacheOrder.Find(key);
            if (node != null)
            {
                _previewCacheOrder.Remove(node);
                _previewCacheOrder.AddLast(node);
            }
        }

        private void StoreInPreviewCache(string key, PreviewCacheEntry entry)
        {
            if (_previewCache.TryGetValue(key, out var existing))
            {
                if (!ReferenceEquals(existing, entry))
                    existing.Dispose();
                _previewCache[key] = entry;
                TouchCacheKey(key);
                return;
            }

            while (_previewCache.Count >= MaxPreviewCacheEntries && _previewCacheOrder.First != null)
            {
                string oldestKey = _previewCacheOrder.First.Value;
                if (oldestKey == OriginalCacheKey && _previewCacheOrder.First.Next != null)
                    oldestKey = _previewCacheOrder.First.Next.Value;

                _previewCacheOrder.Remove(oldestKey);
                if (_previewCache.TryGetValue(oldestKey, out var evicted))
                {
                    evicted.Dispose();
                    _previewCache.Remove(oldestKey);
                }
            }

            _previewCache[key] = entry;
            _previewCacheOrder.AddLast(key);
        }

        private void DisposePreviewCache()
        {
            foreach (var kvp in _previewCache)
                kvp.Value?.Dispose();
            _previewCache.Clear();
            _previewCacheOrder.Clear();
            _activeCacheKey = null;
        }

        private string BuildPreviewCacheKey()
        {
            if (_rblConversionState.SelectedKey == "Off" || !AnyOptionChecked)
                return OriginalCacheKey;

            var inv = CultureInfo.InvariantCulture;
            double distTol = GetEffectiveTolerance(_txtDistTol, _initDistTolText, SimplifyCrvOptions.DistanceTolerance);
            double minSegLen = GetEffectiveTolerance(_txtMinSegLen, _initMinSegLenText, SimplifyCrvOptions.MinSegmentLength);
            double minKink = double.Parse(_txtMinKinkAngle.Text);
            bool hasTypeConversion = (_chkSpansToLines.Checked == true) ||
                                     (_chkSpansToArcs.Checked == true) ||
                                     (_chkSpansToBeziers.Checked == true) ||
                                     (_chkMakeUniform.Checked == true);

            var sb = new StringBuilder(160);
            sb.Append("D:").Append(distTol.ToString("R", inv));
            sb.Append("|M:").Append(minSegLen.ToString("R", inv));
            sb.Append("|MK:").Append(minKink.ToString("R", inv));
            sb.Append("|PR:").Append(hasTypeConversion ? _dropPriority.SelectedIndex.ToString(inv) : "na");
            sb.Append("|PB:").Append(IsBudgetShareActive() ? GetPriorityBudgetPct().ToString(inv) : "na");

            if (_chkSpansToLines.Checked == true)
            {
                double lineTol = GetEffectiveTolerance(_txtLineDistTol, _initLineDistTolText, SimplifyCrvOptions.LineDistanceTolerance);
                sb.Append("|L:").Append(lineTol.ToString("R", inv));
            }
            else
            {
                sb.Append("|L:off");
            }

            if (_chkSpansToArcs.Checked == true)
            {
                double arcBulgeTol = GetEffectiveTolerance(_txtArcBulgeTol, _initArcBulgeTolText, SimplifyCrvOptions.ArcBulgeTolerance);
                sb.Append("|A:").Append(arcBulgeTol.ToString("R", inv));
            }
            else
            {
                sb.Append("|A:off");
            }

            sb.Append("|P:").Append(_chkPolylineOutput.Checked == true ? '1' : '0');
            sb.Append("|AM:").Append(_chkAbsorbMicroSegs.Checked == true ? '1' : '0');

            if (_chkSpansToBeziers.Checked == true)
            {
                if (_chkBezierMatchInputDeg.Checked == true)
                {
                    sb.Append("|B:match");
                }
                else
                {
                    sb.Append("|B:");
                    for (int i = 0; i < BezierDegreeValues.Length; i++)
                    {
                        if (_chkBezierDegrees[i].Checked == true)
                            sb.Append(BezierDegreeValues[i]).Append(',');
                    }
                }
            }
            else
            {
                sb.Append("|B:off");
            }

            if (_chkMakeUniform.Checked == true)
            {
                sb.Append("|U:").Append(_chkUniformIncreaseSpans.Checked == true ? "inc:" : "fix:");
                for (int i = 0; i < UniformDegreeValues.Length; i++)
                {
                    if (_chkUniformDegrees[i].Checked == true)
                        sb.Append(UniformDegreeValues[i]).Append(',');
                }
            }
            else
            {
                sb.Append("|U:off");
            }

            if ((_chkSpansToBeziers.Checked == true) || (_chkMakeUniform.Checked == true))
            {
                sb.Append("|NR:").Append(_chkConvertToNonrational.Checked == true ? '1' : '0')
                  .Append(':').Append(_chkPreserveArcShaped.Checked == true ? '1' : '0')
                  .Append(':').Append(_chkPreserveOtherConics.Checked == true ? '1' : '0');
            }

            sb.Append("|K:").Append(_dropKnotSplit.SelectedIndex);

            if (_chkSmoothJoints.Checked == true)
            {
                int lm = _dropSmoothLineMode.SelectedIndex;
                int am = _dropSmoothArcMode.SelectedIndex;
                int nm = _dropSmoothNurbsMode.SelectedIndex;
                sb.Append("|J:").Append(_dropSmoothMode.SelectedIndex)
                  .Append(':').Append(_dropSmoothOpenEnds.SelectedIndex)
                  .Append(':').Append(lm)
                  .Append(':').Append(am)
                  .Append(':').Append(nm);

                bool canDeform = (nm == 2 || lm == 2 || am == 2);
                if (canDeform)
                {
                    int incr = (_chkSmoothIncrAsNeeded.Checked == true) ? (_rbSmoothDeg.Checked ? 0 : 1) : 2;
                    bool prevInf = _chkSmoothPreventInflections.Checked == true;
                    bool presInt = _chkSmoothPreserveInternalCont.Checked ?? true;
                    int maxInt = presInt ? (_rbSmoothIntG3.Checked ? 3 : 2) : 0;
                    sb.Append(':').Append(incr)
                      .Append(':').Append(prevInf ? '1' : '0')
                      .Append(':').Append(presInt ? '1' : '0')
                      .Append(':').Append(maxInt);
                }
            }
            else
            {
                sb.Append("|J:off");
            }

            return sb.ToString();
        }

        private void ApplyCachedEntry(string cacheKey, PreviewCacheEntry entry, bool emitCachedTag)
        {
            EnsureBaselineStats();
            TouchCacheKey(cacheKey);
            _activeCacheKey = cacheKey;

            ResultCurves = CloneCurveList(entry.Curves);
            MaxDeviation = entry.MaxDev;
            _lastProcessedCount = entry.ProcessedCount;
            _lastInStats = _baselineInStats;
            _lastOutStats = entry.OutStats;
            _lastInJoints = _baselineInJoints;
            _lastOutJoints = entry.OutJoints;
            HasChanges = entry.HasChanges;
            _btnOk.Enabled = HasChanges;

            if ((_chkDebug.Checked ?? false) && entry.DebugLogs != null && entry.DebugLogs.Count > 0)
            {
                string suffix = emitCachedTag ? " [Cached]" : "";
                foreach (var msg in entry.DebugLogs)
                    RhinoApp.WriteLine(msg + suffix);
            }

            ClearPreviewPending(entry.ProcessedCount, entry.MaxDev, entry.SolveTimeSeconds);
            UpdateFixedReportTable(_lastInStats, _lastOutStats, _lastInJoints, _lastOutJoints);

            ApplyConduitCallout(entry.MaxDevCallout, entry.MaxDev);
            _conduit.PreviewCurves = ResultCurves;
            RhinoDoc.ActiveDoc?.Views.Redraw();
        }

        // INVARIANT: Defer solves by ~30 ms so WPF finishes click/selection state and paints updated controls
        // before synchronous solving + RhinoApp.Wait() starts (prevents stale/stuck checkboxes on Cancel).
        private void SchedulePreview(bool autoRun)
        {
            if (_isClosingOrClosed) return;

            if (_isUpdatingPreview)
            {
                _restartPreviewRequested = true;
                _restartPreviewAutoRun = _restartPreviewAutoRun && autoRun;
                return;
            }

            _scheduledAutoRun = autoRun;
            _solveDelayTimer.Stop();
            _solveDelayTimer.Start();
        }

        private void OnSolveDelayTimerElapsed(object sender, EventArgs e)
        {
            _solveDelayTimer.Stop();
            if (_isClosingOrClosed) return;
            UpdatePreview(_scheduledAutoRun);
        }

        private bool UpdatePreview(bool autoRun)
        {
            if (_isClosingOrClosed) return false;

            if (_isUpdatingPreview)
            {
                _restartPreviewRequested = true;
                _restartPreviewAutoRun = _restartPreviewAutoRun && autoRun;
                return false;
            }

            _isUpdatingPreview = true;
            _restartPreviewRequested = false;
            _restartPreviewAutoRun = true;
            _abortPreviewForTyping = false;
            _cancelSolveRequested = false;
            // INVARIANT: Disable OK and clear DefaultButton/AbortButton during active solves so Enter cannot
            // commit empty/partial ResultCurves and Esc cancels the solve rather than closing the dialog.
            _btnOk.Enabled = false;
            DefaultButton = null;
            AbortButton = null;

            bool res;
            try
            {
                res = UpdatePreviewCore(autoRun);
            }
            finally
            {
                _isUpdatingPreview = false;
                if (!_isClosingOrClosed)
                {
                    DefaultButton = _btnOk;
                    AbortButton = _btnCancel;
                }
            }

            if (_isClosingOrClosed)
                return false;

            if (_restartPreviewRequested && !_cancelSolveRequested)
            {
                bool nextAutoRun = _restartPreviewAutoRun;
                _restartPreviewRequested = false;
                _restartPreviewAutoRun = true;
                SchedulePreview(nextAutoRun);
            }

            return res;
        }

        private bool UpdatePreviewCore(bool autoRun)
        {
            SyncConduitSettings();

            DisposePreviousResults();
            MaxDeviation = 0.0;
            _lastProcessedCount = 0;

            bool disableConversions = _rblConversionState.SelectedKey == "Off";

            if (!AnyOptionChecked || disableConversions)
            {
                if (_baselineInStats == null || _baselineInJoints == null)
                {
                    _progressBar.MaxValue = Math.Max(1, _inputCurves.Count * ProgressStepsPerCurve);
                    _progressBar.Value = 0;
                    _statusSlot.Content = _solvingRow;
                    RhinoApp.Wait();

                    var baseSw = System.Diagnostics.Stopwatch.StartNew();
                    long baseLastPumpMs = 0;
                    bool baseCancelled = false;
                    using (var baseEsc = new EscapeTracker())
                    {
                        bool ShouldAbortBaseline()
                        {
                            long nowMs = baseSw.ElapsedMilliseconds;
                            if (nowMs - baseLastPumpMs >= 45)
                            {
                                baseLastPumpMs = nowMs;
                                if (!_isClosingOrClosed)
                                    RhinoApp.Wait();
                            }
                            return _isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping ||
                                   _cancelSolveRequested || baseEsc.IsCanceled;
                        }

                        try
                        {
                            using (CurveProgressScope.Push(null, ShouldAbortBaseline))
                            {
                                EnsureBaselineStats();
                            }
                        }
                        catch (OperationCanceledException)
                        {
                            baseCancelled = true;
                        }

                        if (baseCancelled || _isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping ||
                            _cancelSolveRequested || baseEsc.IsCanceled)
                        {
                            if (_isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping)
                                return false;
                            RhinoApp.WriteLine("Calculation cancelled by user.");
                            SetPreviewRequired("Cancelled.");
                            HasChanges = false;
                            _btnOk.Enabled = false;
                            RhinoDoc.ActiveDoc?.Views.Redraw();
                            return false;
                        }
                    }
                }

                if (!_previewCache.TryGetValue(OriginalCacheKey, out var origEntry))
                {
                    origEntry = new PreviewCacheEntry
                    {
                        Curves = CloneCurveList(_inputCurves),
                        MaxDev = 0.0,
                        MaxDevCallout = MaxDevCalloutInfo.None,
                        ProcessedCount = _inputCurves.Count,
                        SolveTimeSeconds = -1.0,
                        OutStats = _baselineInStats,
                        OutJoints = _baselineInJoints,
                        HasChanges = false,
                        DebugLogs = new List<string>()
                    };
                    StoreInPreviewCache(OriginalCacheKey, origEntry);
                }

                ApplyCachedEntry(OriginalCacheKey, origEntry, emitCachedTag: true);
                return true;
            }

            if (!ValidateTolerances())
            {
                _activeCacheKey = null;
                SetPreviewRequired("Invalid tolerance.", canSolve: false);
                return false;
            }

            string cacheKey = BuildPreviewCacheKey();
            if (_previewCache.TryGetValue(cacheKey, out var cachedEntry))
            {
                ApplyCachedEntry(cacheKey, cachedEntry, emitCachedTag: true);
                return true;
            }

            // Show progress bar + Cancel button immediately BEFORE any baseline analysis or solving begins
            ResultCurves = new List<Curve>();
            _progressBar.MaxValue = Math.Max(1, _inputCurves.Count * ProgressStepsPerCurve);
            _progressBar.Value = 0;
            _statusSlot.Content = _solvingRow;
            RhinoApp.Wait();

            bool success = true;
            bool abortedForRestartOrTyping = false;
            var debugLines = new List<string>(_inputCurves.Count);
            System.Diagnostics.Stopwatch sw = System.Diagnostics.Stopwatch.StartNew();
            long lastUiPumpMs = 0;

            using (var escape = new EscapeTracker())
            {
                if (_baselineInStats == null || _baselineInJoints == null)
                {
                    bool ShouldAbortBaseline()
                    {
                        long nowMs = sw.ElapsedMilliseconds;
                        if (nowMs - lastUiPumpMs >= 45)
                        {
                            lastUiPumpMs = nowMs;
                            if (!_isClosingOrClosed)
                                RhinoApp.Wait();
                        }
                        return _isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping ||
                               _cancelSolveRequested || escape.IsCanceled;
                    }

                    bool baseAborted = false;
                    try
                    {
                        using (CurveProgressScope.Push(null, ShouldAbortBaseline))
                        {
                            EnsureBaselineStats();
                        }
                    }
                    catch (OperationCanceledException)
                    {
                        baseAborted = true;
                    }

                    if (baseAborted || _isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping ||
                        _cancelSolveRequested || escape.IsCanceled)
                    {
                        if (_isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping)
                        {
                            abortedForRestartOrTyping = true;
                        }
                        else
                        {
                            RhinoApp.WriteLine("Calculation cancelled by user.");
                            SetPreviewRequired("Cancelled.");
                        }
                        _activeCacheKey = null;
                        HasChanges = false;
                        _btnOk.Enabled = false;
                        DisposePreviousResults();
                        if (!_isClosingOrClosed && !abortedForRestartOrTyping)
                            RhinoDoc.ActiveDoc?.Views.Redraw();
                        return false;
                    }
                }

                double distTol = GetEffectiveTolerance(_txtDistTol, _initDistTolText, SimplifyCrvOptions.DistanceTolerance);
                double lineTol = GetEffectiveTolerance(_txtLineDistTol, _initLineDistTolText, SimplifyCrvOptions.LineDistanceTolerance);
                double minKinkAngleDeg = double.Parse(_txtMinKinkAngle.Text);
                double arcBulgeTol = GetEffectiveTolerance(_txtArcBulgeTol, _initArcBulgeTolText, SimplifyCrvOptions.ArcBulgeTolerance);
                double minSegLen = GetEffectiveTolerance(_txtMinSegLen, _initMinSegLenText, SimplifyCrvOptions.MinSegmentLength);

                List<int> targets = new List<int>();
                for (int i = 0; i < BezierDegreeValues.Length; i++)
                {
                    if (_chkBezierDegrees[i].Checked == true)
                        targets.Add(BezierDegreeValues[i]);
                }

                List<int> uniformTargets = new List<int>();
                for (int i = 0; i < UniformDegreeValues.Length; i++)
                {
                    if (_chkUniformDegrees[i].Checked == true)
                        uniformTargets.Add(UniformDegreeValues[i]);
                }

                int priorityMode = Math.Max(0, Math.Min(1, _dropPriority.SelectedIndex));
                int priorityBudgetPct = GetPriorityBudgetPct();
                int knotSplitMode = _dropKnotSplit.SelectedIndex;
                int smoothMode = _dropSmoothMode.SelectedIndex;
                int smoothLineMode = _dropSmoothLineMode.SelectedIndex;
                int smoothArcMode = _dropSmoothArcMode.SelectedIndex;
                int smoothNurbsMode = _dropSmoothNurbsMode.SelectedIndex;
                int smoothIncr = (_chkSmoothIncrAsNeeded.Checked ?? false) ? (_rbSmoothDeg.Checked ? 0 : 1) : 2;
                int smoothOpenEnds = _dropSmoothOpenEnds.SelectedIndex;
                bool smoothPrevInf = _chkSmoothPreventInflections.Checked ?? true;
                bool smoothPresInt = _chkSmoothPreserveInternalCont.Checked ?? true;
                int smoothMaxInt = _rbSmoothIntG3.Checked ? 3 : 2;
                bool bezMatchInput = _chkBezierMatchInputDeg.Checked ?? false;
                bool uniIncrSpans = _chkUniformIncreaseSpans.Checked ?? true;
                bool convNonRat = _chkConvertToNonrational.Checked ?? true;
                bool presArcs = _chkPreserveArcShaped.Checked ?? true;
                bool presOtherConics = _chkPreserveOtherConics.Checked ?? true;
                bool absorbMicro = _chkAbsorbMicroSegs.Checked ?? true;

                int curvesProcessed = 0;
                foreach (var inputCurve in _inputCurves)
                {
                    if (_isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping)
                    {
                        abortedForRestartOrTyping = true;
                        success = false;
                        break;
                    }

                    if (_cancelSolveRequested || escape.IsCanceled)
                    {
                        RhinoApp.WriteLine("Calculation cancelled by user.");
                        SetPreviewRequired("Cancelled.");
                        success = false;
                        break;
                    }

                    var crvSw = System.Diagnostics.Stopwatch.StartNew();
                    int curveIdxSnapshot = curvesProcessed;

                    void ReportCurveProgress(double frac)
                    {
                        if (_isClosingOrClosed) return;
                        long nowMs = sw.ElapsedMilliseconds;
                        int targetVal = Math.Min(
                            _progressBar.MaxValue,
                            curveIdxSnapshot * ProgressStepsPerCurve +
                            (int)(Math.Max(0.0, Math.Min(1.0, frac)) * ProgressStepsPerCurve));
                        if (targetVal > _progressBar.Value)
                            _progressBar.Value = targetVal;
                        if (nowMs - lastUiPumpMs >= 45)
                        {
                            lastUiPumpMs = nowMs;
                            RhinoApp.Wait();
                        }
                    }

                    bool ShouldAbortCurve()
                    {
                        long nowMs = sw.ElapsedMilliseconds;
                        if (nowMs - lastUiPumpMs >= 45)
                        {
                            lastUiPumpMs = nowMs;
                            if (!_isClosingOrClosed)
                                RhinoApp.Wait();
                        }
                        if (_isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping)
                            return true;
                        if (_cancelSolveRequested || escape.IsCanceled)
                            return true;
                        return false;
                    }

                    (Curve ResultCurve, int OriginalSegments, int NewSegments, double MaxDev) result;
                    using (CurveProgressScope.Push(ReportCurveProgress, ShouldAbortCurve))
                    {
                        result = SimplifyCrvLogic.ExecutePipeline(
                            inputCurve, distTol, minKinkAngleDeg, lineTol, arcBulgeTol, minSegLen,
                            _chkSpansToLines.Checked ?? false,
                            _chkSpansToArcs.Checked ?? false,
                            _chkSmoothJoints.Checked ?? false,
                            smoothMode,
                            _chkSpansToBeziers.Checked ?? false,
                            targets,
                            _chkMakeUniform.Checked ?? false,
                            knotSplitMode,
                            _chkPolylineOutput.Checked ?? false,
                            smoothLineMode,
                            smoothArcMode,
                            smoothNurbsMode,
                            smoothIncr,
                            smoothPrevInf,
                            smoothPresInt,
                            smoothMaxInt,
                            smoothOpenEnds,
                            uniformTargets,
                            priorityMode,
                            bezMatchInput,
                            uniIncrSpans,
                            convNonRat,
                            presArcs,
                            presOtherConics,
                            absorbMicro,
                            priorityBudgetPct
                        );
                    }

                    crvSw.Stop();

                    if (_isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping)
                    {
                        if (result.ResultCurve != null && !ReferenceEquals(result.ResultCurve, inputCurve))
                            result.ResultCurve.Dispose();
                        abortedForRestartOrTyping = true;
                        success = false;
                        break;
                    }

                    if (_cancelSolveRequested || escape.IsCanceled)
                    {
                        if (result.ResultCurve != null && !ReferenceEquals(result.ResultCurve, inputCurve))
                            result.ResultCurve.Dispose();
                        RhinoApp.WriteLine("Calculation cancelled by user.");
                        SetPreviewRequired("Cancelled.");
                        success = false;
                        break;
                    }
                    string inType = inputCurve?.GetType().Name ?? "Null";
                    string outType = result.ResultCurve?.GetType().Name ?? "Null";
                    debugLines.Add(
                        $"[SimplifyCrv] Curve {curvesProcessed + 1}: {inType} ({result.OriginalSegments} segs) -> {outType} ({result.NewSegments} segs) | MaxDev={result.MaxDev:E3} | {crvSw.ElapsedMilliseconds} ms");

                    bool wasNewGeom = result.ResultCurve != null && !ReferenceEquals(result.ResultCurve, inputCurve);
                    Curve previewCurve = wasNewGeom
                        ? result.ResultCurve
                        : inputCurve.DuplicateCurve();

                    if (wasNewGeom && result.MaxDev > RhinoMath.ZeroTolerance && result.MaxDev >= MaxDeviation)
                    {
                        double devSampleTol = Math.Max(1e-6, 0.1 * CurveConvertUtils.GetDocAbsTol(RhinoDoc.ActiveDoc));
                        if (CurvePreviewOverlayHelper.TryFindPairMaxDeviation(
                                inputCurve, previewCurve, devSampleTol,
                                out double pairDev, out Point3d origPt, out Point3d prevPt))
                        {
                            double bestPairDev = Math.Max(result.MaxDev, pairDev);
                            if (!_activeMaxDevCallout.IsValid || bestPairDev >= _activeMaxDevCallout.Deviation)
                            {
                                _activeMaxDevCallout = new MaxDevCalloutInfo
                                {
                                    IsValid = true,
                                    Deviation = bestPairDev,
                                    OriginalPoint = origPt,
                                    PreviewPoint = prevPt,
                                    CurveIndex = curvesProcessed
                                };
                            }
                        }
                    }

                    MaxDeviation = Math.Max(MaxDeviation, result.MaxDev);
                    if (_activeMaxDevCallout.IsValid && _activeMaxDevCallout.Deviation > MaxDeviation)
                        MaxDeviation = _activeMaxDevCallout.Deviation;

                    ResultCurves.Add(previewCurve);

                    curvesProcessed++;
                    _progressBar.Value = Math.Min(_progressBar.MaxValue, curvesProcessed * ProgressStepsPerCurve);
                    if (sw.ElapsedMilliseconds - lastUiPumpMs >= 45)
                    {
                        lastUiPumpMs = sw.ElapsedMilliseconds;
                        RhinoApp.Wait();
                    }
                }

                // INVARIANT: Re-check abort/close/typing flags after the final curve's RhinoApp.Wait() pump
                // and run post-solve stats inside CurveProgressScope so late cancellations never commit stale
                // cache entries, re-enable OK during typing debounce, or write to a disposed cache after OnClosed.
                if (success)
                {
                    if (_isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping)
                    {
                        abortedForRestartOrTyping = true;
                        success = false;
                    }
                    else if (_cancelSolveRequested || escape.IsCanceled)
                    {
                        RhinoApp.WriteLine("Calculation cancelled by user.");
                        SetPreviewRequired("Cancelled.");
                        success = false;
                    }
                }

                CurveStats outStats = null;
                JointStats outJoints = null;
                if (success)
                {
                    bool ShouldAbortPostAnalysis()
                    {
                        long nowMs = sw.ElapsedMilliseconds;
                        if (nowMs - lastUiPumpMs >= 45)
                        {
                            lastUiPumpMs = nowMs;
                            if (!_isClosingOrClosed)
                                RhinoApp.Wait();
                        }
                        return _isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping ||
                               _cancelSolveRequested || escape.IsCanceled;
                    }

                    bool postAborted = false;
                    try
                    {
                        using (CurveProgressScope.Push(null, ShouldAbortPostAnalysis))
                        {
                            outStats = CurveStats.Analyze(ResultCurves);
                            outJoints = JointStats.Analyze(ResultCurves);
                        }
                    }
                    catch (OperationCanceledException)
                    {
                        postAborted = true;
                    }

                    if (postAborted || _isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping ||
                        _cancelSolveRequested || escape.IsCanceled)
                    {
                        if (_isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping)
                        {
                            abortedForRestartOrTyping = true;
                        }
                        else
                        {
                            RhinoApp.WriteLine("Calculation cancelled by user.");
                            SetPreviewRequired("Cancelled.");
                        }
                        success = false;
                    }
                }

                if (success)
                {
                    bool hasChanges = _baselineInStats.HasDifferences(outStats) ||
                                      _baselineInJoints.HasDifferences(outJoints) ||
                                      MaxDeviation > RhinoMath.ZeroTolerance ||
                                      HasAnyStructuralDifference(_inputCurves, ResultCurves);

                    var winningCallout = MaxDeviation > RhinoMath.ZeroTolerance ? _activeMaxDevCallout : MaxDevCalloutInfo.None;

                    sw.Stop();
                    double solveTimeSec = sw.Elapsed.TotalSeconds;

                    var newEntry = new PreviewCacheEntry
                    {
                        Curves = CloneCurveList(ResultCurves),
                        MaxDev = MaxDeviation,
                        MaxDevCallout = winningCallout,
                        ProcessedCount = curvesProcessed,
                        SolveTimeSeconds = solveTimeSec,
                        OutStats = outStats,
                        OutJoints = outJoints,
                        HasChanges = hasChanges,
                        DebugLogs = debugLines
                    };
                    StoreInPreviewCache(cacheKey, newEntry);
                    _activeCacheKey = cacheKey;

                    _lastProcessedCount = curvesProcessed;
                    _lastInStats = _baselineInStats;
                    _lastOutStats = outStats;
                    _lastInJoints = _baselineInJoints;
                    _lastOutJoints = outJoints;
                    HasChanges = hasChanges;
                    _btnOk.Enabled = HasChanges;

                    if (_chkDebug.Checked ?? false)
                    {
                        foreach (var msg in debugLines)
                            RhinoApp.WriteLine(msg);
                    }

                    ClearPreviewPending(curvesProcessed, MaxDeviation, solveTimeSec);
                    UpdateFixedReportTable(_lastInStats, _lastOutStats, _lastInJoints, _lastOutJoints);
                    ApplyConduitCallout(winningCallout, MaxDeviation);
                }
                else
                {
                    _activeCacheKey = null;
                    HasChanges = false;
                    _btnOk.Enabled = false;
                    DisposePreviousResults();
                }
            }

            if (_isClosingOrClosed)
                return false;

            if (!abortedForRestartOrTyping)
            {
                if (success)
                    _statusSlot.Content = _statusRow;
                _conduit.PreviewCurves = ResultCurves;
                RhinoDoc.ActiveDoc?.Views.Redraw();
            }

            return success;
        }

        private static bool HasAnyStructuralDifference(IList<Curve> origList, IList<Curve> outList)
        {
            if (origList == null || outList == null || origList.Count != outList.Count)
                return true;

            for (int i = 0; i < origList.Count; i++)
            {
                if (HasCurveStructureDifference(origList[i], outList[i]))
                    return true;
            }
            return false;
        }

        private static bool HasCurveStructureDifference(Curve a, Curve b)
        {
            if (ReferenceEquals(a, b)) return false;
            if (a == null || b == null) return true;
            if (a.GetType() != b.GetType()) return true;

            if (a is PolyCurve pcA && b is PolyCurve pcB)
            {
                if (pcA.SegmentCount != pcB.SegmentCount) return true;
                for (int i = 0; i < pcA.SegmentCount; i++)
                {
                    if (HasCurveStructureDifference(pcA.SegmentCurve(i), pcB.SegmentCurve(i)))
                        return true;
                }
                return false;
            }

            if (a is NurbsCurve ncA && b is NurbsCurve ncB)
            {
                return ncA.Degree != ncB.Degree ||
                       ncA.SpanCount != ncB.SpanCount ||
                       ncA.Points.Count != ncB.Points.Count ||
                       ncA.IsRational != ncB.IsRational ||
                       UniformityChecker.IsUniform(ncA) != UniformityChecker.IsUniform(ncB);
            }

            return false;
        }
    }

    public class CurveStats
    {
        public int TopLines, TopPolylines, TopPolylineSegments, TopArcs, TopBeziers, TopNurbs, TopPolyCurves;
        public int PcSgTotal, PcSgLines, PcSgPolylines, PcSgPolylineSegments, PcSgArcs, PcSgBeziers, PcSgNurbs;

        public static CurveStats Analyze(IEnumerable<Curve> curves)
        {
            var stats = new CurveStats();
            if (curves == null) return stats;
            foreach (var c in curves)
            {
                CurveProgressScope.ThrowIfAborted();
                AnalyzeSingle(c, stats, true);
            }
            return stats;
        }

        private static void AnalyzeSingle(Curve c, CurveStats stats, bool isTopLevel)
        {
            if (c == null) return;

            if (c is PolyCurve pc)
            {
                if (isTopLevel) stats.TopPolyCurves++;
                stats.PcSgTotal += pc.SegmentCount;
                for (int i = 0; i < pc.SegmentCount; i++)
                {
                    CurveProgressScope.ThrowIfAborted();
                    AnalyzeSingle(pc.SegmentCurve(i), stats, false);
                }
            }
            else if (c is PolylineCurve plc)
            {
                if (isTopLevel) { stats.TopPolylines++; stats.TopPolylineSegments += Math.Max(0, plc.PointCount - 1); }
                else { stats.PcSgPolylines++; stats.PcSgPolylineSegments += Math.Max(0, plc.PointCount - 1); }
            }
            else if (c is LineCurve)
            {
                if (isTopLevel) stats.TopLines++; else stats.PcSgLines++;
            }
            else if (c is ArcCurve)
            {
                if (isTopLevel) stats.TopArcs++; else stats.PcSgArcs++;
            }
            else if (c is NurbsCurve nc && nc.SpanCount == 1 && !nc.IsRational)
            {
                if (isTopLevel) stats.TopBeziers++; else stats.PcSgBeziers++;
            }
            else
            {
                if (isTopLevel) stats.TopNurbs++; else stats.PcSgNurbs++;
            }
        }

        public bool HasDifferences(CurveStats other)
        {
            if (other == null) return false;
            return TopLines != other.TopLines || TopPolylines != other.TopPolylines ||
                   TopPolylineSegments != other.TopPolylineSegments || TopArcs != other.TopArcs ||
                   TopBeziers != other.TopBeziers || TopNurbs != other.TopNurbs ||
                   TopPolyCurves != other.TopPolyCurves ||
                   PcSgTotal != other.PcSgTotal || PcSgLines != other.PcSgLines ||
                   PcSgPolylines != other.PcSgPolylines || PcSgPolylineSegments != other.PcSgPolylineSegments ||
                   PcSgArcs != other.PcSgArcs || PcSgBeziers != other.PcSgBeziers ||
                   PcSgNurbs != other.PcSgNurbs;
        }
    }

    public class JointStats
    {
        public int Gap, G0, G1, G2, G3Plus, GInf;
        public int KnotG0, KnotG1, KnotG2, KnotG3Plus, KnotGInf;

        public static JointStats Analyze(IEnumerable<Curve> curves)
        {
            var stats = new JointStats();
            if (curves == null) return stats;

            var doc = RhinoDoc.ActiveDoc;
            double distTol = doc != null ? doc.ModelAbsoluteTolerance : 1e-3;
            double g1Ang = doc != null ? doc.ModelAngleToleranceDegrees : 1.0;

            foreach (var crv in curves)
            {
                CurveProgressScope.ThrowIfAborted();
                if (crv == null) continue;
                EvaluateCurve(crv, distTol, g1Ang, stats);
            }
            return stats;
        }

        private static void EvaluateCurve(Curve crv, double distTol, double g1Ang, JointStats stats)
        {
            if (crv is PolylineCurve plc)
            {
                stats.G0 += Math.Max(0, plc.PointCount - 2);
                if (plc.IsClosed && plc.PointCount >= 3)
                {
                    using (var lLast = new LineCurve(plc.Point(plc.PointCount - 2), plc.Point(plc.PointCount - 1)))
                    using (var lFirst = new LineCurve(plc.Point(0), plc.Point(1)))
                    {
                        ClassifyJoin(lLast, lLast.Domain.T1, lFirst, lFirst.Domain.T0, distTol, g1Ang, stats);
                    }
                }
                return;
            }

            if (crv is PolyCurve pc)
            {
                int count = pc.SegmentCount;
                for (int i = 1; i < count; i++)
                {
                    CurveProgressScope.ThrowIfAborted();
                    Curve segB = pc.SegmentCurve(i - 1);
                    Curve segA = pc.SegmentCurve(i);
                    ClassifyJoin(segB, segB.Domain.T1, segA, segA.Domain.T0, distTol, g1Ang, stats);
                }

                if (pc.IsClosed && count >= 2)
                {
                    Curve lastSeg = pc.SegmentCurve(count - 1);
                    Curve firstSeg = pc.SegmentCurve(0);
                    ClassifyJoin(lastSeg, lastSeg.Domain.T1, firstSeg, firstSeg.Domain.T0, distTol, g1Ang, stats);
                }
                else if (pc.IsClosed && count == 1)
                {
                    Curve onlySeg = pc.SegmentCurve(0);
                    ClassifyJoin(onlySeg, onlySeg.Domain.T1, onlySeg, onlySeg.Domain.T0, distTol, g1Ang, stats);
                }

                for (int i = 0; i < count; i++)
                {
                    CurveProgressScope.ThrowIfAborted();
                    Curve seg = pc.SegmentCurve(i);
                    if (seg is PolylineCurve subPlc)
                        stats.G0 += Math.Max(0, subPlc.PointCount - 2);
                    else
                        EvaluateInnerKnots(seg, distTol, g1Ang, stats);
                }
                return;
            }

            EvaluateInnerKnots(crv, distTol, g1Ang, stats);
            if (crv.IsClosed)
            {
                ClassifyJoin(crv, crv.Domain.Max, crv, crv.Domain.Min, distTol, g1Ang, stats);
            }
        }

        private static void EvaluateInnerKnots(Curve crv, double distTol, double g1Ang, JointStats stats)
        {
            if (crv == null || crv is PolylineCurve || crv is LineCurve || crv is ArcCurve) return;

            NurbsCurve nc = crv as NurbsCurve ?? crv.ToNurbsCurve();
            if (nc == null) return;
            bool ownsNc = !ReferenceEquals(nc, crv);

            try
            {
                double[] spans = nc.SpanVector();
                if (spans == null || spans.Length <= 2) return;

                for (int i = 1; i < spans.Length - 1; i++)
                {
                    CurveProgressScope.ThrowIfAborted();
                    ClassifyJoin(nc, spans[i], nc, spans[i], distTol, g1Ang, stats, isInternalKnot: true);
                }
            }
            finally
            {
                if (ownsNc) nc.Dispose();
            }
        }

        private static void ClassifyJoin(
            Curve cB, double tB, Curve cA, double tA,
            double distTol, double g1Ang, JointStats stats, bool isInternalKnot = false)
        {
            if (cB == null || cA == null) return;

            NurbsCurve ncB = cB as NurbsCurve ?? cB.ToNurbsCurve();
            NurbsCurve ncA = cA as NurbsCurve ?? cA.ToNurbsCurve();
            bool ownsB = ncB != null && !ReferenceEquals(ncB, cB);
            bool ownsA = ncA != null && !ReferenceEquals(ncA, cA);

            try
            {
                if (ncB == null || ncA == null) return;

                if (ContinuityUtils.IsGInfinity(ncA, tA, CurveEvaluationSide.Above, ncB, tB, CurveEvaluationSide.Below, g1Ang))
                {
                    if (isInternalKnot) stats.KnotGInf++;
                    else stats.GInf++;
                    return;
                }

                var vB = ContinuityUtils.GetContinuityVectorsAt(ncB, tB, CurveEvaluationSide.Below);
                var vA = ContinuityUtils.GetContinuityVectorsAt(ncA, tA, CurveEvaluationSide.Above);
                int? level = ContinuityUtils.GetContinuityLevel(vB, vA, distTol, g1Ang, 2.0, 5.0);

                if (isInternalKnot && !vB.Tangent.IsTiny() && !vA.Tangent.IsTiny() &&
                    Math.Abs(tB - tA) <= 1e-12 * Math.Max(1.0, Math.Abs(tB)))
                {
                    int floorLvl = CurvePreviewOverlayHelper.GetInteriorKnotParametricFloor(ncB, tB);
                    if (floorLvl >= 0 && (!level.HasValue || floorLvl > level.Value))
                        level = floorLvl;
                }

                if (isInternalKnot)
                {
                    if (!level.HasValue || level.Value <= 0) stats.KnotG0++;
                    else if (level.Value == 1) stats.KnotG1++;
                    else if (level.Value == 2) stats.KnotG2++;
                    else stats.KnotG3Plus++;
                }
                else
                {
                    if (!level.HasValue) stats.Gap++;
                    else if (level.Value == 0) stats.G0++;
                    else if (level.Value == 1) stats.G1++;
                    else if (level.Value == 2) stats.G2++;
                    else stats.G3Plus++;
                }
            }
            finally
            {
                if (ownsB) ncB.Dispose();
                if (ownsA) ncA.Dispose();
            }
        }

        public bool HasDifferences(JointStats other)
        {
            if (other == null) return false;
            return Gap != other.Gap || G0 != other.G0 || G1 != other.G1 ||
                   G2 != other.G2 || G3Plus != other.G3Plus || GInf != other.GInf ||
                   KnotG0 != other.KnotG0 || KnotG1 != other.KnotG1 || KnotG2 != other.KnotG2 ||
                   KnotG3Plus != other.KnotG3Plus || KnotGInf != other.KnotGInf;
        }

        public static string FormatDeltaSummary(JointStats a, JointStats b)
        {
            var parts = new List<string>();
            void Add(string lbl, int v0, int v1)
            {
                if (v0 == 0 && v1 == 0) return;
                parts.Add($"{lbl} {v0}->{v1}");
            }
            Add("Gap", a.Gap, b.Gap);
            Add("G0", a.G0, b.G0);
            Add("G1", a.G1, b.G1);
            Add("G2", a.G2, b.G2);
            Add("G3+", a.G3Plus, b.G3Plus);
            Add("Ginf", a.GInf, b.GInf);
            return parts.Count > 0 ? string.Join(", ", parts) : "(None)";
        }

        public static string FormatInternalKnotDeltaSummary(JointStats a, JointStats b)
        {
            var parts = new List<string>();
            void Add(string lbl, int v0, int v1)
            {
                if (v0 == 0 && v1 == 0) return;
                parts.Add($"{lbl} {v0}->{v1}");
            }
            Add("G0", a.KnotG0, b.KnotG0);
            Add("G1", a.KnotG1, b.KnotG1);
            Add("G2", a.KnotG2, b.KnotG2);
            Add("G3+", a.KnotG3Plus, b.KnotG3Plus);
            Add("Ginf", a.KnotGInf, b.KnotGInf);
            return parts.Count > 0 ? string.Join(", ", parts) : string.Empty;
        }
    }
}
