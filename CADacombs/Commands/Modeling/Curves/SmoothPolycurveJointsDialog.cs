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
    public class SmoothCrvJointsDialog : CADacombsDialogBase
    {
        private const int FallbackMinWidth = 195;
        private const int FallbackMinHeight = 625;
        private const int DefaultDialogHeight = 690;
        private const int MaxPreviewCacheEntries = 32;
        private const int ProgressStepsPerChain = 1000;
        private const string OriginalCacheKey = "__ORIGINAL__";

        private readonly Rhino.PersistentSettings _settings;
        private readonly List<Curve> _inputCurves;
        private readonly SmoothCrvJointsConduit _conduit;

        // Top pinned non-scrollable controls
        private Control _topSection;
        private DropDown _ddContinuity;
        private DropDown _ddOpenEnds;
        private TextBox _txtMinKink;
        private DropDown _ddLineMode;
        private DropDown _ddArcMode;
        private DropDown _ddNurbsMode;
        private CheckBox _chkLimitDev;
        private TextBox _txtDevTol;
        private CheckBox _chkJoinCurves;
        private TextBox _txtMaxGap;

        // Always-visible "More Settings" header (non-scrollable) + auto-scrolling collapsible groups
        private Control _moreSettingsHeader;
        private Scrollable _scrollArea;

        private Expander _expContinuityTolerances;
        private Control _contTolContent;
        private CheckBox _chkSkipAtCont;
        private TextBox _txtPosTol;
        private TextBox _txtAngleTol;
        private TextBox _txtCurvTol;

        private Expander _expNurbs;
        private Control _nurbsContent;
        private CheckBox _chkIncrAsNeeded;
        private RadioButton _rbDeg;
        private RadioButton _rbSpan;
        private CheckBox _chkPreventInflections;
        private CheckBox _chkPreserveInternalCont;
        private Label _lblMaxIntThru;
        private RadioButton _rbIntG2;
        private RadioButton _rbIntG3;

        private Expander _expPreview;
        private Control _previewContent;
        private DropDown _ddJointPins;
        private CheckBox _chkInternalKnotDots;
        private CheckBox _chkShowMaxDevCallout;
        private CheckBox _chkShowControlPolygons;

        private Expander _expUtility;
        private Control _utilityContent;
        private Button _btnReport;
        private CheckBox _chkReportToClipboard;
        private CheckBox _chkDebug;
        private Button _btnResetDefaults;

        // Bottom pinned non-scrollable section
        private Control _bottomSection;
        private RadioButtonList _rblState;

        private Panel _statusSlot;
        private Control _solvingRow;
        private Control _solvePendingRow;
        private Label _lblProcessedCount;
        private Label _lblPendingStatus;
        private Label _lblMaxDev;
        private Label _lblInflections;
        private Label _lblMinRadius;
        private ProgressBar _progressBar;
        private Button _btnCancelSolve;
        private Button _btnSolve;

        // Fixed 6-row joint continuity table cells (Gap, G0, G1, G2, G3+, G∞)
        private Label[] _jointRowNameLabels;
        private Label[] _jointRowInitLabels;
        private Label[] _jointRowFinalLabels;
        private Label[] _jointRowDeltaLabels;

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

        private string _initDevTolText;
        private string _initMaxGapText;
        private string _initPosTolText;
        private string _initAngleTolText;
        private string _initCurvTolText;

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
        private bool _hasBaselineMetrics = false;
        private JointStats _baselineInJoints;
        private CurveStats _baselineInStats;
        private int _baselineInfPre = 0;
        private double? _baselineMinRadPre = null;

        private JointStats _lastInJoints;
        private JointStats _lastOutJoints;
        private CurveStats _lastInStats;
        private CurveStats _lastOutStats;
        private int _lastProcessedCount = 0;
        private int _lastModifiedCount = 0;
        private bool _lastAnyMultiJoined = false;
        private int _lastInfPre = 0;
        private int _lastInfPost = 0;
        private double? _lastMinRadPre = null;
        private double? _lastMinRadPost = null;

        private sealed class PreviewCacheEntry : IDisposable
        {
            public List<Curve> Curves;
            public List<bool> CurveWasModified;
            public List<List<int>> GroupSourceIndices;
            public bool AnyMultiJoined;
            public double MaxDev;
            public MaxDevCalloutInfo MaxDevCallout;
            public int ProcessedCount;
            public int ModifiedCount;
            public double SolveTimeSeconds;
            public JointStats OutJoints;
            public CurveStats OutStats;
            public int InfPost;
            public double? MinRadPost;
            public bool HasChanges;
            public bool HadDebugOutput;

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

        public List<Curve> ResultCurves { get; private set; }
        public List<bool> CurveWasModified { get; private set; }
        public List<List<int>> ResultGroupSourceIndices { get; private set; }
        public double MaxDeviation { get; private set; }
        public bool HasChanges { get; private set; }

        public SmoothCrvJointsDialog(
            Rhino.PersistentSettings settings,
            List<PolyCurve> inputCurves,
            SmoothCrvJointsConduit conduit)
            : this(settings, inputCurves != null ? new List<Curve>(inputCurves) : new List<Curve>(), conduit)
        {
        }

        public SmoothCrvJointsDialog(
            Rhino.PersistentSettings settings,
            List<Curve> inputCurves,
            SmoothCrvJointsConduit conduit)
        {
            _settings = settings;
            _inputCurves = inputCurves;
            _conduit = conduit;

            SmoothCrvJointsOptions.EnsureDefaultsAndSyncUnits(RhinoDoc.ActiveDoc);

            _typingTimer = new UITimer { Interval = 1.0 };
            _typingTimer.Elapsed += OnTypingTimerElapsed;

            _solveDelayTimer = new UITimer { Interval = 0.03 };
            _solveDelayTimer.Elapsed += OnSolveDelayTimerElapsed;

            Title = "CADacombs Smooth Joints";
            AutoSize = false;
            Resizable = true;
            Padding = new Padding(6);

            CreateControls();
            SetupLayout();

            this.MinimumSize = new Size(FallbackMinWidth, FallbackMinHeight);
            this.Size = new Size(FallbackMinWidth + 15, DefaultDialogHeight);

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
            SizeF bottomPref = _bottomSection.GetPreferredSize(inf);
            SizeF moreHdrPref = _moreSettingsHeader.GetPreferredSize(inf);

            bool wasExp1 = _expContinuityTolerances.Expanded;
            bool wasExp2 = _expNurbs.Expanded;
            bool wasExp3 = _expPreview.Expanded;
            bool wasExp4 = _expUtility.Expanded;

            _expContinuityTolerances.Expanded = true;
            _expNurbs.Expanded = true;
            _expPreview.Expanded = true;
            _expUtility.Expanded = true;

            // Measure the actual expanded Scrollable content (includes WPF Expander chrome/indent + scrollContent padding)
            SizeF expandedScrollPref = _scrollArea.Content.GetPreferredSize(inf);
            SizeF contBodyPref = _contTolContent.GetPreferredSize(inf);
            SizeF nurbsBodyPref = _nurbsContent.GetPreferredSize(inf);
            SizeF previewBodyPref = _previewContent.GetPreferredSize(inf);
            SizeF utilityBodyPref = _utilityContent.GetPreferredSize(inf);

            SizeF exp1HdrPref = _expContinuityTolerances.Header.GetPreferredSize(inf);
            SizeF exp2HdrPref = _expNurbs.Header.GetPreferredSize(inf);
            SizeF exp3HdrPref = _expPreview.Header.GetPreferredSize(inf);
            SizeF exp4HdrPref = _expUtility.Header.GetPreferredSize(inf);

            _expContinuityTolerances.Expanded = wasExp1;
            _expNurbs.Expanded = wasExp2;
            _expPreview.Expanded = wasExp3;
            _expUtility.Expanded = wasExp4;

            int chromeW = Math.Max(14, this.Width - this.ClientSize.Width);
            int chromeH = Math.Max(32, this.Height - this.ClientSize.Height);

            // Add vertical scrollbar width (17 DIPs on Windows + 3 DIP margin) to the measured expanded scroll content.
            const float verticalScrollbarWidth = 20f;
            float maxExpBodyW = Math.Max(
                Math.Max(contBodyPref.Width, nurbsBodyPref.Width),
                Math.Max(previewBodyPref.Width, utilityBodyPref.Width));
            float maxExpHdrW = Math.Max(
                Math.Max(exp1HdrPref.Width, exp2HdrPref.Width),
                Math.Max(exp3HdrPref.Width, exp4HdrPref.Width));
            float reqScrollContentW = Math.Max(
                moreHdrPref.Width,
                Math.Max(
                    expandedScrollPref.Width + verticalScrollbarWidth,
                    Math.Max(maxExpBodyW + 52f, maxExpHdrW + 48f)));

            float reqClientW = Math.Max(Math.Max(topPref.Width, bottomPref.Width), reqScrollContentW) + 12f;
            int measuredMinW = Math.Max(FallbackMinWidth, (int)Math.Ceiling(reqClientW) + chromeW);

            // Reserve enough height in _scrollArea so all 4 collapsed expander headers fit with no scrollbar,
            // and expanding any section at minimum dialog height shows content rows plus a draggable scrollbar thumb.
            float h1 = Math.Max(22f, exp1HdrPref.Height + 6f);
            float h2 = Math.Max(22f, exp2HdrPref.Height + 6f);
            float h3 = Math.Max(22f, exp3HdrPref.Height + 6f);
            float h4 = Math.Max(22f, exp4HdrPref.Height + 6f);
            int minScrollH = Math.Max(128, (int)Math.Ceiling(h1 + h2 + h3 + h4 + 34f));
            _scrollArea.MinimumSize = new Size(0, minScrollH);

            // Root TableLayout: 5 rows (Top, MoreSettingsHeader, Scroll, Sep, Bottom),
            // 5px spacing (20px) + 1px separator + 12px dialog padding = ~34px.
            int reqClientH = (int)Math.Ceiling(topPref.Height + moreHdrPref.Height + minScrollH + bottomPref.Height + 34f);
            int measuredMinH = Math.Max(FallbackMinHeight, reqClientH + chromeH + 4);

            var screen = this.Screen ?? Screen.PrimaryScreen;
            int maxHeight = screen != null
                ? Math.Max(420, (int)(screen.WorkingArea.Height * 0.90f))
                : 900;
            int maxWidth = screen != null
                ? Math.Max(measuredMinW, (int)(screen.WorkingArea.Width * 0.85f))
                : 1200;

            int effMinW = Math.Min(measuredMinW, maxWidth);
            int effMinH = Math.Min(measuredMinH, maxHeight);

            this.MinimumSize = new Size(effMinW, effMinH);

            int targetHeight = SmoothCrvJointsOptions.WindowHeight >= effMinH
                ? SmoothCrvJointsOptions.WindowHeight
                : Math.Max(effMinH, DefaultDialogHeight);
            targetHeight = Math.Max(effMinH, Math.Min(targetHeight, maxHeight));

            this.Size = new Size(effMinW, targetHeight);
        }

        private static Control CreateCenteredHairline()
        {
            var line = new Drawable { Height = 12 };
            line.Paint += (s, e) =>
            {
                float y = (float)Math.Floor(line.Height * 0.5f) + 0.5f;
                e.Graphics.DrawLine(Colors.LightGrey, 0f, y, line.Width, y);
            };
            return line;
        }

        private static Control CreateSectionHeader(string title, bool bold)
        {
            var lbl = new Label
            {
                Text = title,
                Font = new Font(bold ? SystemFont.Bold : SystemFont.Default, 9),
                VerticalAlignment = VerticalAlignment.Center
            };

            return new TableLayout
            {
                Spacing = new Size(6, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(lbl, false),
                        new TableCell(CreateCenteredHairline(), true)
                    )
                }
            };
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

            if (_ddJointPins != null)
            {
                int pinIdx = Math.Max(0, Math.Min(2, _ddJointPins.SelectedIndex));
                _conduit.JointPinMode = (ContinuityPinMode)pinIdx;
            }

            if (_chkInternalKnotDots != null)
                _conduit.ShowInternalKnotDots = _chkInternalKnotDots.Checked ?? true;

            if (_chkShowControlPolygons != null)
                _conduit.ShowControlPolygon = _chkShowControlPolygons.Checked ?? true;

            if (_chkShowMaxDevCallout != null)
                _conduit.ShowMaxDevCallout = _chkShowMaxDevCallout.Checked ?? true;

            int contIdx = _ddContinuity != null ? _ddContinuity.SelectedIndex : 0;
            _conduit.TargetContinuityLevel = contIdx >= 3 ? 3 : (contIdx >= 1 ? 2 : 1);

            if (_txtMinKink != null && double.TryParse(_txtMinKink.Text, out double mk) && mk > 0.0)
                _conduit.MinKinkAngleDeg = mk;
            else
                _conduit.MinKinkAngleDeg = SmoothCrvJointsOptions.MinKinkAngle > 0.0 ? SmoothCrvJointsOptions.MinKinkAngle : 5.0;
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

        protected override Eto.Drawing.Point? LoadSavedLocation() => SmoothCrvJointsOptions.WindowLocation;
        protected override void SaveCurrentLocation(Eto.Drawing.Point location) => SmoothCrvJointsOptions.WindowLocation = location;

        private void CreateControls()
        {
            int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;

            // --- TOP PINNED SECTION CONTROLS ---
            _ddContinuity = new DropDown();
            _ddContinuity.Items.Add("G1 only");
            _ddContinuity.Items.Add("G2 w/ G1 fallback");
            _ddContinuity.Items.Add("G2 only");
            _ddContinuity.Items.Add("G3 w/ G2, G1 fallback");
            _ddContinuity.Items.Add("G3 only");
            _ddContinuity.SelectedIndex = Math.Max(0, Math.Min(4, SmoothCrvJointsOptions.ContinuityMode));

            _ddOpenEnds = new DropDown();
            _ddOpenEnds.Items.Add("None");
            _ddOpenEnds.Items.Add("Position");
            _ddOpenEnds.Items.Add("Tangency");
            _ddOpenEnds.Items.Add("Curvature");
            _ddOpenEnds.Items.Add("G3");
            _ddOpenEnds.SelectedIndex = Math.Max(0, Math.Min(4, SmoothCrvJointsOptions.PreserveOpenEnds));

            _txtMinKink = new TextBox { Text = SmoothCrvJointsOptions.MinKinkAngle.ToString("G") };

            _ddLineMode = new DropDown();
            _ddLineMode.Items.Add("Lock");
            _ddLineMode.Items.Add("Keep as line");
            _ddLineMode.Items.Add("Convert to NURBS");
            _ddLineMode.SelectedIndex = Math.Max(0, Math.Min(2, SmoothCrvJointsOptions.LineMode));

            _ddArcMode = new DropDown();
            _ddArcMode.Items.Add("Lock");
            _ddArcMode.Items.Add("Keep as arc");
            _ddArcMode.Items.Add("Convert to NURBS");
            _ddArcMode.SelectedIndex = Math.Max(0, Math.Min(2, SmoothCrvJointsOptions.ArcMode));

            _ddNurbsMode = new DropDown();
            _ddNurbsMode.Items.Add("Lock");
            _ddNurbsMode.Items.Add("Extend/Trim");
            _ddNurbsMode.Items.Add("Deform");
            _ddNurbsMode.SelectedIndex = Math.Max(0, Math.Min(2, SmoothCrvJointsOptions.NurbsMode));

            _initDevTolText = FormatUtils.FormatForInput(SmoothCrvJointsOptions.DevTol, prec);
            _initMaxGapText = FormatUtils.FormatForInput(SmoothCrvJointsOptions.MaxJoinGap, prec);
            _initPosTolText = FormatUtils.FormatForInput(SmoothCrvJointsOptions.PosTol, prec);
            _initAngleTolText = FormatUtils.FormatForInput(SmoothCrvJointsOptions.SkipAngleTolDeg, prec);
            _initCurvTolText = FormatUtils.FormatForInput(SmoothCrvJointsOptions.SkipCurvTolPct, prec);

            _chkLimitDev = new CheckBox
            {
                Text = "Max dist dev",
                Checked = SmoothCrvJointsOptions.LimitCrvDev,
                ToolTip = "Maximum perpendicular distance deviation from the original curve."
            };
            _txtDevTol = new TextBox
            {
                Text = _initDevTolText,
                ToolTip = "Maximum perpendicular distance deviation from the original curve."
            };

            _chkJoinCurves = new CheckBox
            {
                Text = "Join max gap",
                Checked = SmoothCrvJointsOptions.JoinSeparateCurves,
                ToolTip = "Join separate selected curves whose endpoints lie within this maximum gap tolerance before smoothing. Uncheck to keep separate curves independent."
            };
            _txtMaxGap = new TextBox
            {
                Text = _initMaxGapText,
                ToolTip = "Maximum endpoint gap bridged when joining separate selected curves."
            };

            // --- GROUP 1: CONTINUITY TOLERANCES ---
            _chkSkipAtCont = new CheckBox
            {
                Text = "Skip if already continuous",
                Checked = SmoothCrvJointsOptions.SkipIfAlreadyAtContinuity
            };
            _txtPosTol = new TextBox { Text = _initPosTolText, Width = 56 };
            _txtAngleTol = new TextBox { Text = _initAngleTolText, Width = 56 };
            _txtCurvTol = new TextBox { Text = _initCurvTolText, Width = 56 };

            // --- GROUP 2: NURBS ---
            _chkIncrAsNeeded = new CheckBox
            {
                Text = "Increase as needed",
                Checked = SmoothCrvJointsOptions.IncrAsNeeded != 2
            };
            _rbDeg = new RadioButton { Text = "Deg" };
            _rbSpan = new RadioButton(_rbDeg) { Text = "Span count" };
            if (SmoothCrvJointsOptions.IncrAsNeeded == 1) _rbSpan.Checked = true;
            else _rbDeg.Checked = true;

            _chkPreventInflections = new CheckBox
            {
                Text = "Reject added inflections",
                Checked = SmoothCrvJointsOptions.PreventExtraInflections
            };

            _chkPreserveInternalCont = new CheckBox
            {
                Text = "Preserve knot continuity",
                Checked = SmoothCrvJointsOptions.PreserveInternalContinuity
            };
            _lblMaxIntThru = new Label { Text = "up through" };
            _rbIntG2 = new RadioButton { Text = "G2" };
            _rbIntG3 = new RadioButton(_rbIntG2) { Text = "G3" };
            if (SmoothCrvJointsOptions.MaxInternalContinuity == 3) _rbIntG3.Checked = true;
            else _rbIntG2.Checked = true;

            // --- GROUP 3: DIAGNOSTICS & VIEWPORT OVERLAYS ---
            _ddJointPins = new DropDown
            {
                ToolTip = "Filter true-joint continuity dots in the viewport (Unmet / fallback hides intentional sharp corners and joints that reached target continuity)."
            };
            _ddJointPins.Items.Add("All");
            _ddJointPins.Items.Add("Unmet / fallback");
            _ddJointPins.Items.Add("Off");
            _ddJointPins.SelectedIndex = Math.Max(0, Math.Min(2, SmoothCrvJointsOptions.JointPinMode));
            _ddJointPins.SelectedIndexChanged += OnOverlaySettingChanged;

            _chkInternalKnotDots = new CheckBox
            {
                Text = "Internal knots",
                Checked = SmoothCrvJointsOptions.ShowInternalKnotDots,
                ToolTip = "Show continuity dots at internal knots of multi-span NURBS segments."
            };
            _chkInternalKnotDots.CheckedChanged += OnOverlaySettingChanged;

            _chkShowMaxDevCallout = new CheckBox
            {
                Text = "Show max dev callout",
                Checked = SmoothCrvJointsOptions.ShowMaxDevCallout,
                ToolTip = "Draw a marker, deviation vector, and label at the worst-case deviation point in the viewport."
            };
            _chkShowMaxDevCallout.CheckedChanged += OnOverlaySettingChanged;

            _chkShowControlPolygons = new CheckBox
            {
                Text = "Show control polygons",
                Checked = SmoothCrvJointsOptions.ShowControlPolygons,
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
                Checked = SmoothCrvJointsOptions.ReportToClipboard,
                ToolTip = "Also copy the report text to the system Clipboard."
            };

            _chkDebug = new CheckBox
            {
                Text = "Print debug log",
                Checked = SmoothCrvJointsOptions.Debug,
                ToolTip = "Print detailed per-joint solver trace messages to Command History."
            };

            _btnResetDefaults = new Button
            {
                Text = "Reset defaults",
                ToolTip = "Restore all options and tolerances to their default values for the active document."
            };
            _btnResetDefaults.Click += OnResetDefaultsClicked;

            // --- BOTTOM PINNED CONTROLS ---
            _rblState = new RadioButtonList { Orientation = Orientation.Horizontal, Spacing = new Size(8, 0) };
            _rblState.Items.Add(new ListItem { Text = "Apply smoothing", Key = "On" });
            _rblState.Items.Add(new ListItem { Text = "Original", Key = "Off" });
            _rblState.SelectedKey = "On";

            _lblProcessedCount = new Label { Text = "Modified 0/0 curve(s).", VerticalAlignment = VerticalAlignment.Center };
            _lblPendingStatus = new Label { Text = "Cancelled.", VerticalAlignment = VerticalAlignment.Center };
            _lblMaxDev = new Label
            {
                Text = "Max dev: 0.0",
                TextColor = Colors.DimGray,
                Cursor = Cursors.Pointer,
                ToolTip = "Left-click: toggle Max dev viewport callout. Right-click: zoom active viewport to Max dev location."
            };
            _lblMaxDev.MouseUp += OnMaxDevLabelMouseUp;
            _lblInflections = new Label { Text = "Inflections: 0->0", TextColor = Colors.DimGray };
            _lblMinRadius = new Label { Text = "Min radius: (None)->(None)", TextColor = Colors.DimGray };

            _progressBar = new ProgressBar { MinValue = 0, MaxValue = Math.Max(1, _inputCurves.Count * ProgressStepsPerChain), Value = 0, Height = 14 };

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
                ToolTip = "Run the joint smoothing solver."
            };
            _btnSolve.Click += (s, e) => SchedulePreview(false);

            _swatchFont = new Font(SystemFont.Bold, 8);

            _txtPreviewThk = new TextBox
            {
                Text = SmoothCrvJointsOptions.PreviewThickness.ToString(),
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

            _chkDeleteInput = new CheckBox { Text = "Delete input", Checked = SmoothCrvJointsOptions.DeleteInput };

            _chkDuplicateAttributes = new CheckBox
            {
                Text = "Duplicate attributes",
                Checked = SmoothCrvJointsOptions.DuplicateAttributes,
                Enabled = !(_chkDeleteInput.Checked ?? true),
                ToolTip = "When Delete input is unchecked, copy the input curve's layer and object attributes to the new curve. When unchecked, use default attributes on the current layer."
            };
            _chkDeleteInput.CheckedChanged += (s, e) =>
            {
                _chkDuplicateAttributes.Enabled = !(_chkDeleteInput.Checked ?? false);
            };

            // No fixed Width so OK and Cancel equally widen to fill the full dialog width
            _btnOk = new Button { Text = "OK", Enabled = false };
            _btnOk.Click += OnOkClicked;

            _btnCancel = new Button { Text = "Cancel" };
            _btnCancel.Click += (s, e) => { Result = false; Close(); };

            // --- EVENT SUBSCRIPTIONS ---
            _ddContinuity.SelectedIndexChanged += OnOptionChanged;
            _ddOpenEnds.SelectedIndexChanged += OnOptionChanged;
            _ddLineMode.SelectedIndexChanged += OnOptionChanged;
            _ddArcMode.SelectedIndexChanged += OnOptionChanged;
            _ddNurbsMode.SelectedIndexChanged += OnOptionChanged;
            _chkLimitDev.CheckedChanged += OnOptionChanged;
            _chkJoinCurves.CheckedChanged += OnOptionChanged;

            _chkSkipAtCont.CheckedChanged += OnOptionChanged;
            _chkIncrAsNeeded.CheckedChanged += OnOptionChanged;
            _rbDeg.CheckedChanged += OnOptionChanged;
            _rbSpan.CheckedChanged += OnOptionChanged;
            _chkPreventInflections.CheckedChanged += OnOptionChanged;
            _chkPreserveInternalCont.CheckedChanged += OnOptionChanged;
            _rbIntG2.CheckedChanged += OnOptionChanged;
            _rbIntG3.CheckedChanged += OnOptionChanged;
            _chkDebug.CheckedChanged += (s, e) =>
            {
                if (!_isSuppressingOptionEvents && !_isClosingOrClosed &&
                    (_chkDebug.Checked ?? false) && _rblState.SelectedKey == "On")
                    SchedulePreview(true);
            };

            _rblState.SelectedIndexChanged += OnOptionChanged;

            _txtMinKink.TextChanged += OnToleranceTextChanged;
            _txtDevTol.TextChanged += OnToleranceTextChanged;
            _txtMaxGap.TextChanged += OnToleranceTextChanged;
            _txtPosTol.TextChanged += OnToleranceTextChanged;
            _txtAngleTol.TextChanged += OnToleranceTextChanged;
            _txtCurvTol.TextChanged += OnToleranceTextChanged;

            _txtPreviewThk.TextChanged += OnPreviewThkChanged;

            DefaultButton = _btnOk;
            AbortButton = _btnCancel;

            UpdateControlStates();
        }

        private void SetupLayout()
        {
            // 1. TOP (FIXED, NON-SCROLLABLE) SECTION
            var topGrid = new TableLayout { Spacing = new Size(5, 3) };
            topGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Continuity", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_ddContinuity, true)));
            topGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Open ends", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_ddOpenEnds, true)));
            topGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Min kink (°)", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_txtMinKink, true)));
            topGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Lines", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_ddLineMode, true)));
            topGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Arcs", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_ddArcMode, true)));
            topGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "NURBS", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_ddNurbsMode, true)));
            topGrid.Rows.Add(new TableRow(new TableCell(_chkLimitDev, false), new TableCell(_txtDevTol, true)));
            topGrid.Rows.Add(new TableRow(new TableCell(_chkJoinCurves, false), new TableCell(_txtMaxGap, true)));
            _topSection = topGrid;

            // 2. ALWAYS-VISIBLE "MORE SETTINGS" HEADER (FIXED ABOVE SCROLL AREA)
            _moreSettingsHeader = new Panel
            {
                Padding = new Padding(0, 4, 0, 0),
                Content = CreateSectionHeader("More Settings", bold: true)
            };

            // 3. MIDDLE AUTO-SCROLLING AREA WITH 3 COLLAPSIBLE EXPANDERS
            // 3a. Continuity tolerances
            var skipGrid = new TableLayout { Spacing = new Size(5, 3), Padding = new Padding(14, 2, 0, 2) };
            skipGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Position", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_txtPosTol, false), null));
            skipGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Angle (°)", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_txtAngleTol, false), null));
            skipGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Curvature (%)", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_txtCurvTol, false), null));

            var contTolStack = new StackLayout
            {
                Padding = new Padding(0, 3, 2, 4),
                Spacing = 4,
                Items =
                {
                    _chkSkipAtCont,
                    skipGrid
                }
            };
            _contTolContent = contTolStack;

            _expContinuityTolerances = new Expander
            {
                Header = CreateSectionHeader("Continuity tolerances", bold: false),
                Expanded = false,
                Content = contTolStack
            };

            // 3b. NURBS
            var incrChoicesRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 10,
                Padding = new Padding(14, 0, 0, 0),
                Items = { _rbDeg, _rbSpan }
            };

            var intContChoicesRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 6,
                VerticalContentAlignment = VerticalAlignment.Center,
                Padding = new Padding(14, 0, 0, 0),
                Items = { _lblMaxIntThru, _rbIntG2, _rbIntG3 }
            };

            var nurbsStack = new StackLayout
            {
                Padding = new Padding(0, 3, 2, 4),
                Spacing = 4,
                Items =
                {
                    _chkIncrAsNeeded,
                    incrChoicesRow,
                    _chkPreventInflections,
                    _chkPreserveInternalCont,
                    intContChoicesRow
                }
            };
            _nurbsContent = nurbsStack;

            _expNurbs = new Expander
            {
                Header = CreateSectionHeader("NURBS", bold: false),
                Expanded = false,
                Content = nurbsStack
            };

            // 3c. Preview (aligned with ccSimplifyCrv Preview tab)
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
                        new TableCell(_ddJointPins, true)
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

            var previewStack = new StackLayout
            {
                Padding = new Padding(0, 3, 2, 4),
                Spacing = 4,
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
            _previewContent = previewStack;

            _expPreview = new Expander
            {
                Header = CreateSectionHeader("Preview", bold: false),
                Expanded = false,
                Content = previewStack
            };

            // 3d. Utility (aligned with ccSimplifyCrv Utility tab)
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

            var utilityStack = new StackLayout
            {
                Padding = new Padding(0, 3, 2, 4),
                Spacing = 4,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    reportRow,
                    _chkDebug,
                    CreateCenteredHairline(),
                    resetRow
                }
            };
            _utilityContent = utilityStack;

            _expUtility = new Expander
            {
                Header = CreateSectionHeader("Utility", bold: false),
                Expanded = false,
                Content = utilityStack
            };

            var scrollContent = new StackLayout
            {
                Padding = new Padding(2, 2, 4, 4),
                Spacing = 4,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    _expContinuityTolerances,
                    _expNurbs,
                    _expPreview,
                    _expUtility
                }
            };

            _scrollArea = new Scrollable
            {
                Border = BorderType.None,
                ExpandContentWidth = true,
                ExpandContentHeight = false,
                MinimumSize = new Size(0, 128),
                Content = scrollContent
            };

            // 4. BOTTOM (FIXED, NON-SCROLLABLE) SECTION
            var jointTable = BuildFixedJointTable();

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
                Content = _lblProcessedCount
            };

            // Equal 50/50 split filling full dialog width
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

            var bottomStack = new StackLayout
            {
                Spacing = 3,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    _rblState,
                    new Panel { Height = 1, BackgroundColor = Colors.LightGrey },
                    _statusSlot,
                    _lblMaxDev,
                    _lblInflections,
                    _lblMinRadius,
                    jointTable,
                    new Panel { Height = 1, BackgroundColor = Colors.LightGrey },
                    new StackLayout
                    {
                        Orientation = Orientation.Horizontal,
                        Spacing = 12,
                        VerticalContentAlignment = VerticalAlignment.Center,
                        Items = { _chkDeleteInput, _chkDuplicateAttributes }
                    },
                    okCancelRow
                }
            };
            _bottomSection = bottomStack;

            // Root layout: Fixed Top | Fixed "More Settings" Header | Auto-Scrolling Expanders | Fixed Bottom
            Content = new TableLayout
            {
                Spacing = new Size(0, 5),
                Rows =
                {
                    new TableRow(new TableCell(_topSection, true)),
                    new TableRow(new TableCell(_moreSettingsHeader, true)),
                    new TableRow(new TableCell(_scrollArea, true)) { ScaleHeight = true },
                    new TableRow(new Panel { Height = 1, BackgroundColor = Colors.LightGrey }),
                    new TableRow(new TableCell(_bottomSection, true))
                }
            };
        }

        private TableLayout BuildFixedJointTable()
        {
            string[] rowNames = { "Gap", "G0", "G1", "G2", "G3+", "G∞" };
            int count = rowNames.Length;

            _jointRowNameLabels = new Label[count];
            _jointRowInitLabels = new Label[count];
            _jointRowFinalLabels = new Label[count];
            _jointRowDeltaLabels = new Label[count];

            Font regFont = new Font(SystemFont.Default, 9);
            Font boldFont = new Font(SystemFont.Bold, 9);

            var table = new TableLayout { Spacing = new Size(8, 1) };
            table.Rows.Add(new TableRow(
                new Label { Text = "Joints", Font = boldFont },
                new Label { Text = "Init", Font = boldFont, TextAlignment = TextAlignment.Right },
                new Label { Text = "Final", Font = boldFont, TextAlignment = TextAlignment.Right },
                new Label { Text = "Delta", Font = boldFont, TextAlignment = TextAlignment.Right },
                null
            ));

            for (int i = 0; i < count; i++)
            {
                _jointRowNameLabels[i] = new Label { Text = "  " + rowNames[i], Font = regFont, TextColor = Colors.Gray };
                _jointRowInitLabels[i] = new Label { Text = "0", Font = regFont, TextAlignment = TextAlignment.Right, TextColor = Colors.Gray };
                _jointRowFinalLabels[i] = new Label { Text = "0", Font = regFont, TextAlignment = TextAlignment.Right, TextColor = Colors.Gray };
                _jointRowDeltaLabels[i] = new Label { Text = "0", Font = regFont, TextAlignment = TextAlignment.Right, TextColor = Colors.Gray };

                table.Rows.Add(new TableRow(
                    _jointRowNameLabels[i],
                    _jointRowInitLabels[i],
                    _jointRowFinalLabels[i],
                    _jointRowDeltaLabels[i],
                    null
                ));
            }

            return table;
        }

        private void UpdateFixedJointTable(JointStats inJ, JointStats outJ)
        {
            if (inJ == null || outJ == null) return;

            int[] inVals = { inJ.Gap, inJ.G0, inJ.G1, inJ.G2, inJ.G3Plus, inJ.GInf };
            int[] outVals = { outJ.Gap, outJ.G0, outJ.G1, outJ.G2, outJ.G3Plus, outJ.GInf };

            for (int i = 0; i < inVals.Length; i++)
            {
                int v0 = inVals[i];
                int v1 = outVals[i];
                int delta = v1 - v0;
                string deltaStr = delta > 0 ? $"+{delta}" : delta.ToString();

                bool isEmpty = (v0 == 0 && v1 == 0);
                Color rowColor = isEmpty ? Colors.Gray : SystemColors.ControlText;

                _jointRowNameLabels[i].TextColor = rowColor;
                _jointRowInitLabels[i].Text = v0.ToString();
                _jointRowInitLabels[i].TextColor = rowColor;
                _jointRowFinalLabels[i].Text = v1.ToString();
                _jointRowFinalLabels[i].TextColor = rowColor;
                _jointRowDeltaLabels[i].Text = deltaStr;
                _jointRowDeltaLabels[i].TextColor = rowColor;
            }
        }

        private void DimJointTablePending()
        {
            for (int i = 0; i < _jointRowNameLabels.Length; i++)
            {
                _jointRowNameLabels[i].TextColor = Colors.Gray;
                _jointRowInitLabels[i].TextColor = Colors.Gray;
                _jointRowFinalLabels[i].TextColor = Colors.Gray;
                _jointRowDeltaLabels[i].TextColor = Colors.Gray;
            }
        }

        private double GetEffectiveTolerance(TextBox tb, string initialFormattedText, double exactOptionValue)
        {
            if (tb.Text == initialFormattedText) return exactOptionValue;
            return double.Parse(tb.Text);
        }

        private int GetPreviewThickness()
        {
            if (int.TryParse(_txtPreviewThk.Text, out int v) && v >= 1 && v <= 100)
                return v;
            return SmoothCrvJointsOptions.PreviewThickness;
        }

        private void OnPreviewThkChanged(object sender, EventArgs e)
        {
            if (_isUpdatingTextProgrammatically) return;
            if (int.TryParse(_txtPreviewThk.Text, out int val) && val >= 1 && val <= 100)
            {
                _txtPreviewThk.BackgroundColor = Colors.White;
                SmoothCrvJointsOptions.PreviewThickness = val;
                SyncConduitSettings();
                RhinoDoc.ActiveDoc?.Views.Redraw();
            }
            else
            {
                _txtPreviewThk.BackgroundColor = Colors.LightPink;
            }
        }

        private void OnOptionChanged(object sender, EventArgs e)
        {
            if (_isSuppressingOptionEvents || _isClosingOrClosed) return;
            UpdateControlStates();
            SchedulePreview(true);
        }

        private void OnOverlaySettingChanged(object sender, EventArgs e)
        {
            if (_isSuppressingOptionEvents || _isClosingOrClosed) return;
            SmoothCrvJointsOptions.JointPinMode = Math.Max(0, Math.Min(2, _ddJointPins.SelectedIndex));
            SmoothCrvJointsOptions.ShowInternalKnotDots = _chkInternalKnotDots.Checked ?? true;
            SmoothCrvJointsOptions.ShowMaxDevCallout = _chkShowMaxDevCallout.Checked ?? true;
            SmoothCrvJointsOptions.ShowControlPolygons = _chkShowControlPolygons.Checked ?? true;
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
            SmoothCrvJointsOptions.ResetToDefaults(RhinoDoc.ActiveDoc);

            int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;

            _isUpdatingTextProgrammatically = true;
            _isSuppressingOptionEvents = true;
            try
            {
                _initDevTolText = FormatUtils.FormatForInput(SmoothCrvJointsOptions.DevTol, prec);
                _initMaxGapText = FormatUtils.FormatForInput(SmoothCrvJointsOptions.MaxJoinGap, prec);
                _initPosTolText = FormatUtils.FormatForInput(SmoothCrvJointsOptions.PosTol, prec);
                _initAngleTolText = FormatUtils.FormatForInput(SmoothCrvJointsOptions.SkipAngleTolDeg, prec);
                _initCurvTolText = FormatUtils.FormatForInput(SmoothCrvJointsOptions.SkipCurvTolPct, prec);

                _rblState.SelectedKey = "On";
                _ddContinuity.SelectedIndex = Math.Max(0, Math.Min(4, SmoothCrvJointsOptions.ContinuityMode));
                _ddOpenEnds.SelectedIndex = Math.Max(0, Math.Min(4, SmoothCrvJointsOptions.PreserveOpenEnds));

                _txtMinKink.Text = SmoothCrvJointsOptions.MinKinkAngle.ToString("G");
                _txtMinKink.BackgroundColor = Colors.White;

                _ddLineMode.SelectedIndex = Math.Max(0, Math.Min(2, SmoothCrvJointsOptions.LineMode));
                _ddArcMode.SelectedIndex = Math.Max(0, Math.Min(2, SmoothCrvJointsOptions.ArcMode));
                _ddNurbsMode.SelectedIndex = Math.Max(0, Math.Min(2, SmoothCrvJointsOptions.NurbsMode));

                _chkLimitDev.Checked = SmoothCrvJointsOptions.LimitCrvDev;
                _txtDevTol.Text = _initDevTolText;
                _txtDevTol.BackgroundColor = Colors.White;

                _chkJoinCurves.Checked = SmoothCrvJointsOptions.JoinSeparateCurves;
                _txtMaxGap.Text = _initMaxGapText;
                _txtMaxGap.BackgroundColor = Colors.White;

                _chkIncrAsNeeded.Checked = SmoothCrvJointsOptions.IncrAsNeeded != 2;
                if (SmoothCrvJointsOptions.IncrAsNeeded == 1) _rbSpan.Checked = true;
                else _rbDeg.Checked = true;

                _chkPreventInflections.Checked = SmoothCrvJointsOptions.PreventExtraInflections;
                _chkPreserveInternalCont.Checked = SmoothCrvJointsOptions.PreserveInternalContinuity;
                if (SmoothCrvJointsOptions.MaxInternalContinuity == 3) _rbIntG3.Checked = true;
                else _rbIntG2.Checked = true;

                _chkSkipAtCont.Checked = SmoothCrvJointsOptions.SkipIfAlreadyAtContinuity;
                _txtPosTol.Text = _initPosTolText;
                _txtPosTol.BackgroundColor = Colors.White;
                _txtAngleTol.Text = _initAngleTolText;
                _txtAngleTol.BackgroundColor = Colors.White;
                _txtCurvTol.Text = _initCurvTolText;
                _txtCurvTol.BackgroundColor = Colors.White;

                _txtPreviewThk.Text = SmoothCrvJointsOptions.PreviewThickness.ToString();
                _txtPreviewThk.BackgroundColor = Colors.White;

                _ddJointPins.SelectedIndex = Math.Max(0, Math.Min(2, SmoothCrvJointsOptions.JointPinMode));
                _chkInternalKnotDots.Checked = SmoothCrvJointsOptions.ShowInternalKnotDots;
                _chkShowMaxDevCallout.Checked = SmoothCrvJointsOptions.ShowMaxDevCallout;
                _chkShowControlPolygons.Checked = SmoothCrvJointsOptions.ShowControlPolygons;

                _chkDeleteInput.Checked = SmoothCrvJointsOptions.DeleteInput;
                _chkDuplicateAttributes.Checked = SmoothCrvJointsOptions.DuplicateAttributes;
            }
            finally
            {
                _isSuppressingOptionEvents = false;
                _isUpdatingTextProgrammatically = false;
            }

            UpdateControlStates();
            SyncConduitSettings();
            SchedulePreview(true);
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

            _statusSlot.Content = _lblProcessedCount;
            _lblProcessedCount.Text = "Waiting for input...";
            _lblMaxDev.Text = "Max dev: ...";
            _lblInflections.Text = "Inflections: ...";
            _lblMinRadius.Text = "Min radius: ...";
            DimJointTablePending();

            _typingTimer.Stop();
            _typingTimer.Start();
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

                    if (val <= 0.0)
                    {
                        backingVal = defaultVal;
                        initText = FormatUtils.FormatForInput(defaultVal, prec);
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
                    if (val <= 0.0)
                    {
                        tb.Text = defaultVal.ToString("G");
                        tb.CaretIndex = 0;
                    }
                    tb.BackgroundColor = Colors.White;
                    return true;
                }

                double devOpt = SmoothCrvJointsOptions.DevTol;
                double gapOpt = SmoothCrvJointsOptions.MaxJoinGap;
                double posOpt = SmoothCrvJointsOptions.PosTol;
                double angOpt = SmoothCrvJointsOptions.SkipAngleTolDeg;
                double crvOpt = SmoothCrvJointsOptions.SkipCurvTolPct;

                allValid &= ProcessSimpleBox(_txtMinKink, 5.0);
                allValid &= ProcessExactBox(_txtDevTol, ref _initDevTolText, ref devOpt, SmoothCrvJointsOptions.GetDefaultDevTol());
                allValid &= ProcessExactBox(_txtMaxGap, ref _initMaxGapText, ref gapOpt, SmoothCrvJointsOptions.GetDefaultMaxJoinGap());
                allValid &= ProcessExactBox(_txtPosTol, ref _initPosTolText, ref posOpt, SmoothCrvJointsOptions.GetDefaultPosTol());
                allValid &= ProcessExactBox(_txtAngleTol, ref _initAngleTolText, ref angOpt, SmoothCrvJointsOptions.GetDefaultAngleTolDeg());
                allValid &= ProcessExactBox(_txtCurvTol, ref _initCurvTolText, ref crvOpt, SmoothCrvJointsOptions.GetDefaultCurvMagTolPct());

                SmoothCrvJointsOptions.DevTol = devOpt;
                SmoothCrvJointsOptions.MaxJoinGap = gapOpt;
                SmoothCrvJointsOptions.PosTol = posOpt;
                SmoothCrvJointsOptions.SkipAngleTolDeg = angOpt;
                SmoothCrvJointsOptions.SkipCurvTolPct = crvOpt;

                _isUpdatingTextProgrammatically = false;
                if (allValid) SchedulePreview(true);
                else SetPreviewRequired("Invalid tolerance.", canSolve: false);
            });
        }

        private void UpdateControlStates()
        {
            bool applyOn = _rblState.SelectedKey == "On";

            _ddContinuity.Enabled = applyOn;
            _ddOpenEnds.Enabled = applyOn;
            _txtMinKink.Enabled = applyOn;
            _ddLineMode.Enabled = applyOn;
            _ddArcMode.Enabled = applyOn;
            _ddNurbsMode.Enabled = applyOn;

            _chkLimitDev.Enabled = applyOn;
            _txtDevTol.Enabled = applyOn && (_chkLimitDev.Checked ?? false);
            _chkJoinCurves.Enabled = applyOn;
            _txtMaxGap.Enabled = applyOn && (_chkJoinCurves.Checked ?? false);

            bool canDeformNurbs = applyOn &&
                                  (_ddNurbsMode.SelectedIndex == 2 ||
                                   _ddLineMode.SelectedIndex == 2 ||
                                   _ddArcMode.SelectedIndex == 2);

            _chkIncrAsNeeded.Enabled = canDeformNurbs;
            bool incrChecked = canDeformNurbs && (_chkIncrAsNeeded.Checked ?? false);
            _rbDeg.Enabled = incrChecked;
            _rbSpan.Enabled = incrChecked;

            _chkPreventInflections.Enabled = canDeformNurbs;
            _chkPreserveInternalCont.Enabled = canDeformNurbs;

            bool preserveChecked = canDeformNurbs && (_chkPreserveInternalCont.Checked ?? false);
            _lblMaxIntThru.Enabled = preserveChecked;
            _rbIntG2.Enabled = preserveChecked;
            _rbIntG3.Enabled = preserveChecked;

            _chkSkipAtCont.Enabled = applyOn;
            bool skipChecked = applyOn && (_chkSkipAtCont.Checked ?? false);
            _txtPosTol.Enabled = skipChecked;
            _txtAngleTol.Enabled = skipChecked;
            _txtCurvTol.Enabled = skipChecked && _ddContinuity.SelectedIndex >= 1;
            _chkDebug.Enabled = applyOn;

            if (_chkDuplicateAttributes != null)
                _chkDuplicateAttributes.Enabled = !(_chkDeleteInput?.Checked ?? true);
        }

        private bool ValidateTolerances()
        {
            if (!double.TryParse(_txtMinKink.Text, out double mk) || mk <= 0.0) return false;
            if (!double.TryParse(_txtDevTol.Text, out double d) || d <= 0.0) return false;
            if (!double.TryParse(_txtMaxGap.Text, out double g) || g <= 0.0) return false;
            if (!double.TryParse(_txtPosTol.Text, out double p) || p <= 0.0) return false;
            if (!double.TryParse(_txtAngleTol.Text, out double a) || a <= 0.0) return false;
            if (!double.TryParse(_txtCurvTol.Text, out double c) || c <= 0.0) return false;
            return true;
        }

        private bool IsInputCurve(Curve c)
        {
            if (c == null || _inputCurves == null) return false;
            for (int i = 0; i < _inputCurves.Count; i++)
            {
                if (ReferenceEquals(_inputCurves[i], c)) return true;
            }
            return false;
        }

        private void DisposePreviousResults()
        {
            _conduit.PreviewCurves = null;
            ApplyConduitCallout(MaxDevCalloutInfo.None, 0.0);
            if (ResultCurves != null)
            {
                foreach (var c in ResultCurves)
                {
                    if (c != null && !IsInputCurve(c))
                        c.Dispose();
                }
                ResultCurves.Clear();
            }
            CurveWasModified?.Clear();
            ResultGroupSourceIndices?.Clear();
        }

        private void SetPreviewRequired(string message, bool canSolve = true)
        {
            _previewPending = true;
            _btnOk.Enabled = false;
            ApplyConduitCallout(MaxDevCalloutInfo.None, 0.0);

            _lblPendingStatus.Text = message;
            _btnSolve.Enabled = canSolve;
            _statusSlot.Content = _solvePendingRow;
            _lblMaxDev.Text = "Max dev: --";
            _lblInflections.Text = "Inflections: --";
            _lblMinRadius.Text = "Min radius: --";
            DimJointTablePending();
        }

        private void ClearPreviewPending(int processedCount, int modifiedCount, double maxDev, bool anyMultiJoined = false, double solveTimeSeconds = -1.0)
        {
            _previewPending = false;

            int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;
            _statusSlot.Content = _lblProcessedCount;
            string timeSuffix = string.Empty;
            if (solveTimeSeconds >= 0.0)
            {
                string timeText = solveTimeSeconds < 0.05
                    ? "<0.1"
                    : solveTimeSeconds.ToString("F1", CultureInfo.InvariantCulture);
                timeSuffix = $" in {timeText} s";
            }
            _lblProcessedCount.Text = anyMultiJoined
                ? $"Modified {modifiedCount}/{processedCount} chain(s) ({_inputCurves.Count} in){timeSuffix}."
                : $"Modified {modifiedCount}/{processedCount} curve(s){timeSuffix}.";
            _lblMaxDev.Text = $"Max dev: {FormatUtils.FormatForReport(maxDev, prec)}";
        }

        private static List<List<int>> CloneGroupIndices(IList<List<int>> src)
        {
            var outList = new List<List<int>>(src?.Count ?? 0);
            if (src == null) return outList;
            for (int i = 0; i < src.Count; i++)
                outList.Add(new List<int>(src[i]));
            return outList;
        }

        private void EnsureBaselineMetrics()
        {
            if (_hasBaselineMetrics) return;

            _baselineInJoints = JointStats.Analyze(_inputCurves);
            _baselineInStats = CurveStats.Analyze(_inputCurves);

            int infPre = 0;
            double? radPre = null;
            foreach (var c in _inputCurves)
            {
                CurveProgressScope.ThrowIfAborted();
                if (c == null) continue;
                infPre += c.InflectionPoints()?.Length ?? 0;
                CurveProgressScope.ThrowIfAborted();
                double? r = RadiusMinimaMath.GetMinimumRadius(c);
                if (r.HasValue) radPre = radPre.HasValue ? Math.Min(radPre.Value, r.Value) : r.Value;
            }
            _baselineInfPre = infPre;
            _baselineMinRadPre = radPre;
            _hasBaselineMetrics = true;
        }

        private static void EvaluateCurveSetMetrics(IList<Curve> curves, out int infCount, out double? minRad)
        {
            infCount = 0;
            minRad = null;
            if (curves == null) return;

            for (int i = 0; i < curves.Count; i++)
            {
                CurveProgressScope.ThrowIfAborted();
                Curve c = curves[i];
                if (c == null) continue;
                infCount += c.InflectionPoints()?.Length ?? 0;
                CurveProgressScope.ThrowIfAborted();
                double? r = RadiusMinimaMath.GetMinimumRadius(c);
                if (r.HasValue) minRad = minRad.HasValue ? Math.Min(minRad.Value, r.Value) : r.Value;
            }
        }

        private void ApplyMetricLabels(int infPre, int infPost, double? radPre, double? radPost)
        {
            _lastInfPre = infPre;
            _lastInfPost = infPost;
            _lastMinRadPre = radPre;
            _lastMinRadPost = radPost;

            int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;
            string sRadPre = radPre.HasValue ? FormatUtils.FormatForReport(radPre.Value, prec) : "(None)";
            string sRadPost = radPost.HasValue ? FormatUtils.FormatForReport(radPost.Value, prec) : "(None)";
            _lblInflections.Text = $"Inflections: {infPre}->{infPost}";
            _lblMinRadius.Text = $"Min radius: {sRadPre}->{sRadPost}";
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
        }

        private string BuildPreviewCacheKey()
        {
            if (_rblState.SelectedKey == "Off")
                return OriginalCacheKey;

            var inv = CultureInfo.InvariantCulture;
            int contMode = _ddContinuity.SelectedIndex;
            int openEnds = _ddOpenEnds.SelectedIndex;
            double minKink = double.Parse(_txtMinKink.Text);
            int lm = _ddLineMode.SelectedIndex;
            int am = _ddArcMode.SelectedIndex;
            int nm = _ddNurbsMode.SelectedIndex;

            var sb = new StringBuilder(128);
            sb.Append("C:").Append(contMode)
              .Append("|O:").Append(openEnds)
              .Append("|K:").Append(minKink.ToString("R", inv))
              .Append("|M:").Append(lm).Append(':').Append(am).Append(':').Append(nm);

            if (_chkLimitDev.Checked == true)
            {
                double devTol = GetEffectiveTolerance(_txtDevTol, _initDevTolText, SmoothCrvJointsOptions.DevTol);
                sb.Append("|D:").Append(devTol.ToString("R", inv));
            }
            else
            {
                sb.Append("|D:off");
            }

            if (_chkJoinCurves.Checked == true)
            {
                double joinGap = GetEffectiveTolerance(_txtMaxGap, _initMaxGapText, SmoothCrvJointsOptions.MaxJoinGap);
                sb.Append("|JG:").Append(joinGap.ToString("R", inv));
            }
            else
            {
                sb.Append("|JG:off");
            }

            bool canDeform = (nm == 2 || lm == 2 || am == 2);
            if (canDeform)
            {
                int incr = (_chkIncrAsNeeded.Checked == true) ? (_rbDeg.Checked ? 0 : 1) : 2;
                bool prevInf = _chkPreventInflections.Checked == true;
                bool presInt = _chkPreserveInternalCont.Checked == true;
                int maxInt = presInt ? (_rbIntG3.Checked ? 3 : 2) : 0;
                sb.Append("|N:").Append(incr)
                  .Append(':').Append(prevInf ? '1' : '0')
                  .Append(':').Append(presInt ? '1' : '0')
                  .Append(':').Append(maxInt);
            }

            if (_chkSkipAtCont.Checked == true)
            {
                double posTol = GetEffectiveTolerance(_txtPosTol, _initPosTolText, SmoothCrvJointsOptions.PosTol);
                double skipAng = GetEffectiveTolerance(_txtAngleTol, _initAngleTolText, SmoothCrvJointsOptions.SkipAngleTolDeg);
                sb.Append("|S:").Append(posTol.ToString("R", inv))
                  .Append(':').Append(skipAng.ToString("R", inv));
                if (contMode >= 1)
                {
                    double skipCurv = GetEffectiveTolerance(_txtCurvTol, _initCurvTolText, SmoothCrvJointsOptions.SkipCurvTolPct);
                    sb.Append(':').Append(skipCurv.ToString("R", inv));
                }
            }
            else
            {
                sb.Append("|S:off");
            }

            return sb.ToString();
        }

        private void ApplyCachedEntry(string cacheKey, PreviewCacheEntry entry, bool debugRequested)
        {
            EnsureBaselineMetrics();
            TouchCacheKey(cacheKey);

            ResultCurves = CloneCurveList(entry.Curves);
            CurveWasModified = new List<bool>(entry.CurveWasModified);
            ResultGroupSourceIndices = CloneGroupIndices(entry.GroupSourceIndices);
            MaxDeviation = entry.MaxDev;
            _lastProcessedCount = entry.ProcessedCount;
            _lastModifiedCount = entry.ModifiedCount;
            _lastAnyMultiJoined = entry.AnyMultiJoined;
            _lastInJoints = _baselineInJoints;
            _lastOutJoints = entry.OutJoints;
            _lastInStats = _baselineInStats;
            _lastOutStats = entry.OutStats;
            ApplyMetricLabels(_baselineInfPre, entry.InfPost, _baselineMinRadPre, entry.MinRadPost);

            HasChanges = entry.HasChanges;
            _btnOk.Enabled = HasChanges;

            if (debugRequested && cacheKey != OriginalCacheKey)
            {
                RhinoApp.WriteLine($"[SmoothJoints] Loaded cached result ({entry.ModifiedCount}/{entry.ProcessedCount} modified, MaxDev={entry.MaxDev:E3}).");
            }

            ClearPreviewPending(entry.ProcessedCount, entry.ModifiedCount, entry.MaxDev, entry.AnyMultiJoined, entry.SolveTimeSeconds);
            UpdateFixedJointTable(_lastInJoints, _lastOutJoints);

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
            _lastModifiedCount = 0;

            bool showOriginal = _rblState.SelectedKey == "Off";

            if (showOriginal)
            {
                if (!_hasBaselineMetrics)
                {
                    _progressBar.MaxValue = Math.Max(1, _inputCurves.Count * ProgressStepsPerChain);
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
                                EnsureBaselineMetrics();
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
                    var origCopies = new List<Curve>(_inputCurves.Count);
                    var origModFlags = new List<bool>(_inputCurves.Count);
                    var origSrcGroups = new List<List<int>>(_inputCurves.Count);
                    for (int idx = 0; idx < _inputCurves.Count; idx++)
                    {
                        origCopies.Add(_inputCurves[idx].DuplicateCurve());
                        origModFlags.Add(false);
                        origSrcGroups.Add(new List<int> { idx });
                    }

                    origEntry = new PreviewCacheEntry
                    {
                        Curves = origCopies,
                        CurveWasModified = origModFlags,
                        GroupSourceIndices = origSrcGroups,
                        AnyMultiJoined = false,
                        MaxDev = 0.0,
                        MaxDevCallout = MaxDevCalloutInfo.None,
                        ProcessedCount = _inputCurves.Count,
                        ModifiedCount = 0,
                        SolveTimeSeconds = -1.0,
                        OutJoints = _baselineInJoints,
                        OutStats = _baselineInStats,
                        InfPost = _baselineInfPre,
                        MinRadPost = _baselineMinRadPre,
                        HasChanges = false,
                        HadDebugOutput = true
                    };
                    StoreInPreviewCache(OriginalCacheKey, origEntry);
                }

                ApplyCachedEntry(OriginalCacheKey, origEntry, debugRequested: false);
                return true;
            }

            if (!ValidateTolerances())
            {
                SetPreviewRequired("Invalid tolerance.", canSolve: false);
                return false;
            }

            bool debug = _chkDebug.Checked ?? false;
            string cacheKey = BuildPreviewCacheKey();
            if (_previewCache.TryGetValue(cacheKey, out var cachedEntry) && (!debug || cachedEntry.HadDebugOutput))
            {
                ApplyCachedEntry(cacheKey, cachedEntry, debugRequested: debug);
                return true;
            }

            // Show progress bar + Cancel button immediately BEFORE baseline analysis or chain solving begins
            ResultCurves = new List<Curve>();
            CurveWasModified = new List<bool>();
            ResultGroupSourceIndices = new List<List<int>>();

            _progressBar.MaxValue = Math.Max(1, _inputCurves.Count * ProgressStepsPerChain);
            _progressBar.Value = 0;
            _statusSlot.Content = _solvingRow;
            RhinoApp.Wait();

            bool success = true;
            bool abortedForRestartOrTyping = false;
            var sw = System.Diagnostics.Stopwatch.StartNew();
            long lastUiPumpMs = 0;

            if (!_hasBaselineMetrics)
            {
                using (var baseEsc = new EscapeTracker())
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
                               _cancelSolveRequested || baseEsc.IsCanceled;
                    }

                    bool baseAborted = false;
                    try
                    {
                        using (CurveProgressScope.Push(null, ShouldAbortBaseline))
                        {
                            EnsureBaselineMetrics();
                        }
                    }
                    catch (OperationCanceledException)
                    {
                        baseAborted = true;
                    }

                    if (baseAborted || _isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping ||
                        _cancelSolveRequested || baseEsc.IsCanceled)
                    {
                        if (_isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping)
                            return false;
                        RhinoApp.WriteLine("Calculation cancelled by user.");
                        SetPreviewRequired("Cancelled.");
                        HasChanges = false;
                        _btnOk.Enabled = false;
                        DisposePreviousResults();
                        RhinoDoc.ActiveDoc?.Views.Redraw();
                        return false;
                    }
                }
            }

            int continuityMode = _ddContinuity.SelectedIndex;
            double minKink = double.Parse(_txtMinKink.Text);
            int lineMode = _ddLineMode.SelectedIndex;
            int arcMode = _ddArcMode.SelectedIndex;
            int nurbsMode = _ddNurbsMode.SelectedIndex;
            int openEnds = _ddOpenEnds.SelectedIndex;
            int incr = (_chkIncrAsNeeded.Checked ?? false) ? (_rbDeg.Checked ? 0 : 1) : 2;
            bool limitDev = _chkLimitDev.Checked ?? false;
            double devTol = GetEffectiveTolerance(_txtDevTol, _initDevTolText, SmoothCrvJointsOptions.DevTol);
            bool joinCurves = _chkJoinCurves.Checked ?? true;
            double maxJoinGap = GetEffectiveTolerance(_txtMaxGap, _initMaxGapText, SmoothCrvJointsOptions.MaxJoinGap);
            bool skipAtCont = _chkSkipAtCont.Checked ?? true;
            double posTol = GetEffectiveTolerance(_txtPosTol, _initPosTolText, SmoothCrvJointsOptions.PosTol);
            double skipAng = GetEffectiveTolerance(_txtAngleTol, _initAngleTolText, SmoothCrvJointsOptions.SkipAngleTolDeg);
            double skipCurv = GetEffectiveTolerance(_txtCurvTol, _initCurvTolText, SmoothCrvJointsOptions.SkipCurvTolPct);
            bool prevInf = _chkPreventInflections.Checked ?? true;
            bool presInt = _chkPreserveInternalCont.Checked ?? true;
            int maxInt = _rbIntG3.Checked ? 3 : 2;

            double docAbsTol = CurveConvertUtils.GetDocAbsTol(RhinoDoc.ActiveDoc);
            List<CurveChainGroup> chainGroups = CurveConnectLogic.BuildChainedCurveGroups(
                _inputCurves, joinCurves, maxJoinGap, minKink, docAbsTol);

            _progressBar.MaxValue = Math.Max(1, chainGroups.Count * ProgressStepsPerChain);
            _progressBar.Value = 0;

            try
            {
                using (var escape = new EscapeTracker())
                {
                    int processed = 0;
                    int modified = 0;
                    bool anyMultiJoined = false;

                    foreach (CurveChainGroup grp in chainGroups)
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

                        if (grp.SourceIndices.Count > 1)
                            anyMultiJoined = true;

                        bool forceAssemble = grp.WasJoinedFromMultiple || grp.AnyGapConnected;
                        Curve singleOrig = grp.SourceIndices.Count == 1 ? _inputCurves[grp.SourceIndices[0]] : null;

                        if (debug)
                        {
                            RhinoApp.WriteLine(
                                $"--- Previewing Chain {processed + 1} ({grp.Segments.Count} segment(s) from {grp.SourceIndices.Count} input curve(s)) ---");
                        }

                        int chainIdxSnapshot = processed;

                        void ReportChainProgress(double frac)
                        {
                            if (_isClosingOrClosed) return;
                            long nowMs = sw.ElapsedMilliseconds;
                            int targetVal = Math.Min(
                                _progressBar.MaxValue,
                                chainIdxSnapshot * ProgressStepsPerChain +
                                (int)(Math.Max(0.0, Math.Min(1.0, frac)) * ProgressStepsPerChain));
                            if (targetVal > _progressBar.Value)
                                _progressBar.Value = targetVal;
                            if (nowMs - lastUiPumpMs >= 45)
                            {
                                lastUiPumpMs = nowMs;
                                RhinoApp.Wait();
                            }
                        }

                        bool ShouldAbortChain()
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

                        Curve solved = null;
                        bool wasSolvedModified = false;

                        try
                        {
                            using (CurveProgressScope.Push(ReportChainProgress, ShouldAbortChain))
                            {
                                if (!forceAssemble && singleOrig is PolyCurve origPc)
                                {
                                    Curve pcRes = PolyCurveSmoothingSolver.Solve(
                                        origPc,
                                        continuityMode: continuityMode,
                                        minKinkAngle: minKink,
                                        skipAngleTolDeg: skipAng,
                                        skipCurvTolPct: skipCurv,
                                        devTol: devTol,
                                        skipIfAlreadyAtContinuity: skipAtCont,
                                        limitCrvDev: limitDev,
                                        lineMode: lineMode,
                                        arcMode: arcMode,
                                        nurbsMode: nurbsMode,
                                        incrAsNeeded: incr,
                                        preventExtraInflections: prevInf,
                                        preserveInternalContinuity: presInt,
                                        maxInternalContinuity: maxInt,
                                        preserveOpenEnds: openEnds,
                                        posTol: posTol,
                                        globalRefCurve: null,
                                        globalDevTol: double.MaxValue,
                                        debug: debug);

                                    if (pcRes != null && !ReferenceEquals(pcRes, origPc))
                                    {
                                        solved = pcRes;
                                        wasSolvedModified = true;
                                    }
                                }
                                else
                                {
                                    var chainRes = PolyCurveSmoothingSolver.SolveSegmentChain(
                                        grp.Segments,
                                        isClosedLoop: grp.IsClosedLoop,
                                        forceAssembleResult: forceAssemble,
                                        continuityMode: continuityMode,
                                        minKinkAngle: minKink,
                                        skipAngleTolDeg: skipAng,
                                        skipCurvTolPct: skipCurv,
                                        devTol: devTol,
                                        skipIfAlreadyAtContinuity: skipAtCont,
                                        limitCrvDev: limitDev,
                                        lineMode: lineMode,
                                        arcMode: arcMode,
                                        nurbsMode: nurbsMode,
                                        incrAsNeeded: incr,
                                        preventExtraInflections: prevInf,
                                        preserveInternalContinuity: presInt,
                                        maxInternalContinuity: maxInt,
                                        preserveOpenEnds: openEnds,
                                        posTol: posTol,
                                        debug: debug);

                                    if (chainRes.Modified && chainRes.Result != null)
                                    {
                                        solved = chainRes.Result;
                                        wasSolvedModified = true;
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
                            solved?.Dispose();
                            solved = null;
                            wasSolvedModified = false;
                        }

                        if (_isClosingOrClosed || _restartPreviewRequested || _abortPreviewForTyping)
                        {
                            solved?.Dispose();
                            abortedForRestartOrTyping = true;
                            success = false;
                            break;
                        }

                        if (_cancelSolveRequested || escape.IsCanceled)
                        {
                            solved?.Dispose();
                            RhinoApp.WriteLine("Calculation cancelled by user.");
                            SetPreviewRequired("Cancelled.");
                            success = false;
                            break;
                        }

                        if (wasSolvedModified && solved != null)
                        {
                            var origMembers = new List<Curve>(grp.SourceIndices.Count);
                            for (int m = 0; m < grp.SourceIndices.Count; m++)
                                origMembers.Add(_inputCurves[grp.SourceIndices[m]]);

                            double devSampleTol = Math.Max(1e-6, 0.1 * docAbsTol);
                            double crvDev;
                            if (CurvePreviewOverlayHelper.TryFindGroupMaxDeviation(
                                    origMembers, solved, devSampleTol,
                                    out double grpDev, out Point3d origPt, out Point3d prevPt))
                            {
                                crvDev = grpDev;
                                if (!_activeMaxDevCallout.IsValid || crvDev >= _activeMaxDevCallout.Deviation)
                                {
                                    _activeMaxDevCallout = new MaxDevCalloutInfo
                                    {
                                        IsValid = true,
                                        Deviation = crvDev,
                                        OriginalPoint = origPt,
                                        PreviewPoint = prevPt,
                                        CurveIndex = processed
                                    };
                                }
                            }
                            else
                            {
                                crvDev = origMembers.Count == 1
                                    ? CurveMatchMath.GetMaximumDeviation(origMembers[0], solved)
                                    : 0.0;
                            }

                            MaxDeviation = Math.Max(MaxDeviation, crvDev);
                            ResultCurves.Add(solved);
                            CurveWasModified.Add(true);
                            ResultGroupSourceIndices.Add(new List<int>(grp.SourceIndices));
                            modified++;
                        }
                        else
                        {
                            Curve fallbackOrig = singleOrig != null
                                ? singleOrig.DuplicateCurve()
                                : grp.Segments[0].DuplicateCurve();
                            ResultCurves.Add(fallbackOrig);
                            CurveWasModified.Add(false);
                            ResultGroupSourceIndices.Add(new List<int>(grp.SourceIndices));
                        }

                        processed++;
                        _progressBar.Value = Math.Min(_progressBar.MaxValue, processed * ProgressStepsPerChain);
                        if (sw.ElapsedMilliseconds - lastUiPumpMs >= 45)
                        {
                            lastUiPumpMs = sw.ElapsedMilliseconds;
                            RhinoApp.Wait();
                        }
                    }

                    // INVARIANT: Re-check abort/close/typing flags after the final chain's RhinoApp.Wait() pump
                    // and run post-solve metrics inside CurveProgressScope so late cancellations never commit stale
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

                    JointStats outJoints = null;
                    CurveStats outStats = null;
                    int infPost = 0;
                    double? radPost = null;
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
                                outJoints = JointStats.Analyze(ResultCurves);
                                outStats = CurveStats.Analyze(ResultCurves);
                                EvaluateCurveSetMetrics(ResultCurves, out infPost, out radPost);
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
                        bool hasChanges = modified > 0;

                        sw.Stop();
                        double solveTimeSec = sw.Elapsed.TotalSeconds;

                        var winningCallout = MaxDeviation > RhinoMath.ZeroTolerance ? _activeMaxDevCallout : MaxDevCalloutInfo.None;

                        var newEntry = new PreviewCacheEntry
                        {
                            Curves = CloneCurveList(ResultCurves),
                            CurveWasModified = new List<bool>(CurveWasModified),
                            GroupSourceIndices = CloneGroupIndices(ResultGroupSourceIndices),
                            AnyMultiJoined = anyMultiJoined,
                            MaxDev = MaxDeviation,
                            MaxDevCallout = winningCallout,
                            ProcessedCount = processed,
                            ModifiedCount = modified,
                            SolveTimeSeconds = solveTimeSec,
                            OutJoints = outJoints,
                            OutStats = outStats,
                            InfPost = infPost,
                            MinRadPost = radPost,
                            HasChanges = hasChanges,
                            HadDebugOutput = debug
                        };
                        StoreInPreviewCache(cacheKey, newEntry);

                        _lastProcessedCount = processed;
                        _lastModifiedCount = modified;
                        _lastAnyMultiJoined = anyMultiJoined;
                        _lastInJoints = _baselineInJoints;
                        _lastOutJoints = outJoints;
                        _lastInStats = _baselineInStats;
                        _lastOutStats = outStats;
                        ApplyMetricLabels(_baselineInfPre, infPost, _baselineMinRadPre, radPost);

                        HasChanges = hasChanges;
                        _btnOk.Enabled = HasChanges;

                        ClearPreviewPending(processed, modified, MaxDeviation, anyMultiJoined, solveTimeSec);
                        UpdateFixedJointTable(_lastInJoints, _lastOutJoints);
                        ApplyConduitCallout(winningCallout, MaxDeviation);
                    }
                    else
                    {
                        HasChanges = false;
                        _btnOk.Enabled = false;
                        DisposePreviousResults();
                    }
                }
            }
            finally
            {
                for (int i = 0; i < chainGroups.Count; i++)
                    chainGroups[i]?.Dispose();
            }

            if (_isClosingOrClosed)
                return false;

            if (!abortedForRestartOrTyping)
            {
                if (success)
                    _statusSlot.Content = _lblProcessedCount;
                _conduit.PreviewCurves = ResultCurves;
                RhinoDoc.ActiveDoc?.Views.Redraw();
            }
            return success;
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

            string[] contNames = { "G1Only", "G2wG1Fallback", "G2Only", "G3wFallback", "G3Only" };
            string[] lineModeNames = { "Lock", "KeepAsLine", "ConvertToNURBS" };
            string[] arcModeNames = { "Lock", "KeepAsArc", "ConvertToNURBS" };
            string[] nurbsModeNames = { "Lock", "ExtendTrim", "Deform" };
            string[] openEndNames = { "None", "Position", "Tangency", "Curvature", "G3" };
            string[] incrNames = { "Deg", "SpanCount", "None" };

            int incrIdx = (_chkIncrAsNeeded.Checked ?? false) ? (_rbDeg.Checked ? 0 : 1) : 2;
            string sRadPre = _lastMinRadPre.HasValue ? FormatUtils.FormatForReport(_lastMinRadPre.Value, prec) : "(None)";
            string sRadPost = _lastMinRadPost.HasValue ? FormatUtils.FormatForReport(_lastMinRadPost.Value, prec) : "(None)";

            var sb = new StringBuilder();
            sb.AppendLine("=== CADacombs ccSmoothPolycrvJoints Report (v0.2.12-alpha) ===");
            sb.AppendLine($"Doc      : AbsTol={docAbsTol:G} | AngleTol={docAngTol:G} deg | Units={units} | InputCurves={_inputCurves.Count}");
            sb.AppendLine($"Main     : Mode={(_rblState.SelectedKey == "On" ? "Apply" : "Original")} | Continuity={SafeName(contNames, _ddContinuity.SelectedIndex)} | OpenEnds={SafeName(openEndNames, _ddOpenEnds.SelectedIndex)} | MinKink={_txtMinKink.Text} deg");
            sb.AppendLine($"Segments : Lines={SafeName(lineModeNames, _ddLineMode.SelectedIndex)} | Arcs={SafeName(arcModeNames, _ddArcMode.SelectedIndex)} | NURBS={SafeName(nurbsModeNames, _ddNurbsMode.SelectedIndex)}");
            sb.AppendLine($"MaxDistDv: {OnOff(_chkLimitDev)} (DevTol={_txtDevTol.Text}) | JoinCurves={OnOff(_chkJoinCurves)} (MaxGap={_txtMaxGap.Text}) | DeleteInput={OnOff(_chkDeleteInput)} (DupAttr={OnOff(_chkDuplicateAttributes)})");
            sb.AppendLine($"More     : Incr={incrNames[incrIdx]} | RejectInflections={OnOff(_chkPreventInflections)} | PreserveKnotCont={OnOff(_chkPreserveInternalCont)} (thru {(_rbIntG3.Checked ? "G3" : "G2")})");
            sb.AppendLine($"           SkipAtCont={OnOff(_chkSkipAtCont)} (Pos={_txtPosTol.Text}, Ang={_txtAngleTol.Text} deg, Curv={_txtCurvTol.Text}%)");
            string[] pinModeNames = { "All", "UnmetFallback", "Off" };
            sb.AppendLine($"Preview  : Thk={GetPreviewThickness()} | ContinuityDots=Joint:{SafeName(pinModeNames, _ddJointPins.SelectedIndex)},InternalKnots:{OnOff(_chkInternalKnotDots)} | MaxDevCallout={OnOff(_chkShowMaxDevCallout)} | CtrlPolygons={OnOff(_chkShowControlPolygons)}");
            sb.AppendLine($"Utility  : Clipboard={OnOff(_chkReportToClipboard)} | DebugLog={OnOff(_chkDebug)}");
            string maxLocNote = _activeMaxDevCallout.IsValid
                ? $" | MaxDevAt=Crv#{_activeMaxDevCallout.CurveIndex + 1} ({_activeMaxDevCallout.PreviewPoint.X:F3},{_activeMaxDevCallout.PreviewPoint.Y:F3},{_activeMaxDevCallout.PreviewPoint.Z:F3})"
                : string.Empty;
            sb.AppendLine($"Results  : PreviewPending={_previewPending} | Modified={_lastModifiedCount}/{_lastProcessedCount} | HasChanges={HasChanges} | MaxDev={FormatUtils.FormatForReport(MaxDeviation, prec)} ({MaxDeviation:E3}){maxLocNote}");
            sb.AppendLine($"  Metrics: Inflections {_lastInfPre}->{_lastInfPost} | MinRadius {sRadPre}->{sRadPost}");

            if (_lastInJoints != null && _lastOutJoints != null)
            {
                sb.AppendLine($"  Joints : {JointStats.FormatDeltaSummary(_lastInJoints, _lastOutJoints)}");
                string knotSummary = JointStats.FormatInternalKnotDeltaSummary(_lastInJoints, _lastOutJoints);
                if (!string.IsNullOrEmpty(knotSummary))
                    sb.AppendLine($"  Knots  : {knotSummary}");
            }

            if (_lastInStats != null && _lastOutStats != null)
            {
                var segParts = new List<string>();
                AppendDelta(segParts, "Total", _lastInStats.PcSgTotal, _lastOutStats.PcSgTotal);
                AppendDelta(segParts, "Lines", _lastInStats.PcSgLines, _lastOutStats.PcSgLines);
                AppendDelta(segParts, "Polylines", _lastInStats.PcSgPolylines, _lastOutStats.PcSgPolylines);
                AppendDelta(segParts, "Arcs", _lastInStats.PcSgArcs, _lastOutStats.PcSgArcs);
                AppendDelta(segParts, "NURBS", _lastInStats.PcSgNurbs + _lastInStats.PcSgBeziers, _lastOutStats.PcSgNurbs + _lastOutStats.PcSgBeziers);
                AppendDelta(segParts, "Beziers", _lastInStats.PcSgBeziers, _lastOutStats.PcSgBeziers);
                if (segParts.Count > 0)
                    sb.AppendLine($"  Segs   : {string.Join(", ", segParts)}");
            }

            sb.Append("==============================================================");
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

        private void SaveUIToOptions()
        {
            SmoothCrvJointsOptions.ContinuityMode = _ddContinuity.SelectedIndex;
            SmoothCrvJointsOptions.PreserveOpenEnds = _ddOpenEnds.SelectedIndex;
            if (double.TryParse(_txtMinKink.Text, out double mk) && mk > 0.0)
                SmoothCrvJointsOptions.MinKinkAngle = mk;

            SmoothCrvJointsOptions.LineMode = _ddLineMode.SelectedIndex;
            SmoothCrvJointsOptions.ArcMode = _ddArcMode.SelectedIndex;
            SmoothCrvJointsOptions.NurbsMode = _ddNurbsMode.SelectedIndex;

            SmoothCrvJointsOptions.LimitCrvDev = _chkLimitDev.Checked ?? false;
            if (_txtDevTol.Text != _initDevTolText && double.TryParse(_txtDevTol.Text, out double devVal) && devVal > 0.0)
                SmoothCrvJointsOptions.DevTol = devVal;

            SmoothCrvJointsOptions.JoinSeparateCurves = _chkJoinCurves.Checked ?? true;
            if (_txtMaxGap.Text != _initMaxGapText && double.TryParse(_txtMaxGap.Text, out double gapVal) && gapVal > 0.0)
                SmoothCrvJointsOptions.MaxJoinGap = gapVal;

            SmoothCrvJointsOptions.IncrAsNeeded = (_chkIncrAsNeeded.Checked ?? false) ? (_rbDeg.Checked ? 0 : 1) : 2;
            SmoothCrvJointsOptions.PreventExtraInflections = _chkPreventInflections.Checked ?? true;
            SmoothCrvJointsOptions.PreserveInternalContinuity = _chkPreserveInternalCont.Checked ?? true;
            SmoothCrvJointsOptions.MaxInternalContinuity = _rbIntG3.Checked ? 3 : 2;

            SmoothCrvJointsOptions.SkipIfAlreadyAtContinuity = _chkSkipAtCont.Checked ?? true;
            if (_txtPosTol.Text != _initPosTolText && double.TryParse(_txtPosTol.Text, out double posVal) && posVal > 0.0)
                SmoothCrvJointsOptions.PosTol = posVal;
            if (_txtAngleTol.Text != _initAngleTolText && double.TryParse(_txtAngleTol.Text, out double angVal) && angVal > 0.0)
                SmoothCrvJointsOptions.SkipAngleTolDeg = angVal;
            if (_txtCurvTol.Text != _initCurvTolText && double.TryParse(_txtCurvTol.Text, out double crvVal) && crvVal > 0.0)
                SmoothCrvJointsOptions.SkipCurvTolPct = crvVal;

            SmoothCrvJointsOptions.PreviewThickness = GetPreviewThickness();
            SmoothCrvJointsOptions.JointPinMode = Math.Max(0, Math.Min(2, _ddJointPins.SelectedIndex));
            SmoothCrvJointsOptions.ShowInternalKnotDots = _chkInternalKnotDots.Checked ?? true;
            SmoothCrvJointsOptions.ShowMaxDevCallout = _chkShowMaxDevCallout.Checked ?? true;
            SmoothCrvJointsOptions.ShowControlPolygons = _chkShowControlPolygons.Checked ?? true;

            SmoothCrvJointsOptions.ReportToClipboard = _chkReportToClipboard.Checked ?? true;
            SmoothCrvJointsOptions.DeleteInput = _chkDeleteInput.Checked ?? true;
            SmoothCrvJointsOptions.DuplicateAttributes = _chkDuplicateAttributes.Checked ?? true;
            SmoothCrvJointsOptions.Debug = _chkDebug.Checked ?? false;

            if (this.Height >= this.MinimumSize.Height)
                SmoothCrvJointsOptions.WindowHeight = this.Height;

            SmoothCrvJointsOptions.Save(_settings);
        }

        private void OnOkClicked(object sender, EventArgs e)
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

            _conduit.Enabled = false;
            _conduit.PreviewCurves = null;
            ApplyConduitCallout(MaxDevCalloutInfo.None, 0.0);

            // INVARIANT: Dispose native preview curves on cancel-close so dialog cleanup is self-contained.
            if (Result != true)
            {
                DisposePreviousResults();
            }

            DisposePreviewCache();

            RhinoDoc.ActiveDoc?.Views.Redraw();

            // Call base.OnClosed first so CADacombsDialogBase records WindowLocation before saving.
            base.OnClosed(e);
            SaveUIToOptions();
        }
    }
}
