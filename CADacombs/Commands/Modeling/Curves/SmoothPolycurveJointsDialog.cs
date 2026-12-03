using System;
using System.Collections.Generic;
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

        private readonly Rhino.PersistentSettings _settings;
        private readonly List<PolyCurve> _inputCurves;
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

        private Expander _expDiagnostics;
        private Control _diagContent;
        private Button _btnReport;
        private CheckBox _chkReportToClipboard;
        private CheckBox _chkDebug;

        // Bottom pinned non-scrollable section
        private Control _bottomSection;
        private RadioButtonList _rblState;

        private Label _lblProcessedCount;
        private Label _lblMaxDev;
        private Label _lblInflections;
        private Label _lblMinRadius;
        private ProgressBar _progressBar;

        // Fixed 6-row joint continuity table cells (Gap, G0, G1, G2, G3+, G∞)
        private Label[] _jointRowNameLabels;
        private Label[] _jointRowInitLabels;
        private Label[] _jointRowFinalLabels;
        private Label[] _jointRowDeltaLabels;

        private Button _btnPreview;
        private TextBox _txtPreviewThk;
        private TextBox _txtPreviewTimeout;

        private CheckBox _chkDeleteInput;
        private Button _btnOk;
        private Button _btnCancel;

        private string _initDevTolText;
        private string _initPosTolText;
        private string _initAngleTolText;
        private string _initCurvTolText;

        private bool _previewPending = false;
        private bool _isUpdatingTextProgrammatically = false;
        private bool _hasAppliedMeasuredSize = false;
        private UITimer _typingTimer;

        private JointStats _lastInJoints;
        private JointStats _lastOutJoints;
        private CurveStats _lastInStats;
        private CurveStats _lastOutStats;
        private int _lastProcessedCount = 0;
        private int _lastModifiedCount = 0;
        private int _lastInfPre = 0;
        private int _lastInfPost = 0;
        private double? _lastMinRadPre = null;
        private double? _lastMinRadPost = null;

        public List<Curve> ResultCurves { get; private set; }
        public List<bool> CurveWasModified { get; private set; }
        public double MaxDeviation { get; private set; }
        public bool HasChanges { get; private set; }

        public SmoothCrvJointsDialog(
            Rhino.PersistentSettings settings,
            List<PolyCurve> inputCurves,
            SmoothCrvJointsConduit conduit)
        {
            _settings = settings;
            _inputCurves = inputCurves;
            _conduit = conduit;

            if (SmoothCrvJointsOptions.DevTol <= 0.0)
                SmoothCrvJointsOptions.DevTol = SmoothCrvJointsOptions.GetDefaultDevTol();
            if (SmoothCrvJointsOptions.PosTol <= 0.0)
                SmoothCrvJointsOptions.PosTol = SmoothCrvJointsOptions.GetDefaultPosTol();
            if (SmoothCrvJointsOptions.SkipAngleTolDeg <= 0.0)
                SmoothCrvJointsOptions.SkipAngleTolDeg = SmoothCrvJointsOptions.GetDefaultAngleTolDeg();
            if (SmoothCrvJointsOptions.SkipCurvTolPct <= 0.0)
                SmoothCrvJointsOptions.SkipCurvTolPct = SmoothCrvJointsOptions.GetDefaultCurvMagTolPct();
            if (SmoothCrvJointsOptions.MinKinkAngle <= 0.0)
                SmoothCrvJointsOptions.MinKinkAngle = 5.0;

            _typingTimer = new UITimer { Interval = 1.0 };
            _typingTimer.Elapsed += OnTypingTimerElapsed;

            Title = "CADacombs Smooth Joints";
            AutoSize = false;
            Resizable = true;
            Padding = new Padding(6);

            CreateControls();
            SetupLayout();

            this.MinimumSize = new Size(FallbackMinWidth, FallbackMinHeight);
            this.Size = new Size(FallbackMinWidth + 15, DefaultDialogHeight);

            this.Shown += (s, e) =>
            {
                if (!_hasAppliedMeasuredSize)
                {
                    _hasAppliedMeasuredSize = true;
                    ApplyMeasuredMinimumAndInitialSize();
                }
                UpdatePreview(true);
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
            bool wasExp3 = _expDiagnostics.Expanded;

            _expContinuityTolerances.Expanded = true;
            _expNurbs.Expanded = true;
            _expDiagnostics.Expanded = true;

            // Measure the actual expanded Scrollable content (includes WPF Expander chrome/indent + scrollContent padding)
            SizeF expandedScrollPref = _scrollArea.Content.GetPreferredSize(inf);
            SizeF contBodyPref = _contTolContent.GetPreferredSize(inf);
            SizeF nurbsBodyPref = _nurbsContent.GetPreferredSize(inf);
            SizeF diagBodyPref = _diagContent.GetPreferredSize(inf);

            SizeF exp1HdrPref = _expContinuityTolerances.Header.GetPreferredSize(inf);
            SizeF exp2HdrPref = _expNurbs.Header.GetPreferredSize(inf);
            SizeF exp3HdrPref = _expDiagnostics.Header.GetPreferredSize(inf);

            _expContinuityTolerances.Expanded = wasExp1;
            _expNurbs.Expanded = wasExp2;
            _expDiagnostics.Expanded = wasExp3;

            int chromeW = Math.Max(14, this.Width - this.ClientSize.Width);
            int chromeH = Math.Max(32, this.Height - this.ClientSize.Height);

            // Add vertical scrollbar width (17 DIPs on Windows + 3 DIP margin) to the measured expanded scroll content.
            const float verticalScrollbarWidth = 20f;
            float maxExpBodyW = Math.Max(contBodyPref.Width, Math.Max(nurbsBodyPref.Width, diagBodyPref.Width));
            float maxExpHdrW = Math.Max(exp1HdrPref.Width, Math.Max(exp2HdrPref.Width, exp3HdrPref.Width));
            float reqScrollContentW = Math.Max(
                moreHdrPref.Width,
                Math.Max(
                    expandedScrollPref.Width + verticalScrollbarWidth,
                    Math.Max(maxExpBodyW + 52f, maxExpHdrW + 48f)));

            float reqClientW = Math.Max(Math.Max(topPref.Width, bottomPref.Width), reqScrollContentW) + 12f;
            int measuredMinW = Math.Max(FallbackMinWidth, (int)Math.Ceiling(reqClientW) + chromeW);

            // Reserve enough height in _scrollArea so all 3 collapsed expander headers fit with no scrollbar,
            // and expanding any section at minimum dialog height shows content rows plus a draggable scrollbar thumb.
            float h1 = Math.Max(22f, exp1HdrPref.Height + 6f);
            float h2 = Math.Max(22f, exp2HdrPref.Height + 6f);
            float h3 = Math.Max(22f, exp3HdrPref.Height + 6f);
            int minScrollH = Math.Max(104, (int)Math.Ceiling(h1 + h2 + h3 + 34f));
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
            _ddContinuity.SelectedIndex = Math.Max(0, Math.Min(2, SmoothCrvJointsOptions.ContinuityMode));

            _ddOpenEnds = new DropDown();
            _ddOpenEnds.Items.Add("None");
            _ddOpenEnds.Items.Add("Position");
            _ddOpenEnds.Items.Add("Tangency");
            _ddOpenEnds.Items.Add("Curvature");
            _ddOpenEnds.SelectedIndex = Math.Max(0, Math.Min(3, SmoothCrvJointsOptions.PreserveOpenEnds));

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

            _initDevTolText = FormatUtils.FormatTolerance(SmoothCrvJointsOptions.DevTol, prec);
            _initPosTolText = FormatUtils.FormatTolerance(SmoothCrvJointsOptions.PosTol, prec);
            _initAngleTolText = FormatUtils.FormatTolerance(SmoothCrvJointsOptions.SkipAngleTolDeg, prec);
            _initCurvTolText = FormatUtils.FormatTolerance(SmoothCrvJointsOptions.SkipCurvTolPct, prec);

            _chkLimitDev = new CheckBox { Text = "Max dev:", Checked = SmoothCrvJointsOptions.LimitCrvDev };
            _txtDevTol = new TextBox { Text = _initDevTolText };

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

            // --- GROUP 3: DIAGNOSTICS ---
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

            // --- BOTTOM PINNED CONTROLS ---
            _rblState = new RadioButtonList { Orientation = Orientation.Horizontal, Spacing = new Size(8, 0) };
            _rblState.Items.Add(new ListItem { Text = "Apply smoothing", Key = "On" });
            _rblState.Items.Add(new ListItem { Text = "Original", Key = "Off" });
            _rblState.SelectedKey = "On";

            _lblProcessedCount = new Label { Text = "Modified 0/0 curve(s)." };
            _lblMaxDev = new Label { Text = "Max dev: 0.0", TextColor = Colors.DimGray };
            _lblInflections = new Label { Text = "Inflections: 0->0", TextColor = Colors.DimGray };
            _lblMinRadius = new Label { Text = "Min radius: (None)->(None)", TextColor = Colors.DimGray };

            _progressBar = new ProgressBar { MinValue = 0, MaxValue = Math.Max(1, _inputCurves.Count), Value = 0, Visible = false, Height = 8 };

            _btnPreview = new Button { Text = "Preview", Width = 54, Enabled = false };
            _btnPreview.Click += (s, e) => UpdatePreview(false);

            _txtPreviewThk = new TextBox
            {
                Text = SmoothCrvJointsOptions.PreviewThickness.ToString(),
                Width = 28,
                ToolTip = "Preview curve thickness (1-100)."
            };
            _txtPreviewTimeout = new TextBox
            {
                Text = SmoothCrvJointsOptions.AutoPreviewTimeout.ToString(),
                Width = 28,
                ToolTip = "Auto-preview timeout in seconds (1-60)."
            };

            _chkDeleteInput = new CheckBox { Text = "Delete input", Checked = SmoothCrvJointsOptions.DeleteInput };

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

            _chkSkipAtCont.CheckedChanged += OnOptionChanged;
            _chkIncrAsNeeded.CheckedChanged += OnOptionChanged;
            _rbDeg.CheckedChanged += OnOptionChanged;
            _rbSpan.CheckedChanged += OnOptionChanged;
            _chkPreventInflections.CheckedChanged += OnOptionChanged;
            _chkPreserveInternalCont.CheckedChanged += OnOptionChanged;
            _rbIntG2.CheckedChanged += OnOptionChanged;
            _rbIntG3.CheckedChanged += OnOptionChanged;
            _chkDebug.CheckedChanged += OnOptionChanged;

            _rblState.SelectedIndexChanged += OnOptionChanged;

            _txtMinKink.TextChanged += OnToleranceTextChanged;
            _txtDevTol.TextChanged += OnToleranceTextChanged;
            _txtPosTol.TextChanged += OnToleranceTextChanged;
            _txtAngleTol.TextChanged += OnToleranceTextChanged;
            _txtCurvTol.TextChanged += OnToleranceTextChanged;

            _txtPreviewThk.TextChanged += OnPreviewThkChanged;
            _txtPreviewTimeout.TextChanged += OnPreviewTimeoutChanged;

            DefaultButton = _btnOk;
            AbortButton = _btnCancel;

            UpdateControlStates();
        }

        private void SetupLayout()
        {
            // 1. TOP (FIXED, NON-SCROLLABLE) SECTION
            var topGrid = new TableLayout { Spacing = new Size(5, 3) };
            topGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Continuity:", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_ddContinuity, true)));
            topGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Open ends:", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_ddOpenEnds, true)));
            topGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Min kink (°):", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_txtMinKink, true)));
            topGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Lines:", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_ddLineMode, true)));
            topGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Arcs:", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_ddArcMode, true)));
            topGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "NURBS:", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_ddNurbsMode, true)));
            topGrid.Rows.Add(new TableRow(new TableCell(_chkLimitDev, false), new TableCell(_txtDevTol, true)));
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
            skipGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Position:", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_txtPosTol, false), null));
            skipGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Angle (°):", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_txtAngleTol, false), null));
            skipGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Curvature (%):", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_txtCurvTol, false), null));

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

            // 3c. Diagnostics
            var reportRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 6,
                VerticalContentAlignment = VerticalAlignment.Center,
                Items = { _btnReport, _chkReportToClipboard }
            };

            var diagStack = new StackLayout
            {
                Padding = new Padding(0, 3, 2, 4),
                Spacing = 4,
                Items =
                {
                    reportRow,
                    _chkDebug
                }
            };
            _diagContent = diagStack;

            _expDiagnostics = new Expander
            {
                Header = CreateSectionHeader("Diagnostics", bold: false),
                Expanded = false,
                Content = diagStack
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
                    _expDiagnostics
                }
            };

            _scrollArea = new Scrollable
            {
                Border = BorderType.None,
                ExpandContentWidth = true,
                ExpandContentHeight = false,
                MinimumSize = new Size(0, 104),
                Content = scrollContent
            };

            // 4. BOTTOM (FIXED, NON-SCROLLABLE) SECTION
            var jointTable = BuildFixedJointTable();

            var previewBar = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 4,
                VerticalContentAlignment = VerticalAlignment.Center,
                Items =
                {
                    _btnPreview,
                    new Label { Text = "Thk:", VerticalAlignment = VerticalAlignment.Center },
                    _txtPreviewThk,
                    new Label { Text = "T/O:", VerticalAlignment = VerticalAlignment.Center },
                    _txtPreviewTimeout
                }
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
                    _lblProcessedCount,
                    _lblMaxDev,
                    _lblInflections,
                    _lblMinRadius,
                    _progressBar,
                    jointTable,
                    new Panel { Height = 1, BackgroundColor = Colors.LightGrey },
                    previewBar,
                    new Panel { Height = 2 },
                    _chkDeleteInput,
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

        private int GetPreviewTimeoutSec()
        {
            if (int.TryParse(_txtPreviewTimeout.Text, out int v) && v >= 1 && v <= 60)
                return v;
            return SmoothCrvJointsOptions.AutoPreviewTimeout;
        }

        private void OnPreviewThkChanged(object sender, EventArgs e)
        {
            if (_isUpdatingTextProgrammatically) return;
            if (int.TryParse(_txtPreviewThk.Text, out int val) && val >= 1 && val <= 100)
            {
                _txtPreviewThk.BackgroundColor = Colors.White;
                SmoothCrvJointsOptions.PreviewThickness = val;
                _conduit.PreviewThickness = val;
                RhinoDoc.ActiveDoc?.Views.Redraw();
            }
            else
            {
                _txtPreviewThk.BackgroundColor = Colors.LightPink;
            }
        }

        private void OnPreviewTimeoutChanged(object sender, EventArgs e)
        {
            if (_isUpdatingTextProgrammatically) return;
            if (int.TryParse(_txtPreviewTimeout.Text, out int val) && val >= 1 && val <= 60)
            {
                _txtPreviewTimeout.BackgroundColor = Colors.White;
                SmoothCrvJointsOptions.AutoPreviewTimeout = val;
            }
            else
            {
                _txtPreviewTimeout.BackgroundColor = Colors.LightPink;
            }
        }

        private void OnOptionChanged(object sender, EventArgs e)
        {
            UpdateControlStates();
            UpdatePreview(true);
        }

        private void OnToleranceTextChanged(object sender, EventArgs e)
        {
            if (_isUpdatingTextProgrammatically) return;

            _previewPending = true;
            _btnOk.Enabled = false;

            _lblProcessedCount.Text = "Waiting for input...";
            _lblMaxDev.Text = "Max dev: ...";
            _lblInflections.Text = "Inflections: ...";
            _lblMinRadius.Text = "Min radius: ...";
            DimJointTablePending();

            _btnPreview.Enabled = false;
            _btnPreview.TextColor = SystemColors.ControlText;
            _btnPreview.Font = new Font(SystemFont.Default, _btnPreview.Font.Size);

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
                        initText = FormatUtils.FormatTolerance(defaultVal, prec);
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
                double posOpt = SmoothCrvJointsOptions.PosTol;
                double angOpt = SmoothCrvJointsOptions.SkipAngleTolDeg;
                double crvOpt = SmoothCrvJointsOptions.SkipCurvTolPct;

                allValid &= ProcessSimpleBox(_txtMinKink, 5.0);
                allValid &= ProcessExactBox(_txtDevTol, ref _initDevTolText, ref devOpt, SmoothCrvJointsOptions.GetDefaultDevTol());
                allValid &= ProcessExactBox(_txtPosTol, ref _initPosTolText, ref posOpt, SmoothCrvJointsOptions.GetDefaultPosTol());
                allValid &= ProcessExactBox(_txtAngleTol, ref _initAngleTolText, ref angOpt, SmoothCrvJointsOptions.GetDefaultAngleTolDeg());
                allValid &= ProcessExactBox(_txtCurvTol, ref _initCurvTolText, ref crvOpt, SmoothCrvJointsOptions.GetDefaultCurvMagTolPct());

                SmoothCrvJointsOptions.DevTol = devOpt;
                SmoothCrvJointsOptions.PosTol = posOpt;
                SmoothCrvJointsOptions.SkipAngleTolDeg = angOpt;
                SmoothCrvJointsOptions.SkipCurvTolPct = crvOpt;

                _isUpdatingTextProgrammatically = false;
                if (allValid) UpdatePreview(true);
                else SetPreviewRequired("Invalid tolerance entered.");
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
        }

        private bool ValidateTolerances()
        {
            if (!double.TryParse(_txtMinKink.Text, out double mk) || mk <= 0.0) return false;
            if (!double.TryParse(_txtDevTol.Text, out double d) || d <= 0.0) return false;
            if (!double.TryParse(_txtPosTol.Text, out double p) || p <= 0.0) return false;
            if (!double.TryParse(_txtAngleTol.Text, out double a) || a <= 0.0) return false;
            if (!double.TryParse(_txtCurvTol.Text, out double c) || c <= 0.0) return false;
            return true;
        }

        private void DisposePreviousResults()
        {
            _conduit.PreviewCurves = null;
            if (ResultCurves != null)
            {
                foreach (var c in ResultCurves) c?.Dispose();
                ResultCurves.Clear();
            }
            CurveWasModified?.Clear();
        }

        private void SetPreviewRequired(string message)
        {
            _previewPending = true;
            _btnOk.Enabled = false;

            _btnPreview.Enabled = true;
            _btnPreview.TextColor = Colors.Red;
            _btnPreview.Font = new Font(SystemFont.Bold, _btnPreview.Font.Size);

            _lblProcessedCount.Text = message;
            _lblMaxDev.Text = "Max dev: --";
            _lblInflections.Text = "Inflections: --";
            _lblMinRadius.Text = "Min radius: --";
            DimJointTablePending();
        }

        private void ClearPreviewPending(int processedCount, int modifiedCount, double maxDev)
        {
            _previewPending = false;

            _btnPreview.Enabled = false;
            _btnPreview.TextColor = SystemColors.ControlText;
            _btnPreview.Font = new Font(SystemFont.Default, _btnPreview.Font.Size);

            int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;
            _lblProcessedCount.Text = $"Modified {modifiedCount}/{processedCount} curve(s).";
            _lblMaxDev.Text = $"Max dev: {FormatUtils.FormatDistance(maxDev, prec)}";
        }

        private bool UpdatePreview(bool autoRun)
        {
            _conduit.PreviewThickness = GetPreviewThickness();

            DisposePreviousResults();
            ResultCurves = new List<Curve>();
            CurveWasModified = new List<bool>();
            MaxDeviation = 0.0;
            _lastProcessedCount = 0;
            _lastModifiedCount = 0;

            bool showOriginal = _rblState.SelectedKey == "Off";

            if (showOriginal)
            {
                HasChanges = false;
                _btnOk.Enabled = false;

                foreach (var pc in _inputCurves)
                {
                    ResultCurves.Add(pc.DuplicateCurve());
                    CurveWasModified.Add(false);
                }

                _lastProcessedCount = _inputCurves.Count;
                _lastInJoints = JointStats.Analyze(_inputCurves);
                _lastOutJoints = JointStats.Analyze(ResultCurves);
                _lastInStats = CurveStats.Analyze(_inputCurves);
                _lastOutStats = CurveStats.Analyze(ResultCurves);
                ComputeGeometricMetrics(_inputCurves, ResultCurves);

                ClearPreviewPending(_inputCurves.Count, 0, 0.0);
                UpdateFixedJointTable(_lastInJoints, _lastOutJoints);

                _conduit.PreviewCurves = ResultCurves;
                RhinoDoc.ActiveDoc?.Views.Redraw();
                return true;
            }

            if (!ValidateTolerances())
            {
                SetPreviewRequired("Invalid tolerance entered.");
                return false;
            }

            _progressBar.Visible = true;
            _progressBar.Value = 0;

            bool success = true;
            var sw = System.Diagnostics.Stopwatch.StartNew();
            double timeoutMs = GetPreviewTimeoutSec() * 1000.0;

            int continuityMode = _ddContinuity.SelectedIndex;
            double minKink = double.Parse(_txtMinKink.Text);
            int lineMode = _ddLineMode.SelectedIndex;
            int arcMode = _ddArcMode.SelectedIndex;
            int nurbsMode = _ddNurbsMode.SelectedIndex;
            int openEnds = _ddOpenEnds.SelectedIndex;
            int incr = (_chkIncrAsNeeded.Checked ?? false) ? (_rbDeg.Checked ? 0 : 1) : 2;
            bool limitDev = _chkLimitDev.Checked ?? false;
            double devTol = GetEffectiveTolerance(_txtDevTol, _initDevTolText, SmoothCrvJointsOptions.DevTol);
            bool skipAtCont = _chkSkipAtCont.Checked ?? true;
            double posTol = GetEffectiveTolerance(_txtPosTol, _initPosTolText, SmoothCrvJointsOptions.PosTol);
            double skipAng = GetEffectiveTolerance(_txtAngleTol, _initAngleTolText, SmoothCrvJointsOptions.SkipAngleTolDeg);
            double skipCurv = GetEffectiveTolerance(_txtCurvTol, _initCurvTolText, SmoothCrvJointsOptions.SkipCurvTolPct);
            bool prevInf = _chkPreventInflections.Checked ?? true;
            bool presInt = _chkPreserveInternalCont.Checked ?? true;
            int maxInt = _rbIntG3.Checked ? 3 : 2;
            bool debug = _chkDebug.Checked ?? false;

            using (var escape = new EscapeTracker())
            {
                int processed = 0;
                int modified = 0;

                foreach (var originalPc in _inputCurves)
                {
                    if (escape.IsCanceled)
                    {
                        RhinoApp.WriteLine("Calculation cancelled by user.");
                        SetPreviewRequired("Calculation cancelled.");
                        success = false;
                        break;
                    }

                    if (autoRun && sw.ElapsedMilliseconds > timeoutMs)
                    {
                        SetPreviewRequired("Timed out. Click Preview.");
                        success = false;
                        break;
                    }

                    if (debug)
                    {
                        RhinoApp.WriteLine($"--- Previewing PolyCurve {processed + 1} ({originalPc.SegmentCount} Segments) ---");
                    }

                    Curve solved = PolyCurveSmoothingSolver.Solve(
                        originalPc,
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

                    if (solved != null && !ReferenceEquals(solved, originalPc))
                    {
                        double crvDev = CurveMatchMath.GetMaximumDeviation(originalPc, solved);
                        MaxDeviation = Math.Max(MaxDeviation, crvDev);
                        ResultCurves.Add(solved);
                        CurveWasModified.Add(true);
                        modified++;
                    }
                    else
                    {
                        ResultCurves.Add(originalPc.DuplicateCurve());
                        CurveWasModified.Add(false);
                    }

                    processed++;
                    _progressBar.Value++;
                    RhinoApp.Wait();
                }

                if (success)
                {
                    _lastProcessedCount = processed;
                    _lastModifiedCount = modified;
                    _lastInJoints = JointStats.Analyze(_inputCurves);
                    _lastOutJoints = JointStats.Analyze(ResultCurves);
                    _lastInStats = CurveStats.Analyze(_inputCurves);
                    _lastOutStats = CurveStats.Analyze(ResultCurves);
                    ComputeGeometricMetrics(_inputCurves, ResultCurves);

                    HasChanges = modified > 0;
                    _btnOk.Enabled = HasChanges;

                    ClearPreviewPending(processed, modified, MaxDeviation);
                    UpdateFixedJointTable(_lastInJoints, _lastOutJoints);
                }
                else
                {
                    HasChanges = false;
                    _btnOk.Enabled = false;
                    DisposePreviousResults();
                }
            }

            _progressBar.Visible = false;

            _conduit.PreviewCurves = ResultCurves;
            RhinoDoc.ActiveDoc?.Views.Redraw();
            return success;
        }

        private void ComputeGeometricMetrics(List<PolyCurve> inputs, List<Curve> outputs)
        {
            int infPre = 0, infPost = 0;
            double? radPre = null, radPost = null;

            foreach (var c in inputs)
            {
                if (c == null) continue;
                infPre += c.InflectionPoints()?.Length ?? 0;
                double? r = RadiusMinimaMath.GetMinimumRadius(c);
                if (r.HasValue) radPre = radPre.HasValue ? Math.Min(radPre.Value, r.Value) : r.Value;
            }
            foreach (var c in outputs)
            {
                if (c == null) continue;
                infPost += c.InflectionPoints()?.Length ?? 0;
                double? r = RadiusMinimaMath.GetMinimumRadius(c);
                if (r.HasValue) radPost = radPost.HasValue ? Math.Min(radPost.Value, r.Value) : r.Value;
            }

            _lastInfPre = infPre;
            _lastInfPost = infPost;
            _lastMinRadPre = radPre;
            _lastMinRadPost = radPost;

            int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;
            string sRadPre = radPre.HasValue ? FormatUtils.FormatDistance(radPre.Value, prec) : "(None)";
            string sRadPost = radPost.HasValue ? FormatUtils.FormatDistance(radPost.Value, prec) : "(None)";
            _lblInflections.Text = $"Inflections: {infPre}->{infPost}";
            _lblMinRadius.Text = $"Min radius: {sRadPre}->{sRadPost}";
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

            string[] contNames = { "G1Only", "G2wG1Fallback", "G2Only" };
            string[] lineModeNames = { "Lock", "KeepAsLine", "ConvertToNURBS" };
            string[] arcModeNames = { "Lock", "KeepAsArc", "ConvertToNURBS" };
            string[] nurbsModeNames = { "Lock", "ExtendTrim", "Deform" };
            string[] openEndNames = { "None", "Position", "Tangency", "Curvature" };
            string[] incrNames = { "Deg", "SpanCount", "None" };

            int incrIdx = (_chkIncrAsNeeded.Checked ?? false) ? (_rbDeg.Checked ? 0 : 1) : 2;
            string sRadPre = _lastMinRadPre.HasValue ? FormatUtils.FormatDistance(_lastMinRadPre.Value, prec) : "(None)";
            string sRadPost = _lastMinRadPost.HasValue ? FormatUtils.FormatDistance(_lastMinRadPost.Value, prec) : "(None)";

            var sb = new StringBuilder();
            sb.AppendLine("=== CADacombs ccSmoothPolycrvJoints Report (v0.2.12-alpha) ===");
            sb.AppendLine($"Doc      : AbsTol={docAbsTol:G} | AngleTol={docAngTol:G} deg | Units={units} | InputPolyCurves={_inputCurves.Count}");
            sb.AppendLine($"Main     : Mode={(_rblState.SelectedKey == "On" ? "Apply" : "Original")} | Continuity={SafeName(contNames, _ddContinuity.SelectedIndex)} | OpenEnds={SafeName(openEndNames, _ddOpenEnds.SelectedIndex)} | MinKink={_txtMinKink.Text} deg");
            sb.AppendLine($"Segments : Lines={SafeName(lineModeNames, _ddLineMode.SelectedIndex)} | Arcs={SafeName(arcModeNames, _ddArcMode.SelectedIndex)} | NURBS={SafeName(nurbsModeNames, _ddNurbsMode.SelectedIndex)}");
            sb.AppendLine($"MaxDev   : {OnOff(_chkLimitDev)} (DevTol={_txtDevTol.Text}) | DeleteInput={OnOff(_chkDeleteInput)} | Thk={GetPreviewThickness()} | T/O={GetPreviewTimeoutSec()}s");
            sb.AppendLine($"More     : Incr={incrNames[incrIdx]} | RejectInflections={OnOff(_chkPreventInflections)} | PreserveKnotCont={OnOff(_chkPreserveInternalCont)} (thru {(_rbIntG3.Checked ? "G3" : "G2")})");
            sb.AppendLine($"           SkipAtCont={OnOff(_chkSkipAtCont)} (Pos={_txtPosTol.Text}, Ang={_txtAngleTol.Text} deg, Curv={_txtCurvTol.Text}%) | Clipboard={OnOff(_chkReportToClipboard)} | DebugLog={OnOff(_chkDebug)}");
            sb.AppendLine($"Results  : PreviewPending={_previewPending} | Modified={_lastModifiedCount}/{_lastProcessedCount} | HasChanges={HasChanges} | MaxDev={FormatUtils.FormatDistance(MaxDeviation, prec)} ({MaxDeviation:E3})");
            sb.AppendLine($"  Metrics: Inflections {_lastInfPre}->{_lastInfPost} | MinRadius {sRadPre}->{sRadPost}");

            if (_lastInJoints != null && _lastOutJoints != null)
            {
                sb.AppendLine($"  Joints : {JointStats.FormatDeltaSummary(_lastInJoints, _lastOutJoints)}");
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
            SmoothCrvJointsOptions.AutoPreviewTimeout = GetPreviewTimeoutSec();

            SmoothCrvJointsOptions.ReportToClipboard = _chkReportToClipboard.Checked ?? true;
            SmoothCrvJointsOptions.DeleteInput = _chkDeleteInput.Checked ?? true;
            SmoothCrvJointsOptions.Debug = _chkDebug.Checked ?? false;

            if (this.Height >= this.MinimumSize.Height)
                SmoothCrvJointsOptions.WindowHeight = this.Height;

            SmoothCrvJointsOptions.Save(_settings);
        }

        private void OnOkClicked(object sender, EventArgs e)
        {
            if (!ValidateTolerances())
            {
                RhinoApp.WriteLine("Invalid tolerances entered. Please wait for validation or correct them.");
                return;
            }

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
            if (_typingTimer != null)
            {
                _typingTimer.Stop();
                _typingTimer.Dispose();
            }

            _conduit.Enabled = false;
            _conduit.PreviewCurves = null;

            if (Result != true)
            {
                DisposePreviousResults();
            }

            RhinoDoc.ActiveDoc?.Views.Redraw();

            // Call base.OnClosed first so CADacombsDialogBase records WindowLocation before saving.
            base.OnClosed(e);
            SaveUIToOptions();
        }
    }
}
