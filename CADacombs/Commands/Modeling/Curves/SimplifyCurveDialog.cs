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
    public class SimplifyCrvDialog : CADacombsDialogBase
    {
        private const int FallbackMinWidth = 250;
        private const int FallbackMinHeight = 560;
        private const int MinReportScrollHeight = 110;
        private const int DefaultReportScrollHeight = 170;

        // Session-only (static, non-persistent) diagnostics, preview colors/toggles, and window height state
        public static bool ReportToClipboard { get; set; } = true;
        public static bool PrintDebugLog { get; set; } = false;

        public static Color? LinePreviewColor { get; set; } = null;
        public static Color? PolylinePreviewColor { get; set; } = null;
        public static Color? ArcPreviewColor { get; set; } = null;
        public static Color? BezierPreviewColor { get; set; } = null;
        public static Color? NurbsPreviewColor { get; set; } = null;

        public static bool ShowLinePreview { get; set; } = true;
        public static bool ShowPolylinePreview { get; set; } = true;
        public static bool ShowArcPreview { get; set; } = true;
        public static bool ShowBezierPreview { get; set; } = true;
        public static bool ShowNurbsPreview { get; set; } = true;

        private static int _sessionWindowHeight = -1;

        private readonly List<Curve> _inputCurves;
        private readonly SimplifyCrvConduit _conduit;

        private Control _topSection;
        private TextBox _txtDistTol;
        private TextBox _txtMinSegLen;

        // 2-row (2x2) tab strip + fixed-height framed tab content host
        private Control _tabSection;
        private Control _tabButtonGrid;
        private ToggleButton[] _tabButtons;
        private Control[] _tabBodies;
        private Scrollable _tabContentFrame;
        private Panel _tabContentHost;
        private Font _tabActiveFont;
        private Font _tabInactiveFont;
        private int _selectedTabIndex = 0;
        private bool _isSwitchingTab = false;

        private Control _analyticContent;
        private Control _nurbsContent;
        private Control _jointsContent;
        private Control _diagContent;

        // Tab 1: Analytic
        private CheckBox _chkSpansToLines;
        private TextBox _txtLineDistTol;
        private CheckBox _chkSpansToArcs;
        private TextBox _txtArcBulgeTol;
        private CheckBox _chkPolylineOutput;

        // Tab 2: NURBS
        private CheckBox _chkSpansToBeziers;
        private CheckBox[] _chkDegrees;
        private CheckBox _chkMakeUniform;
        private DropDown _dropKnotSplit;

        // Tab 3: Joints (aligned with SmoothCrvJointsDialog)
        private CheckBox _chkSmoothJoints;
        private DropDown _dropSmoothMode;
        private DropDown _dropSmoothOpenEnds;
        private TextBox _txtMinKinkAngle;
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
        private Button _btnReport;
        private CheckBox _chkReportToClipboard;
        private CheckBox _chkDebug;

        // Report header (pinned above resizable report scroll area)
        private Control _reportHeaderSection;
        private RadioButtonList _rblConversionState;
        private Panel _statusSlot;
        private Control _statusRow;
        private Label _lblProcessedCount;
        private Label _lblMaxDev;
        private ProgressBar _progressBar;

        // Resizable report scroll area (stretches vertically when dialog is resized taller)
        private Scrollable _reportScrollArea;
        private TableLayout _reportTable;
        private readonly List<ReportRowWidgets> _reportRows = new List<ReportRowWidgets>();

        // Bottom pinned action bar
        private Control _actionSection;
        private Button _btnPreview;
        private TextBox _txtPreviewThk;
        private TextBox _txtPreviewTimeout;
        private Drawable _btnColorLines;
        private Drawable _btnColorPolylines;
        private Drawable _btnColorArcs;
        private Drawable _btnColorBeziers;
        private Drawable _btnColorNurbs;
        private Font _swatchFont;
        private Button _btnOk;
        private Button _btnCancel;

        private bool _previewPending = false;
        private bool _isUpdatingTextProgrammatically = false;
        private bool _hasAppliedMeasuredSize = false;
        private UITimer _typingTimer;

        private CurveStats _lastInStats;
        private CurveStats _lastOutStats;
        private JointStats _lastInJoints;
        private JointStats _lastOutJoints;
        private int _lastProcessedCount = 0;

        public List<Curve> ResultCurves { get; private set; }
        public double MaxDeviation { get; private set; }

        public bool AnyOptionChecked => _chkSpansToLines.Checked == true ||
                                        _chkSpansToArcs.Checked == true ||
                                        _chkSmoothJoints.Checked == true ||
                                        _chkSpansToBeziers.Checked == true ||
                                        _chkMakeUniform.Checked == true ||
                                        _dropKnotSplit.SelectedIndex > 0 ||
                                        _chkPolylineOutput.Checked == true;

        public bool HasChanges { get; private set; }

        private sealed class ReportRowWidgets
        {
            public Label Name;
            public Label Init;
            public Label Final;
            public Label Delta;
        }

        public SimplifyCrvDialog(List<Curve> inputCurves, SimplifyCrvConduit conduit)
        {
            _inputCurves = inputCurves;
            _conduit = conduit;

            if (SimplifyCrvOptions.DistanceTolerance < 0)
                SimplifyCrvOptions.DistanceTolerance = SimplifyCrvOptions.GetDefaultDistTol();
            if (SimplifyCrvOptions.MinKinkAngle < 0)
                SimplifyCrvOptions.MinKinkAngle = 5.0;
            if (SimplifyCrvOptions.LineDistanceTolerance < 0)
                SimplifyCrvOptions.LineDistanceTolerance = SimplifyCrvOptions.GetDefaultLineTol();
            if (SimplifyCrvOptions.ArcBulgeTolerance < 0)
                SimplifyCrvOptions.ArcBulgeTolerance = SimplifyCrvOptions.GetDefaultArcBulgeTol();
            if (SimplifyCrvOptions.MinSegmentLength < 0)
                SimplifyCrvOptions.MinSegmentLength = SimplifyCrvOptions.GetDefaultMinSegLength();

            _typingTimer = new UITimer { Interval = 1.0 };
            _typingTimer.Elapsed += OnTypingTimerElapsed;

            Title = "CADacombs Simplify Curve";
            AutoSize = false;
            Resizable = true;
            Padding = new Padding(6);

            CreateControls();
            SetupLayout();

            this.MinimumSize = new Size(FallbackMinWidth, FallbackMinHeight);
            this.Size = new Size(FallbackMinWidth + 15, 680);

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

            // Measure worst-case 2x2 tab row widths (2 tabs per row) so tabs never force excess dialog width
            float MeasureTabBtnW(string text)
            {
                var probe = new Label { Text = text, Font = _tabActiveFont };
                return probe.GetPreferredSize(inf).Width + 20f;
            }
            float row0TabW = MeasureTabBtnW("Analytic (3/3)") + MeasureTabBtnW("NURBS (3/3)") + 4f;
            float row1TabW = MeasureTabBtnW("Joints (G2/1)") + MeasureTabBtnW("Diagnostics") + 4f;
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

        private static Color GetDefaultArcPreviewColor()
        {
            try
            {
                return ToEtoColor(Rhino.ApplicationSettings.AppearanceSettings.FeedbackColor);
            }
            catch
            {
                return Colors.Magenta;
            }
        }

        private static Color GetContrastingTextColor(Color bg)
        {
            float luma = 0.299f * bg.R + 0.587f * bg.G + 0.114f * bg.B;
            return luma > 0.55f ? Colors.Black : Colors.White;
        }

        private void SyncConduitSettings()
        {
            if (_conduit == null) return;

            _conduit.HighlightLines = ShowLinePreview;
            _conduit.HighlightPolylines = ShowPolylinePreview;
            _conduit.HighlightArcs = ShowArcPreview;
            _conduit.HighlightBeziers = ShowBezierPreview;
            _conduit.HighlightNurbs = ShowNurbsPreview;

            _conduit.LineColor = ToDrawingColor(LinePreviewColor ?? Colors.LimeGreen);
            _conduit.PolylineColor = ToDrawingColor(PolylinePreviewColor ?? Colors.Purple);
            _conduit.ArcColor = ToDrawingColor(ArcPreviewColor ?? GetDefaultArcPreviewColor());
            _conduit.BezierColor = ToDrawingColor(BezierPreviewColor ?? Colors.Blue);
            _conduit.NurbsColor = ToDrawingColor(NurbsPreviewColor ?? Colors.White);

            _conduit.PreviewThickness = GetPreviewThickness();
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
            _tabActiveFont = new Font(SystemFont.Bold, 9);
            _tabInactiveFont = new Font(SystemFont.Default, 9);

            // --- TOP GLOBAL CONTROLS ---
            _txtDistTol = new TextBox { Text = SimplifyCrvOptions.DistanceTolerance.ToString("G") };
            _txtMinSegLen = new TextBox { Text = SimplifyCrvOptions.MinSegmentLength.ToString("G") };

            // --- 2x2 TAB BUTTONS ---
            _tabButtons = new ToggleButton[4];
            for (int i = 0; i < 4; i++)
            {
                int tabIdx = i;
                _tabButtons[i] = new ToggleButton
                {
                    Font = (i == 0) ? _tabActiveFont : _tabInactiveFont,
                    Checked = (i == 0)
                };
                _tabButtons[i].Click += (s, e) => SelectTab(tabIdx);
            }
            _tabButtons[3].Text = "Diagnostics";

            // --- TAB 1: ANALYTIC ---
            _chkSpansToLines = new CheckBox { Text = "Convert spans to lines", Checked = SimplifyCrvOptions.ConvertLines };
            _txtLineDistTol = new TextBox { Text = SimplifyCrvOptions.LineDistanceTolerance.ToString("G") };

            _chkSpansToArcs = new CheckBox { Text = "Convert spans to arcs", Checked = SimplifyCrvOptions.ConvertArcs };
            _txtArcBulgeTol = new TextBox { Text = SimplifyCrvOptions.ArcBulgeTolerance.ToString("G") };

            _chkPolylineOutput = new CheckBox { Text = "Merge contiguous lines to polylines", Checked = SimplifyCrvOptions.MergePolylines };

            // --- TAB 2: NURBS ---
            _chkSpansToBeziers = new CheckBox { Text = "Convert NURBS sections to Beziers", Checked = SimplifyCrvOptions.ConvertBeziers };

            _chkDegrees = new CheckBox[9];
            for (int i = 0; i < 9; i++)
            {
                _chkDegrees[i] = new CheckBox
                {
                    Text = (i + 1).ToString(),
                    Checked = SimplifyCrvOptions.TargetDegrees.Contains(i + 1)
                };
                _chkDegrees[i].CheckedChanged += OnOptionChanged;
            }

            _chkMakeUniform = new CheckBox { Text = "Convert remaining NURBS\nspans to uniform", Checked = SimplifyCrvOptions.MakeUniform };

            _dropKnotSplit = new DropDown();
            _dropKnotSplit.Items.Add("Do not split");
            _dropKnotSplit.Items.Add("Split at geometric kinks");
            _dropKnotSplit.Items.Add("Split at kinks and curvature breaks");
            _dropKnotSplit.SelectedIndex = Math.Max(0, Math.Min(2, SimplifyCrvOptions.KnotSplitMode));

            // --- TAB 3: JOINTS (aligned with SmoothCrvJointsDialog) ---
            _chkSmoothJoints = new CheckBox { Text = "Smooth joints:", Checked = SimplifyCrvOptions.SmoothJoints };

            _dropSmoothMode = new DropDown();
            _dropSmoothMode.Items.Add("G1 only");
            _dropSmoothMode.Items.Add("G2 w/ G1 fallback");
            _dropSmoothMode.Items.Add("G2 only");
            _dropSmoothMode.SelectedIndex = Math.Max(0, Math.Min(2, SimplifyCrvOptions.SmoothJointsMode));

            _dropSmoothOpenEnds = new DropDown();
            _dropSmoothOpenEnds.Items.Add("None");
            _dropSmoothOpenEnds.Items.Add("Position");
            _dropSmoothOpenEnds.Items.Add("Tangency");
            _dropSmoothOpenEnds.Items.Add("Curvature");
            _dropSmoothOpenEnds.SelectedIndex = Math.Max(0, Math.Min(3, SimplifyCrvOptions.SmoothPreserveOpenEnds));

            _txtMinKinkAngle = new TextBox { Text = SimplifyCrvOptions.MinKinkAngle.ToString("G") };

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

            // --- TAB 4: DIAGNOSTICS (static, non-persistent) ---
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
                UpdatePreview(true);
            };

            // --- REPORT HEADER & BOTTOM ACTION CONTROLS ---
            _rblConversionState = new RadioButtonList { Orientation = Orientation.Horizontal, Spacing = new Size(10, 0) };
            _rblConversionState.Items.Add(new ListItem { Text = "Apply conversions", Key = "On" });
            _rblConversionState.Items.Add(new ListItem { Text = "Original", Key = "Off" });
            _rblConversionState.SelectedKey = "On";

            _lblProcessedCount = new Label { Text = "Processed 0 curve(s)." };
            _lblMaxDev = new Label { Text = "Max dev: 0.0", TextColor = Colors.DimGray };
            _progressBar = new ProgressBar { MinValue = 0, MaxValue = Math.Max(1, _inputCurves.Count), Value = 0, Height = 12 };

            if (!LinePreviewColor.HasValue) LinePreviewColor = Colors.LimeGreen;
            if (!PolylinePreviewColor.HasValue) PolylinePreviewColor = Colors.Purple;
            if (!ArcPreviewColor.HasValue) ArcPreviewColor = GetDefaultArcPreviewColor();
            if (!BezierPreviewColor.HasValue) BezierPreviewColor = Colors.Blue;
            if (!NurbsPreviewColor.HasValue) NurbsPreviewColor = Colors.White;

            _swatchFont = new Font(SystemFont.Bold, 8);

            _btnPreview = new Button { Text = "Preview", MinimumSize = new Size(46, 22), Width = 50, Enabled = false };
            _btnPreview.Click += (s, e) => UpdatePreview(false);

            _txtPreviewThk = new TextBox
            {
                Text = SimplifyCrvOptions.PreviewThickness.ToString(),
                Width = 24,
                ToolTip = "Preview curve thickness (1-100)."
            };
            _txtPreviewTimeout = new TextBox
            {
                Text = SimplifyCrvOptions.AutoPreviewTimeout.ToString(),
                Width = 24,
                ToolTip = "Auto-preview timeout in seconds (1-60)."
            };

            _btnColorLines = CreateColorSwatchButton(
                "L", "Lines",
                () => LinePreviewColor ?? Colors.LimeGreen,
                c => LinePreviewColor = c,
                () => ShowLinePreview,
                b => ShowLinePreview = b);

            _btnColorPolylines = CreateColorSwatchButton(
                "P", "Polylines",
                () => PolylinePreviewColor ?? Colors.Purple,
                c => PolylinePreviewColor = c,
                () => ShowPolylinePreview,
                b => ShowPolylinePreview = b);

            _btnColorArcs = CreateColorSwatchButton(
                "A", "Arcs",
                () => ArcPreviewColor ?? GetDefaultArcPreviewColor(),
                c => ArcPreviewColor = c,
                () => ShowArcPreview,
                b => ShowArcPreview = b);

            _btnColorBeziers = CreateColorSwatchButton(
                "B", "Beziers",
                () => BezierPreviewColor ?? Colors.Blue,
                c => BezierPreviewColor = c,
                () => ShowBezierPreview,
                b => ShowBezierPreview = b);

            _btnColorNurbs = CreateColorSwatchButton(
                "N", "NURBS",
                () => NurbsPreviewColor ?? Colors.White,
                c => NurbsPreviewColor = c,
                () => ShowNurbsPreview,
                b => ShowNurbsPreview = b);

            _btnOk = new Button { Text = "OK", Enabled = false };
            _btnOk.Click += (s, e) =>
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
            _txtPreviewTimeout.TextChanged += OnPreviewTimeoutChanged;

            _rblConversionState.SelectedIndexChanged += OnOptionChanged;

            _chkSpansToLines.CheckedChanged += OnOptionChanged;
            _chkSpansToArcs.CheckedChanged += OnOptionChanged;
            _chkPolylineOutput.CheckedChanged += OnOptionChanged;

            _chkSpansToBeziers.CheckedChanged += OnOptionChanged;
            _chkMakeUniform.CheckedChanged += OnOptionChanged;
            _dropKnotSplit.SelectedIndexChanged += OnOptionChanged;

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
            var topGrid = new TableLayout { Spacing = new Size(5, 3) };
            topGrid.Rows.Add(new TableRow(
                new TableCell(new Label { Text = "Max crv dev:", VerticalAlignment = VerticalAlignment.Center }, false),
                new TableCell(_txtDistTol, true)
            ));
            topGrid.Rows.Add(new TableRow(
                new TableCell(new Label { Text = "Min seg len:", VerticalAlignment = VerticalAlignment.Center }, false),
                new TableCell(_txtMinSegLen, true)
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
                        new TableCell(new Label { Text = "Dev tol:", VerticalAlignment = VerticalAlignment.Center }, false),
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
                        new TableCell(new Label { Text = "Min arc bulge:", VerticalAlignment = VerticalAlignment.Center }, false),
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

            // 3. TAB 2: NURBS (2-row compact Degrees grid: 1-5 / 6-9)
            var degRow1 = new StackLayout { Orientation = Orientation.Horizontal, Spacing = 8 };
            for (int i = 0; i < 5; i++) degRow1.Items.Add(_chkDegrees[i]);

            var degRow2 = new StackLayout { Orientation = Orientation.Horizontal, Spacing = 8 };
            for (int i = 5; i < 9; i++) degRow2.Items.Add(_chkDegrees[i]);

            var degGridBlock = new StackLayout
            {
                Padding = new Padding(16, 0, 0, 2),
                Spacing = 3,
                Items =
                {
                    new Label { Text = "Degrees:" },
                    new Panel { Padding = new Padding(10, 0, 0, 0), Content = degRow1 },
                    new Panel { Padding = new Padding(10, 0, 0, 0), Content = degRow2 }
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
                Spacing = 5,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    _chkSpansToBeziers,
                    degGridBlock,
                    _chkMakeUniform,
                    new Label { Text = "Knot splitting:" },
                    knotSplitDropRow
                }
            };

            // 4. TAB 3: JOINTS (matches SmoothCrvJointsDialog row order and 2-row indented controls)
            var smoothGrid = new TableLayout { Spacing = new Size(5, 3) };
            smoothGrid.Rows.Add(new TableRow(new TableCell(_chkSmoothJoints, false), new TableCell(_dropSmoothMode, true)));
            smoothGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Open ends:", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_dropSmoothOpenEnds, true)));
            smoothGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Min kink (°):", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_txtMinKinkAngle, true)));
            smoothGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Lines:", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_dropSmoothLineMode, true)));
            smoothGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "Arcs:", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_dropSmoothArcMode, true)));
            smoothGrid.Rows.Add(new TableRow(new TableCell(new Label { Text = "NURBS:", VerticalAlignment = VerticalAlignment.Center }, false), new TableCell(_dropSmoothNurbsMode, true)));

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

            // 5. TAB 4: DIAGNOSTICS
            var reportRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 6,
                VerticalContentAlignment = VerticalAlignment.Center,
                Items = { _btnReport, _chkReportToClipboard }
            };

            _diagContent = new StackLayout
            {
                Padding = new Padding(7),
                Spacing = 6,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    reportRow,
                    _chkDebug
                }
            };

            _tabBodies = new Control[] { _analyticContent, _nurbsContent, _jointsContent, _diagContent };

            // 2-row x 2-column tab header grid (equal-width 50/50 cells per row)
            _tabButtonGrid = new TableLayout
            {
                Spacing = new Size(2, 2),
                Rows =
                {
                    new TableRow(
                        new TableCell(_tabButtons[0], true),
                        new TableCell(_tabButtons[1], true)
                    ),
                    new TableRow(
                        new TableCell(_tabButtons[2], true),
                        new TableCell(_tabButtons[3], true)
                    )
                }
            };

            _tabContentHost = new Panel { Content = _tabBodies[0] };
            _tabContentFrame = new Scrollable
            {
                Border = BorderType.Line,
                ExpandContentWidth = true,
                ExpandContentHeight = false,
                Content = _tabContentHost
            };

            _tabSection = new StackLayout
            {
                Spacing = 2,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items = { _tabButtonGrid, _tabContentFrame }
            };

            UpdateTabHeaders();

            // 6. REPORT HEADER (FIXED ABOVE STRETCHING REPORT BOX)
            _statusRow = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 8,
                VerticalContentAlignment = VerticalAlignment.Center,
                Items = { _lblProcessedCount, _lblMaxDev }
            };

            _statusSlot = new Panel
            {
                Height = 18,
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

            // 7. STRETCHING REPORT SCROLL AREA (grows vertically with dialog height; hides scrollbar when all rows fit)
            _reportTable = BuildFixedReportTable();
            _reportScrollArea = new Scrollable
            {
                Border = BorderType.Line,
                ExpandContentWidth = true,
                ExpandContentHeight = false,
                MinimumSize = new Size(0, MinReportScrollHeight),
                Content = new Panel { Padding = new Padding(4, 3, 6, 3), Content = _reportTable }
            };

            // 8. BOTTOM PINNED ACTION SECTION
            var previewLeftGroup = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 3,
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

            var colorBtnGroup = new StackLayout
            {
                Orientation = Orientation.Horizontal,
                Spacing = 2,
                VerticalContentAlignment = VerticalAlignment.Center,
                Items = { _btnColorLines, _btnColorPolylines, _btnColorArcs, _btnColorBeziers, _btnColorNurbs }
            };

            var previewBar = new TableLayout
            {
                Spacing = new Size(4, 0),
                Rows =
                {
                    new TableRow(
                        new TableCell(previewLeftGroup, false),
                        new TableCell(null, true),
                        new TableCell(colorBtnGroup, false)
                    )
                }
            };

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

            _actionSection = new StackLayout
            {
                Spacing = 4,
                HorizontalContentAlignment = HorizontalAlignment.Stretch,
                Items =
                {
                    previewBar,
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

            // Indices 14..19: Joint continuity counts
            AddSectionHeader("Joints");
            AddDataRow("Gap", 1);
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
                inJ.GInf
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
                outJ.GInf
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
            if (_tabButtons == null || _tabButtons.Length < 4) return;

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
                    : (_dropSmoothMode.SelectedIndex == 1 ? "G2/1" : "G2");
                _tabButtons[2].Text = $"Joints ({modeTag})";
            }
            else
            {
                _tabButtons[2].Text = "Joints (Off)";
            }

            _tabButtons[3].Text = "Diagnostics";
        }

        private int GetPreviewThickness()
        {
            if (int.TryParse(_txtPreviewThk.Text, out int v) && v >= 1 && v <= 100)
                return v;
            return SimplifyCrvOptions.PreviewThickness;
        }

        private int GetPreviewTimeoutSec()
        {
            if (int.TryParse(_txtPreviewTimeout.Text, out int v) && v >= 1 && v <= 60)
                return v;
            return SimplifyCrvOptions.AutoPreviewTimeout;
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

        private void OnPreviewTimeoutChanged(object sender, EventArgs e)
        {
            if (_isUpdatingTextProgrammatically) return;
            if (int.TryParse(_txtPreviewTimeout.Text, out int val) && val >= 1 && val <= 60)
            {
                _txtPreviewTimeout.BackgroundColor = Colors.White;
                SimplifyCrvOptions.AutoPreviewTimeout = val;
            }
            else
            {
                _txtPreviewTimeout.BackgroundColor = Colors.LightPink;
            }
        }

        private void OnToleranceTextChanged(object sender, EventArgs e)
        {
            if (_isUpdatingTextProgrammatically) return;

            _previewPending = true;
            _btnOk.Enabled = false;

            _lblProcessedCount.Text = "Waiting for input...";
            _lblMaxDev.Text = "";
            DimReportTablePending();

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

                double ProcessBox(TextBox tb, double defaultVal)
                {
                    if (!double.TryParse(tb.Text, out double val))
                    {
                        tb.BackgroundColor = Colors.LightPink;
                        allValid = false;
                        return double.NaN;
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
                    return val;
                }

                double defaultAngle = RhinoDoc.ActiveDoc != null
                    ? RhinoDoc.ActiveDoc.ModelAngleToleranceDegrees
                    : 1.0;

                ProcessBox(_txtDistTol, SimplifyCrvOptions.GetDefaultDistTol());
                ProcessBox(_txtMinKinkAngle, defaultAngle);
                ProcessBox(_txtLineDistTol, SimplifyCrvOptions.GetDefaultLineTol());
                ProcessBox(_txtArcBulgeTol, SimplifyCrvOptions.GetDefaultArcBulgeTol());
                ProcessBox(_txtMinSegLen, SimplifyCrvOptions.GetDefaultMinSegLength());

                _isUpdatingTextProgrammatically = false;

                if (allValid)
                {
                    UpdatePreview(true);
                }
                else
                {
                    SetPreviewRequired("Invalid tolerance entered.");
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

            _txtDistTol.Enabled = globalEnabled;
            _txtMinSegLen.Enabled = globalEnabled;

            _chkSpansToLines.Enabled = globalEnabled;
            _chkSpansToArcs.Enabled = globalEnabled;
            _chkSpansToBeziers.Enabled = globalEnabled;
            _chkMakeUniform.Enabled = globalEnabled;
            _dropKnotSplit.Enabled = globalEnabled;
            _chkSmoothJoints.Enabled = globalEnabled;
            _chkPolylineOutput.Enabled = globalEnabled;

            _txtLineDistTol.Enabled = globalEnabled && (_chkSpansToLines.Checked ?? false);
            _txtArcBulgeTol.Enabled = globalEnabled && (_chkSpansToArcs.Checked ?? false);

            bool bezEnabled = globalEnabled && (_chkSpansToBeziers.Checked ?? false);
            if (_chkDegrees != null)
            {
                foreach (var chk in _chkDegrees) chk.Enabled = bezEnabled;
            }

            bool smoothEnabled = globalEnabled && (_chkSmoothJoints.Checked ?? false);
            _dropSmoothMode.Enabled = smoothEnabled;
            _dropSmoothOpenEnds.Enabled = smoothEnabled;
            _txtMinKinkAngle.Enabled = smoothEnabled;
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
            if (_typingTimer != null)
            {
                _typingTimer.Stop();
                _typingTimer.Dispose();
            }

            if (double.TryParse(_txtDistTol.Text, out double dTol)) SimplifyCrvOptions.DistanceTolerance = dTol;
            if (double.TryParse(_txtLineDistTol.Text, out double lTol)) SimplifyCrvOptions.LineDistanceTolerance = lTol;
            if (double.TryParse(_txtMinSegLen.Text, out double sTol)) SimplifyCrvOptions.MinSegmentLength = sTol;
            if (double.TryParse(_txtArcBulgeTol.Text, out double abTol)) SimplifyCrvOptions.ArcBulgeTolerance = abTol;
            if (double.TryParse(_txtMinKinkAngle.Text, out double aTol)) SimplifyCrvOptions.MinKinkAngle = aTol;

            SimplifyCrvOptions.PreviewThickness = GetPreviewThickness();
            SimplifyCrvOptions.AutoPreviewTimeout = GetPreviewTimeoutSec();

            SimplifyCrvOptions.ConvertLines = _chkSpansToLines.Checked ?? false;
            SimplifyCrvOptions.ConvertArcs = _chkSpansToArcs.Checked ?? false;
            SimplifyCrvOptions.ConvertBeziers = _chkSpansToBeziers.Checked ?? false;
            SimplifyCrvOptions.MakeUniform = _chkMakeUniform.Checked ?? false;

            SimplifyCrvOptions.TargetDegrees.Clear();
            for (int i = 0; i < 9; i++)
            {
                if (_chkDegrees[i].Checked == true) SimplifyCrvOptions.TargetDegrees.Add(i + 1);
            }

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

            // Session-only static diagnostics and height state (not persisted to Rhino settings)
            ReportToClipboard = _chkReportToClipboard.Checked ?? true;
            PrintDebugLog = _chkDebug.Checked ?? false;
            if (this.Height >= this.MinimumSize.Height)
                _sessionWindowHeight = this.Height;

            base.OnClosed(e);
        }

        private void OnOptionChanged(object sender, EventArgs e)
        {
            UpdateControlEnableStates();
            UpdatePreview(true);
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

            var degs = new List<string>();
            for (int i = 0; i < 9; i++)
            {
                if (_chkDegrees[i].Checked == true) degs.Add((i + 1).ToString());
            }

            string[] knotSplitNames = { "DoNotSplit", "Kinks", "KinksAndCurvBreaks" };
            string[] smoothModeNames = { "G1Only", "G2wG1Fallback", "G2Only" };
            string[] lineModeNames = { "Lock", "KeepAsLine", "ConvertToNURBS" };
            string[] arcModeNames = { "Lock", "KeepAsArc", "ConvertToNURBS" };
            string[] nurbsModeNames = { "Lock", "ExtendTrim", "Deform" };
            string[] openEndNames = { "None", "Position", "Tangency", "Curvature" };

            int incrIdx = (_chkSmoothIncrAsNeeded.Checked ?? false) ? (_rbSmoothDeg.Checked ? 0 : 1) : 2;
            string[] incrNames = { "Deg", "SpanCount", "None" };

            var sb = new StringBuilder();
            sb.AppendLine("=== CADacombs ccSimplifyCrv Report (v0.2.12-alpha) ===");
            sb.AppendLine($"Doc      : AbsTol={docAbsTol:G} | AngleTol={docAngTol:G} deg | Units={units} | InputCurves={_inputCurves.Count}");
            sb.AppendLine($"Global   : Mode={(_rblConversionState.SelectedKey == "On" ? "Apply" : "Original")} | MaxCrvDev={_txtDistTol.Text} | MinSegLen={_txtMinSegLen.Text} | Thk={GetPreviewThickness()} | T/O={GetPreviewTimeoutSec()}s");
            sb.AppendLine($"Analytic : Lines={OnOff(_chkSpansToLines)} (Tol={_txtLineDistTol.Text}) | Arcs={OnOff(_chkSpansToArcs)} (MinBulge={_txtArcBulgeTol.Text}) | MergePolylines={OnOff(_chkPolylineOutput)}");
            sb.AppendLine($"NURBS    : Beziers={OnOff(_chkSpansToBeziers)} [{string.Join(",", degs)}] | MakeUniform={OnOff(_chkMakeUniform)} | KnotSplit={SafeName(knotSplitNames, _dropKnotSplit.SelectedIndex)}");
            sb.AppendLine($"Joints   : Smooth={OnOff(_chkSmoothJoints)} ({SafeName(smoothModeNames, _dropSmoothMode.SelectedIndex)}) | OpenEnds={SafeName(openEndNames, _dropSmoothOpenEnds.SelectedIndex)} | MinKink={_txtMinKinkAngle.Text} deg");
            sb.AppendLine($"           Lines={SafeName(lineModeNames, _dropSmoothLineMode.SelectedIndex)} | Arcs={SafeName(arcModeNames, _dropSmoothArcMode.SelectedIndex)} | NURBS={SafeName(nurbsModeNames, _dropSmoothNurbsMode.SelectedIndex)} | Incr={incrNames[incrIdx]}");
            sb.AppendLine($"           RejectInflections={OnOff(_chkSmoothPreventInflections)} | PreserveKnotCont={OnOff(_chkSmoothPreserveInternalCont)} (thru {(_rbSmoothIntG3.Checked ? "G3" : "G2")})");
            sb.AppendLine($"Diag     : Clipboard={OnOff(_chkReportToClipboard)} | DebugLog={OnOff(_chkDebug)}");
            sb.AppendLine($"Results  : PreviewPending={_previewPending} | Processed={_lastProcessedCount}/{_inputCurves.Count} | HasChanges={HasChanges} | MaxDev={FormatUtils.FormatDistance(MaxDeviation, prec)} ({MaxDeviation:E3})");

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

        private void SetPreviewRequired(string message)
        {
            _previewPending = true;
            _btnOk.Enabled = false;

            _btnPreview.Enabled = true;
            _btnPreview.TextColor = Colors.Red;
            _btnPreview.Font = new Font(SystemFont.Bold, _btnPreview.Font.Size);

            _statusSlot.Content = _statusRow;
            _lblProcessedCount.Text = message;
            _lblMaxDev.Text = "";
            DimReportTablePending();
        }

        private void ClearPreviewPending(int processedCount, double maxDev)
        {
            _previewPending = false;

            _btnPreview.Enabled = false;
            _btnPreview.TextColor = SystemColors.ControlText;
            _btnPreview.Font = new Font(SystemFont.Default, _btnPreview.Font.Size);

            int prec = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelDistanceDisplayPrecision : 4;
            _statusSlot.Content = _statusRow;
            _lblProcessedCount.Text = $"Processed {processedCount} curve(s).";
            _lblMaxDev.Text = $"Max dev: {FormatUtils.FormatDistance(maxDev, prec)}";
        }

        private bool UpdatePreview(bool autoRun)
        {
            SyncConduitSettings();

            DisposePreviousResults();
            ResultCurves = new List<Curve>();
            MaxDeviation = 0.0;
            _lastProcessedCount = 0;

            bool disableConversions = _rblConversionState.SelectedKey == "Off";

            if (!AnyOptionChecked || disableConversions)
            {
                HasChanges = false;
                _btnOk.Enabled = false;

                foreach (var c in _inputCurves) ResultCurves.Add(c.DuplicateCurve());
                _lastProcessedCount = _inputCurves.Count;
                _lastInStats = CurveStats.Analyze(_inputCurves);
                _lastOutStats = CurveStats.Analyze(ResultCurves);
                _lastInJoints = JointStats.Analyze(_inputCurves);
                _lastOutJoints = JointStats.Analyze(ResultCurves);

                ClearPreviewPending(_inputCurves.Count, 0.0);
                UpdateFixedReportTable(_lastInStats, _lastOutStats, _lastInJoints, _lastOutJoints);

                _conduit.PreviewCurves = ResultCurves;
                RhinoDoc.ActiveDoc?.Views.Redraw();
                return true;
            }

            if (!ValidateTolerances())
            {
                SetPreviewRequired("Invalid tolerance entered.");
                return false;
            }

            _progressBar.Value = 0;
            _statusSlot.Content = _progressBar;

            bool success = true;
            bool debugLog = _chkDebug.Checked ?? false;
            System.Diagnostics.Stopwatch sw = System.Diagnostics.Stopwatch.StartNew();
            double timeoutMs = GetPreviewTimeoutSec() * 1000.0;

            using (var escape = new EscapeTracker())
            {
                double distTol = double.Parse(_txtDistTol.Text);
                double lineTol = double.Parse(_txtLineDistTol.Text);
                double minKinkAngleDeg = double.Parse(_txtMinKinkAngle.Text);
                double arcBulgeTol = double.Parse(_txtArcBulgeTol.Text);
                double minSegLen = double.Parse(_txtMinSegLen.Text);

                List<int> targets = new List<int>();
                for (int i = 0; i < 9; i++) if (_chkDegrees[i].Checked == true) targets.Add(i + 1);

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

                int curvesProcessed = 0;
                foreach (var inputCurve in _inputCurves)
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

                    var crvSw = debugLog ? System.Diagnostics.Stopwatch.StartNew() : null;

                    var result = SimplifyCrvLogic.ExecutePipeline(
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
                        smoothOpenEnds
                    );

                    if (debugLog && crvSw != null)
                    {
                        crvSw.Stop();
                        string inType = inputCurve?.GetType().Name ?? "Null";
                        string outType = result.ResultCurve?.GetType().Name ?? "Null";
                        RhinoApp.WriteLine(
                            $"[SimplifyCrv] Curve {curvesProcessed + 1}: {inType} ({result.OriginalSegments} segs) -> {outType} ({result.NewSegments} segs) | MaxDev={result.MaxDev:E3} | {crvSw.ElapsedMilliseconds} ms");
                    }

                    MaxDeviation = Math.Max(MaxDeviation, result.MaxDev);
                    Curve previewCurve = (result.ResultCurve != null && !ReferenceEquals(result.ResultCurve, inputCurve))
                        ? result.ResultCurve
                        : inputCurve.DuplicateCurve();
                    ResultCurves.Add(previewCurve);

                    curvesProcessed++;
                    _progressBar.Value++;
                    RhinoApp.Wait();
                }

                if (success)
                {
                    _lastProcessedCount = curvesProcessed;
                    _lastInStats = CurveStats.Analyze(_inputCurves);
                    _lastOutStats = CurveStats.Analyze(ResultCurves);
                    _lastInJoints = JointStats.Analyze(_inputCurves);
                    _lastOutJoints = JointStats.Analyze(ResultCurves);

                    HasChanges = _lastInStats.HasDifferences(_lastOutStats) ||
                                 _lastInJoints.HasDifferences(_lastOutJoints) ||
                                 MaxDeviation > RhinoMath.ZeroTolerance;
                    _btnOk.Enabled = HasChanges;

                    ClearPreviewPending(curvesProcessed, MaxDeviation);
                    UpdateFixedReportTable(_lastInStats, _lastOutStats, _lastInJoints, _lastOutJoints);
                }
                else
                {
                    HasChanges = false;
                    _btnOk.Enabled = false;
                    DisposePreviousResults();
                }
            }

            _statusSlot.Content = _statusRow;
            _conduit.PreviewCurves = ResultCurves;
            RhinoDoc.ActiveDoc?.Views.Redraw();

            return success;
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
            foreach (var c in curves) AnalyzeSingle(c, stats, true);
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

        public static JointStats Analyze(IEnumerable<Curve> curves)
        {
            var stats = new JointStats();
            if (curves == null) return stats;

            var doc = RhinoDoc.ActiveDoc;
            double distTol = doc != null ? doc.ModelAbsoluteTolerance : 1e-3;
            double g1Ang = doc != null ? doc.ModelAngleToleranceDegrees : 1.0;

            foreach (var crv in curves)
            {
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
                    ClassifyJoin(nc, spans[i], nc, spans[i], distTol, g1Ang, stats);
                }
            }
            finally
            {
                if (ownsNc) nc.Dispose();
            }
        }

        private static void ClassifyJoin(Curve cB, double tB, Curve cA, double tA, double distTol, double g1Ang, JointStats stats)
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
                    stats.GInf++;
                    return;
                }

                var vB = ContinuityUtils.GetContinuityVectorsAt(ncB, tB, CurveEvaluationSide.Below);
                var vA = ContinuityUtils.GetContinuityVectorsAt(ncA, tA, CurveEvaluationSide.Above);
                int? level = ContinuityUtils.GetContinuityLevel(vB, vA, distTol, g1Ang, 2.0, 5.0);

                if (!level.HasValue) stats.Gap++;
                else if (level.Value == 0) stats.G0++;
                else if (level.Value == 1) stats.G1++;
                else if (level.Value == 2) stats.G2++;
                else stats.G3Plus++;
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
                   G2 != other.G2 || G3Plus != other.G3Plus || GInf != other.GInf;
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
    }
}
