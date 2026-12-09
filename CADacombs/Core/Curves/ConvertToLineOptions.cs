using System;
using Rhino;

namespace CADacombs.Core.Curves
{
    public static class ConvertToLineOptions
    {
        public const double DefaultTolRatio = 100.0;

        private static double? _devTol;
        private static double? _minNewCrvLen;
        private static UnitSystem _lastUnitSystem = UnitSystem.Unset;
        private static double _lastMetersPerUnit = 0.0;

        public static bool TolByRatio { get; set; } = false;
        public static double TolRatio { get; set; } = DefaultTolRatio;

        public static double DevTol
        {
            get => _devTol ?? CurveConvertUtils.GetDefaultDevTol(RhinoDoc.ActiveDoc);
            set
            {
                _devTol = value;
                EnsureUnitsCaptured(RhinoDoc.ActiveDoc);
            }
        }

        public static double MinNewCrvLen
        {
            get => _minNewCrvLen ?? CurveConvertUtils.GetDefaultMinCurveLength(RhinoDoc.ActiveDoc);
            set
            {
                _minNewCrvLen = value;
                EnsureUnitsCaptured(RhinoDoc.ActiveDoc);
            }
        }

        public static bool PolycurveModeSegments { get; set; } = true;
        public static bool ProcessArcs { get; set; } = false;
        public static bool DeleteInput { get; set; } = true;

        // Backward-compatible alias for any callers referencing Replace
        public static bool Replace
        {
            get => DeleteInput;
            set => DeleteInput = value;
        }

        public static bool Echo { get; set; } = true;

        public static double ResetDevTolToDefault(RhinoDoc doc)
        {
            double val = CurveConvertUtils.GetDefaultDevTol(doc);
            _devTol = val;
            CurveConvertUtils.CaptureDocumentUnits(doc, out _lastUnitSystem, out _lastMetersPerUnit);
            return val;
        }

        public static double ResetMinNewCrvLenToDefault(RhinoDoc doc)
        {
            double val = CurveConvertUtils.GetDefaultMinCurveLength(doc);
            _minNewCrvLen = val;
            CurveConvertUtils.CaptureDocumentUnits(doc, out _lastUnitSystem, out _lastMetersPerUnit);
            return val;
        }

        public static double ResetTolRatioToDefault()
        {
            TolRatio = DefaultTolRatio;
            return TolRatio;
        }

        /// <summary>
        /// Initializes sticky distance defaults on first command run and scales them
        /// automatically whenever a document with a different unit system is active.
        /// </summary>
        public static void SyncForDocument(RhinoDoc doc)
        {
            if (doc == null) return;

            bool needsInit = !_devTol.HasValue || !_minNewCrvLen.HasValue;
            if (needsInit && _lastUnitSystem == UnitSystem.Unset)
            {
                if (!_devTol.HasValue) _devTol = CurveConvertUtils.GetDefaultDevTol(doc);
                if (!_minNewCrvLen.HasValue) _minNewCrvLen = CurveConvertUtils.GetDefaultMinCurveLength(doc);
                CurveConvertUtils.CaptureDocumentUnits(doc, out _lastUnitSystem, out _lastMetersPerUnit);
                return;
            }

            double scale = CurveConvertUtils.GetUnitScaleForDocument(
                _lastUnitSystem, _lastMetersPerUnit, doc,
                out UnitSystem curUnits, out double curMpu);

            bool unitChanged = (_lastUnitSystem != curUnits) ||
                               (curUnits == UnitSystem.CustomUnits &&
                                Math.Abs(_lastMetersPerUnit - curMpu) > 1e-12 * Math.Max(1.0, curMpu));

            if (unitChanged && Math.Abs(scale - 1.0) > 1e-12)
            {
                if (_devTol.HasValue && _devTol.Value > 0.0)
                    _devTol = CurveConvertUtils.CleanScaledDouble(_devTol.Value * scale);
                if (_minNewCrvLen.HasValue && _minNewCrvLen.Value > 0.0)
                    _minNewCrvLen = CurveConvertUtils.CleanScaledDouble(_minNewCrvLen.Value * scale);
            }

            if (!_devTol.HasValue) _devTol = CurveConvertUtils.GetDefaultDevTol(doc);
            if (!_minNewCrvLen.HasValue) _minNewCrvLen = CurveConvertUtils.GetDefaultMinCurveLength(doc);

            _lastUnitSystem = curUnits;
            _lastMetersPerUnit = curMpu;
        }

        private static void EnsureUnitsCaptured(RhinoDoc doc)
        {
            if (_lastUnitSystem == UnitSystem.Unset && doc != null)
                CurveConvertUtils.CaptureDocumentUnits(doc, out _lastUnitSystem, out _lastMetersPerUnit);
        }
    }
}
