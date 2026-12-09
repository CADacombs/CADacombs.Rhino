using System;
using Rhino;

namespace CADacombs.Core.Curves
{
    public static class ConvertToArcOptions
    {
        public const double DefaultTolRatio = 1000.0;

        private static double? _devTol;
        private static double? _tanTol;
        private static double? _minNewCrvLen;
        private static double? _minArcBulge;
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

        public static double TanTol
        {
            get => _tanTol ?? CurveConvertUtils.GetDefaultAngleTolDeg(RhinoDoc.ActiveDoc);
            set => _tanTol = value;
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

        public static double MinArcBulge
        {
            get => _minArcBulge ?? CurveConvertUtils.GetDefaultMinArcBulge(RhinoDoc.ActiveDoc);
            set
            {
                _minArcBulge = value;
                EnsureUnitsCaptured(RhinoDoc.ActiveDoc);
            }
        }

        public static bool PolycurveModeSegments { get; set; } = true;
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

        public static double ResetMinArcBulgeToDefault(RhinoDoc doc)
        {
            double val = CurveConvertUtils.GetDefaultMinArcBulge(doc);
            _minArcBulge = val;
            CurveConvertUtils.CaptureDocumentUnits(doc, out _lastUnitSystem, out _lastMetersPerUnit);
            return val;
        }

        public static double ResetTanTolToDefault(RhinoDoc doc)
        {
            double val = CurveConvertUtils.GetDefaultAngleTolDeg(doc);
            _tanTol = val;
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

            bool needsInit = !_devTol.HasValue || !_minNewCrvLen.HasValue || !_minArcBulge.HasValue;
            if (needsInit && _lastUnitSystem == UnitSystem.Unset)
            {
                if (!_devTol.HasValue) _devTol = CurveConvertUtils.GetDefaultDevTol(doc);
                if (!_minNewCrvLen.HasValue) _minNewCrvLen = CurveConvertUtils.GetDefaultMinCurveLength(doc);
                if (!_minArcBulge.HasValue) _minArcBulge = CurveConvertUtils.GetDefaultMinArcBulge(doc);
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
                if (_minArcBulge.HasValue && _minArcBulge.Value > 0.0)
                    _minArcBulge = CurveConvertUtils.CleanScaledDouble(_minArcBulge.Value * scale);
            }

            if (!_devTol.HasValue) _devTol = CurveConvertUtils.GetDefaultDevTol(doc);
            if (!_minNewCrvLen.HasValue) _minNewCrvLen = CurveConvertUtils.GetDefaultMinCurveLength(doc);
            if (!_minArcBulge.HasValue) _minArcBulge = CurveConvertUtils.GetDefaultMinArcBulge(doc);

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
