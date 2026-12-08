using System;
using System.Collections.Generic;
using System.Linq;
using Rhino;
using Rhino.Geometry;

namespace CADacombs.Core.Curves
{
    public static class ConvertToUniformCurveLogic
    {
        // Backward-compatible 5-parameter overload (keeps input degree)
        public static (NurbsCurve UniformCurve, double Deviation, string Log) TryMakeUniform(
            Curve crvIn,
            bool limitDev,
            double devTol,
            bool preserveEndTangents,
            bool preserveEndCurvatures)
        {
            var res = TryMakeUniformCore(crvIn, null, limitDev, devTol, preserveEndTangents, preserveEndCurvatures, trackFailureDev: false);
            return (res.UniformCurve, res.Deviation, res.Log);
        }

        // Target-degrees overload (degrees 3..5 when targetDegrees != null)
        public static (NurbsCurve UniformCurve, double Deviation, string Log) TryMakeUniform(
            Curve crvIn,
            IList<int> targetDegrees,
            bool limitDev,
            double devTol,
            bool preserveEndTangents,
            bool preserveEndCurvatures)
        {
            var res = TryMakeUniformCore(crvIn, targetDegrees, limitDev, devTol, preserveEndTangents, preserveEndCurvatures, trackFailureDev: false);
            return (res.UniformCurve, res.Deviation, res.Log);
        }

        // Detailed standalone entry point for ccConvertCrvToUniform (reports failure deviation and skipped status)
        public static (NurbsCurve UniformCurve, double Deviation, bool WasSkipped, string Log) TryMakeUniformDetailed(
            Curve crvIn,
            bool limitDev,
            double devTol,
            KnotRemovalUtils.PreserveEndType preserveEnds)
        {
            bool preserveTan = preserveEnds != KnotRemovalUtils.PreserveEndType.None;
            bool preserveCurv = preserveEnds == KnotRemovalUtils.PreserveEndType.Curvature;
            return TryMakeUniformCore(crvIn, null, limitDev, devTol, preserveTan, preserveCurv, trackFailureDev: true);
        }

        private static (NurbsCurve UniformCurve, double Deviation, bool WasSkipped, string Log) TryMakeUniformCore(
            Curve crvIn,
            IList<int> targetDegrees,
            bool limitDev,
            double devTol,
            bool preserveEndTangents,
            bool preserveEndCurvatures,
            bool trackFailureDev)
        {
            if (crvIn == null) return (null, 0.0, true, "Input is null.");

            NurbsCurve ncIn = crvIn as NurbsCurve ?? crvIn.ToNurbsCurve();
            if (ncIn == null) return (null, 0.0, true, "Failed to convert input to NurbsCurve.");
            bool ownsNcIn = !ReferenceEquals(ncIn, crvIn);

            try
            {
                double docAbsTol = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelAbsoluteTolerance : 1e-3;
                double docAngRad = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelAngleToleranceRadians : RhinoMath.ToRadians(1.0);
                double docRelTol = RhinoDoc.ActiveDoc != null ? RhinoDoc.ActiveDoc.ModelRelativeTolerance : 0.01;

                double activeDevTol = limitDev ? devTol : double.MaxValue;
                double sampleTol = Math.Max(1e-6, Math.Min(0.1 * docAbsTol, limitDev && devTol > 0.0 ? 0.1 * devTol : 0.1 * docAbsTol));
                double angTol = Math.Max(0.1 * docAngRad, 1e-6);
                double curvRelTol = Math.Max(0.1 * docRelTol, 1e-4);

                List<int> activeDegrees = null;
                if (targetDegrees != null)
                {
                    activeDegrees = targetDegrees
                        .Where(d => d >= 3 && d <= 5)
                        .Distinct()
                        .OrderBy(d => d)
                        .ToList();

                    if (activeDegrees.Count == 0)
                        return (null, 0.0, true, "No target degrees (3-5) enabled for uniform conversion.");

                    if (!ncIn.IsRational && UniformityChecker.IsUniform(ncIn) && activeDegrees.Contains(ncIn.Degree))
                        return (null, 0.0, true, $"Curve is already uniform at degree {ncIn.Degree}.");
                }
                else
                {
                    if (UniformityChecker.IsUniform(ncIn))
                        return (null, 0.0, true, "Curve is already uniform.");
                }

                double bestFailedDev = double.MaxValue;

                // 1. Fast path: In-place knot regularization when degree is already allowed and interior knots are simple
                bool degreeAllowedForInPlace = activeDegrees == null || (!ncIn.IsRational && activeDegrees.Contains(ncIn.Degree));
                bool hasSimpleKnots = activeDegrees == null || ncIn.IsPeriodic || (ncIn.Points.Count == ncIn.SpanCount + ncIn.Degree);
                bool enoughCvsForCurv = activeDegrees == null || !preserveEndCurvatures || ncIn.IsPeriodic || ncIn.Points.Count >= 6;

                if (degreeAllowedForInPlace && hasSimpleKnots && enoughCvsForCurv)
                {
                    NurbsCurve ncDirect = ncIn.DuplicateCurve() as NurbsCurve;
                    if (ncDirect != null)
                    {
                        if (ncIn.IsPeriodic)
                            ncDirect.Knots.CreatePeriodicKnots(1.0);
                        else
                            ncDirect.Knots.CreateUniformKnots(1.0);

                        bool condOk = true;
                        if (!ncDirect.IsPeriodic && (preserveEndTangents || preserveEndCurvatures))
                        {
                            var condType = preserveEndCurvatures
                                ? NurbsCurve.NurbsCurveEndConditionType.Curvature
                                : NurbsCurve.NurbsCurveEndConditionType.Tangency;
                            condOk = MatchEndConditions(ncDirect, ncIn, condType) &&
                                     VerifyEndContinuity(ncDirect, ncIn, preserveEndTangents || preserveEndCurvatures, preserveEndCurvatures, angTol, curvRelTol);
                        }

                        if (condOk &&
                            UniformityChecker.IsUniform(ncDirect) &&
                            Curve.GetDistancesBetweenCurves(crvIn, ncDirect, sampleTol, out double directDev, out _, out _, out _, out _, out _))
                        {
                            if (directDev <= activeDevTol)
                            {
                                return (ncDirect, directDev, false, $"Successfully made uniform at degree {ncDirect.Degree} (Dev: {directDev:E3}).");
                            }

                            if (trackFailureDev && directDev < bestFailedDev)
                                bestFailedDev = directDev;
                        }

                        ncDirect.Dispose();
                    }
                }

                if (activeDegrees == null)
                {
                    double failDev = (trackFailureDev && bestFailedDev < double.MaxValue) ? bestFailedDev : 0.0;
                    string failMsg = failDev > 0.0
                        ? $"Result exceeded allowed deviation (Required: {failDev:E3})."
                        : "Result exceeded allowed deviation or could not preserve end conditions.";
                    return (null, failDev, false, failMsg);
                }

                // 2. Uniform B-spline Rebuild search across enabled target degrees (3..5)
                bool wantTan = preserveEndTangents || preserveEndCurvatures;
                int maxSpans = Math.Min(48, Math.Max(ncIn.SpanCount * 3, 12));

                foreach (int deg in activeDegrees)
                {
                    int minSpans = (!ncIn.IsPeriodic && preserveEndCurvatures)
                        ? Math.Max(2, 6 - deg)
                        : Math.Max(2, ncIn.IsPeriodic ? deg + 1 : 2);

                    for (int nSpans = minSpans; nSpans <= maxSpans; nSpans++)
                    {
                        int pointCount = ncIn.IsPeriodic ? Math.Max(nSpans, deg + 1) : (nSpans + deg);
                        NurbsCurve rebuilt = ncIn.Rebuild(pointCount, deg, wantTan);
                        if (rebuilt == null || !rebuilt.IsValid)
                        {
                            rebuilt?.Dispose();
                            continue;
                        }

                        bool endOk = true;
                        if (!rebuilt.IsPeriodic && wantTan)
                        {
                            var condType = preserveEndCurvatures
                                ? NurbsCurve.NurbsCurveEndConditionType.Curvature
                                : NurbsCurve.NurbsCurveEndConditionType.Tangency;
                            endOk = MatchEndConditions(rebuilt, ncIn, condType) &&
                                    VerifyEndContinuity(rebuilt, ncIn, wantTan, preserveEndCurvatures, angTol, curvRelTol);
                        }

                        if (endOk &&
                            UniformityChecker.IsUniform(rebuilt) &&
                            Curve.GetDistancesBetweenCurves(crvIn, rebuilt, sampleTol, out double dev, out _, out _, out _, out _, out _))
                        {
                            if (dev <= activeDevTol)
                            {
                                return (rebuilt, dev, false, $"Rebuilt uniform deg {deg} ({rebuilt.SpanCount} spans, Dev: {dev:E3}).");
                            }

                            if (trackFailureDev && dev < bestFailedDev)
                                bestFailedDev = dev;
                        }

                        rebuilt.Dispose();
                    }
                }

                double outFailDev = (trackFailureDev && bestFailedDev < double.MaxValue) ? bestFailedDev : 0.0;
                return (null, outFailDev, false, "No uniform curve within target degrees (3-5) met the deviation tolerance.");
            }
            finally
            {
                if (ownsNcIn) ncIn.Dispose();
            }
        }

        private static bool MatchEndConditions(NurbsCurve toMod, NurbsCurve refCrv, NurbsCurve.NurbsCurveEndConditionType type)
        {
            Vector3d startCurvature = type == NurbsCurve.NurbsCurveEndConditionType.Curvature
                ? refCrv.CurvatureAt(refCrv.Domain.Min)
                : Vector3d.Zero;
            Vector3d endCurvature = type == NurbsCurve.NurbsCurveEndConditionType.Curvature
                ? refCrv.CurvatureAt(refCrv.Domain.Max)
                : Vector3d.Zero;

            bool startSuccess = toMod.SetEndCondition(
                false, type, toMod.PointAtStart, refCrv.TangentAtStart, startCurvature);
            bool endSuccess = toMod.SetEndCondition(
                true, type, toMod.PointAtEnd, refCrv.TangentAtEnd, endCurvature);

            return startSuccess && endSuccess;
        }

        private static bool VerifyEndContinuity(
            NurbsCurve cand, NurbsCurve refCrv,
            bool checkTangents, bool checkCurvature,
            double angTolRad, double curvRelTol)
        {
            if (checkTangents)
            {
                if (Vector3d.VectorAngle(refCrv.TangentAtStart, cand.TangentAtStart) > angTolRad ||
                    Vector3d.VectorAngle(refCrv.TangentAtEnd, cand.TangentAtEnd) > angTolRad)
                    return false;
            }

            if (checkCurvature)
            {
                if (!CurvatureMatches(refCrv.CurvatureAt(refCrv.Domain.Min), cand.CurvatureAt(cand.Domain.Min), curvRelTol) ||
                    !CurvatureMatches(refCrv.CurvatureAt(refCrv.Domain.Max), cand.CurvatureAt(cand.Domain.Max), curvRelTol))
                    return false;
            }

            return true;
        }

        private static bool CurvatureMatches(Vector3d kIn, Vector3d kOut, double relTol)
        {
            double maxLen = Math.Max(kIn.Length, kOut.Length);
            if (maxLen <= 1e-6)
                return (kIn - kOut).Length <= 1e-6;

            return (kIn - kOut).Length / maxLen <= relTol;
        }
    }
}
