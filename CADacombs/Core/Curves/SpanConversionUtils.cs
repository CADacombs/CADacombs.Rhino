using System;
using System.Collections.Generic;
using System.Linq;
using Rhino;
using Rhino.Geometry;

namespace CADacombs.Core.Curves
{
    public static class SpanConversionUtils
    {
        public delegate (Curve Converted, double Deviation, string Log) CurveEvaluator(Curve input);

        private class Block
        {
            public int StartIdx { get; set; }
            public int EndIdx { get; set; }
            public bool IsValid { get; set; }
            public Curve ConvertedCurve { get; set; }
            public double Dev { get; set; }
        }

        public static (Curve[] Segments, double MaxDev)? ConvertBetweenKnots(
            NurbsCurve ncIn,
            CurveEvaluator evaluator,
            bool tolByRatio,
            double tolRatio,
            double devTol,
            double minNewCrvLen,
            double arcBulgeTol,
            bool onlySplitAtFullyMultipleKnots,
            double minKinkAngleDeg = -1.0,
            IList<Curve> sourcePolySegments = null)
        {
            if (ncIn == null) return null;

            bool enforceMinKink = minKinkAngleDeg >= 0.0;
            List<double> tNodesList = new List<double> { ncIn.Domain.Min };

            for (int k = ncIn.Degree; k < ncIn.Knots.Count - ncIn.Degree; k++)
            {
                double t = ncIn.Knots[k];
                if (tNodesList.Contains(t)) continue;

                if (onlySplitAtFullyMultipleKnots && ncIn.Knots.KnotMultiplicity(k) < ncIn.Degree)
                {
                    if (!enforceMinKink || !IsHardKinkAtParameter(ncIn, t, minKinkAngleDeg))
                        continue;
                }

                tNodesList.Add(t);
            }

            if (!tNodesList.Contains(ncIn.Domain.Max)) tNodesList.Add(ncIn.Domain.Max);
            double[] tNodes = tNodesList.ToArray();

            Curve[] atomicSegs = new Curve[tNodes.Length - 1];
            for (int i = 0; i < atomicSegs.Length; i++)
            {
                atomicSegs[i] = ncIn.Trim(new Interval(tNodes[i], tNodes[i + 1]));
            }

            bool[] hasHardKinkBefore = new bool[atomicSegs.Length];
            if (enforceMinKink)
            {
                for (int i = 1; i < atomicSegs.Length; i++)
                {
                    hasHardKinkBefore[i] = IsHardKinkBetweenSegments(atomicSegs[i - 1], atomicSegs[i], minKinkAngleDeg);
                }
            }

            bool[] isSegWithinTol = new bool[atomicSegs.Length];
            Curve[] atomicConverted = new Curve[atomicSegs.Length];
            double[] atomicDev = new double[atomicSegs.Length];

            for (int i = 0; i < atomicSegs.Length; i++)
            {
                if (atomicSegs[i] == null) continue;
                var eval = evaluator(atomicSegs[i]);
                if (eval.Converted != null &&
                    IsWithinDeviationTolerance(atomicSegs[i], eval.Converted, eval.Deviation, tolByRatio, tolRatio, devTol))
                {
                    isSegWithinTol[i] = true;
                    atomicConverted[i] = ReferenceEquals(eval.Converted, atomicSegs[i])
                        ? eval.Converted.DuplicateCurve()
                        : eval.Converted;
                    atomicDev[i] = eval.Deviation;
                }
                else if (eval.Converted != null && !ReferenceEquals(eval.Converted, atomicSegs[i]) && !ReferenceEquals(eval.Converted, ncIn))
                {
                    eval.Converted.Dispose();
                }
            }

            if (!isSegWithinTol.Contains(true))
            {
                DisposeCurveArray(atomicConverted, ncIn);
                DisposeAtomicSegments(atomicSegs, null);
                return null;
            }

            // Map original PolyCurve segment boundaries onto tNodes indices (when ncIn came from a multi-segment PolyCurve batch)
            int[] polySegNodeBounds = null;
            HashSet<int> polyBoundaryNodeSet = null;
            if (sourcePolySegments != null && sourcePolySegments.Count > 1 &&
                TryMapPolySegmentBoundaries(ncIn, tNodes, atomicSegs, sourcePolySegments, out polySegNodeBounds))
            {
                polyBoundaryNodeSet = new HashSet<int>();
                for (int m = 1; m < polySegNodeBounds.Length - 1; m++)
                    polyBoundaryNodeSet.Add(polySegNodeBounds[m]);
            }

            List<Block> blocks = new List<Block>();
            int segIdx = 0;

            while (segIdx < atomicSegs.Length)
            {
                if (!isSegWithinTol[segIdx] || atomicSegs[segIdx] == null)
                {
                    blocks.Add(new Block { StartIdx = segIdx, EndIdx = segIdx + 1, IsValid = false, ConvertedCurve = null, Dev = 0.0 });
                    segIdx++;
                    continue;
                }

                // Reuse the already-evaluated single-span conversion for j == segIdx instead of re-trimming and re-solving
                Curve lastValidSeg = atomicConverted[segIdx];
                atomicConverted[segIdx] = null;
                double lastValidDev = atomicDev[segIdx];
                int j = segIdx + 1;

                for (; j < atomicSegs.Length; j++)
                {
                    if (enforceMinKink && hasHardKinkBefore[j]) break;
                    if (!isSegWithinTol[j] || atomicSegs[j] == null) break;

                    Curve concatSeg = ncIn.Trim(new Interval(tNodes[segIdx], tNodes[j + 1]));
                    if (concatSeg == null) break;

                    var eval = evaluator(concatSeg);
                    if (eval.Converted != null &&
                        IsWithinDeviationTolerance(concatSeg, eval.Converted, eval.Deviation, tolByRatio, tolRatio, devTol))
                    {
                        if (lastValidSeg != null && !ReferenceEquals(lastValidSeg, eval.Converted) && !ReferenceEquals(lastValidSeg, ncIn))
                            lastValidSeg.Dispose();

                        lastValidSeg = eval.Converted;
                        lastValidDev = eval.Deviation;

                        if (!ReferenceEquals(concatSeg, lastValidSeg))
                            concatSeg.Dispose();
                    }
                    else
                    {
                        if (eval.Converted != null && !ReferenceEquals(eval.Converted, concatSeg) && !ReferenceEquals(eval.Converted, ncIn))
                            eval.Converted.Dispose();
                        concatSeg.Dispose();
                        break;
                    }
                }

                if (lastValidSeg != null)
                {
                    blocks.Add(new Block { StartIdx = segIdx, EndIdx = j, IsValid = true, ConvertedCurve = lastValidSeg, Dev = lastValidDev });
                    segIdx = j;
                }
                else
                {
                    blocks.Add(new Block { StartIdx = segIdx, EndIdx = segIdx + 1, IsValid = false, ConvertedCurve = null, Dev = 0.0 });
                    segIdx++;
                }
            }

            // Any individual atomicConverted[k] spans absorbed into multi-span blocks are no longer needed
            DisposeCurveArray(atomicConverted, ncIn);

            // Closed Curve Seam Healing (skipped if the closed seam itself is an intentional >= minKinkAngleDeg corner)
            bool seamIsHardKink = enforceMinKink &&
                                  ncIn.IsClosed &&
                                  atomicSegs.Length >= 2 &&
                                  IsHardKinkBetweenSegments(atomicSegs[atomicSegs.Length - 1], atomicSegs[0], minKinkAngleDeg);

            if (ncIn.IsClosed && !seamIsHardKink && blocks.Count > 1 && blocks[0].IsValid && blocks[blocks.Count - 1].IsValid)
            {
                Curve startOriginal = ncIn.Trim(new Interval(tNodes[blocks[0].StartIdx], tNodes[blocks[0].EndIdx]));
                Curve endOriginal = ncIn.Trim(new Interval(tNodes[blocks[blocks.Count - 1].StartIdx], tNodes[blocks[blocks.Count - 1].EndIdx]));

                if (startOriginal != null && endOriginal != null)
                {
                    var joined = Curve.JoinCurves(new[] { endOriginal, startOriginal });
                    if (joined != null && joined.Length == 1)
                    {
                        var eval = evaluator(joined[0]);
                        if (eval.Converted != null &&
                            IsWithinDeviationTolerance(joined[0], eval.Converted, eval.Deviation, tolByRatio, tolRatio, devTol))
                        {
                            DisposeConvertedIfOwned(blocks[0].ConvertedCurve, ncIn, atomicSegs);
                            DisposeConvertedIfOwned(blocks[blocks.Count - 1].ConvertedCurve, ncIn, atomicSegs);

                            blocks[0].StartIdx = blocks[blocks.Count - 1].StartIdx;
                            blocks[0].ConvertedCurve = eval.Converted;
                            blocks[0].Dev = eval.Deviation;
                            blocks.RemoveAt(blocks.Count - 1);

                            if (!ReferenceEquals(joined[0], eval.Converted))
                                joined[0].Dispose();
                        }
                        else
                        {
                            if (eval.Converted != null && !ReferenceEquals(eval.Converted, joined[0]) && !ReferenceEquals(eval.Converted, ncIn))
                                eval.Converted.Dispose();
                            joined[0].Dispose();
                        }
                    }
                    else if (joined != null)
                    {
                        foreach (var jc in joined) jc?.Dispose();
                    }
                }

                startOriginal?.Dispose();
                endOriginal?.Dispose();
            }

            // Validate final length & arc-bulge thresholds BEFORE coalescing unconverted blocks
            var validatedBlocks = new List<Block>(blocks.Count + 1);
            Block deferredWrappedTail = null;
            bool anyAccepted = false;

            foreach (var block in blocks)
            {
                if (!block.IsValid)
                {
                    validatedBlocks.Add(block);
                    continue;
                }

                bool accept = block.ConvertedCurve != null && block.ConvertedCurve.GetLength() >= minNewCrvLen;
                if (accept && arcBulgeTol > 0.0 && block.ConvertedCurve is ArcCurve arc)
                {
                    double sagitta = arc.Radius * (1.0 - Math.Cos(arc.AngleRadians / 2.0));
                    if (sagitta < arcBulgeTol) accept = false;
                }

                if (accept)
                {
                    anyAccepted = true;
                    validatedBlocks.Add(block);
                }
                else
                {
                    DisposeConvertedIfOwned(block.ConvertedCurve, ncIn, atomicSegs);
                    if (block.StartIdx > block.EndIdx)
                    {
                        // Wrapped seam block rejected: split back into head [0, EndIdx] and deferred tail [StartIdx, M]
                        validatedBlocks.Add(new Block { StartIdx = 0, EndIdx = block.EndIdx, IsValid = false });
                        deferredWrappedTail = new Block { StartIdx = block.StartIdx, EndIdx = atomicSegs.Length, IsValid = false };
                    }
                    else
                    {
                        validatedBlocks.Add(new Block { StartIdx = block.StartIdx, EndIdx = block.EndIdx, IsValid = false });
                    }
                }
            }

            if (deferredWrappedTail != null)
                validatedBlocks.Add(deferredWrappedTail);

            if (!anyAccepted)
            {
                DisposeAtomicSegments(atomicSegs, null);
                return null;
            }

            // Coalesce consecutive unconverted (!IsValid) blocks so multi-span curves are never shattered at internal knots,
            // while respecting original PolyCurve segment boundaries when sourcePolySegments is provided.
            var coalescedBlocks = new List<Block>(validatedBlocks.Count);
            foreach (var blk in validatedBlocks)
            {
                if (!blk.IsValid && coalescedBlocks.Count > 0)
                {
                    Block prev = coalescedBlocks[coalescedBlocks.Count - 1];
                    bool crossesPolyBoundary = polyBoundaryNodeSet != null && polyBoundaryNodeSet.Contains(blk.StartIdx);
                    if (!prev.IsValid && prev.EndIdx == blk.StartIdx && !crossesPolyBoundary)
                    {
                        prev.EndIdx = blk.EndIdx;
                        continue;
                    }
                }
                coalescedBlocks.Add(blk);
            }

            // If a single closed NurbsCurve had an arbitrary smooth seam inside an unconverted region, heal across the seam
            Curve wrappedUnconvertedTail = null;
            if (ncIn.IsClosed && !seamIsHardKink && polyBoundaryNodeSet == null &&
                coalescedBlocks.Count > 1 && !coalescedBlocks[0].IsValid && !coalescedBlocks[coalescedBlocks.Count - 1].IsValid)
            {
                int e0 = coalescedBlocks[0].EndIdx;
                int sLast = coalescedBlocks[coalescedBlocks.Count - 1].StartIdx;
                var seamShifted = (NurbsCurve)ncIn.Duplicate();
                if (seamShifted != null)
                {
                    Point3d ptTailStart = ncIn.PointAt(tNodes[sLast]);
                    Point3d ptHeadEnd = ncIn.PointAt(tNodes[e0]);
                    if (seamShifted.ChangeClosedCurveSeam(tNodes[e0]) &&
                        seamShifted.ClosestPoint(ptTailStart, out double tWrapStart) &&
                        seamShifted.PointAt(tWrapStart).DistanceTo(ptTailStart) <= 1e-5)
                    {
                        Curve candWrap = seamShifted.Trim(new Interval(tWrapStart, seamShifted.Domain.Max));
                        if (candWrap != null && candWrap.IsValid &&
                            candWrap.PointAtStart.DistanceTo(ptTailStart) <= 1e-4 &&
                            candWrap.PointAtEnd.DistanceTo(ptHeadEnd) <= 1e-4)
                        {
                            wrappedUnconvertedTail = candWrap;
                            coalescedBlocks.RemoveAt(0);
                        }
                        else
                        {
                            candWrap?.Dispose();
                        }
                    }
                    seamShifted.Dispose();
                }
            }

            List<Curve> finalSegments = new List<Curve>(coalescedBlocks.Count);
            List<double> tolsUsed = new List<double>();

            for (int bIdx = 0; bIdx < coalescedBlocks.Count; bIdx++)
            {
                var block = coalescedBlocks[bIdx];
                if (block.IsValid)
                {
                    finalSegments.Add(block.ConvertedCurve);
                    tolsUsed.Add(block.Dev);
                }
                else if (bIdx == coalescedBlocks.Count - 1 && wrappedUnconvertedTail != null)
                {
                    finalSegments.Add(wrappedUnconvertedTail);
                    wrappedUnconvertedTail = null;
                }
                else
                {
                    Curve fallback = ExtractUnconvertedFallback(
                        ncIn, tNodes, block.StartIdx, block.EndIdx, sourcePolySegments, polySegNodeBounds);
                    if (fallback != null)
                        finalSegments.Add(fallback);
                }
            }

            wrappedUnconvertedTail?.Dispose();
            DisposeAtomicSegments(atomicSegs, finalSegments);

            double maxDev = tolsUsed.Count > 0 ? tolsUsed.Max() : 0.0;
            return (finalSegments.ToArray(), maxDev);
        }

        private static bool TryMapPolySegmentBoundaries(
            NurbsCurve ncIn,
            double[] tNodes,
            Curve[] atomicSegs,
            IList<Curve> sourcePolySegments,
            out int[] segNodeBounds)
        {
            segNodeBounds = null;
            int segCount = sourcePolySegments.Count;
            if (segCount <= 1 || atomicSegs.Length < segCount)
                return false;

            double[] cumAtomLen = new double[atomicSegs.Length + 1];
            for (int i = 0; i < atomicSegs.Length; i++)
            {
                if (atomicSegs[i] == null) return false;
                cumAtomLen[i + 1] = cumAtomLen[i] + atomicSegs[i].GetLength();
            }

            double[] cumPolyLen = new double[segCount + 1];
            for (int m = 0; m < segCount; m++)
            {
                if (sourcePolySegments[m] == null) return false;
                cumPolyLen[m + 1] = cumPolyLen[m] + sourcePolySegments[m].GetLength();
            }

            var bounds = new int[segCount + 1];
            bounds[0] = 0;
            bounds[segCount] = atomicSegs.Length;

            for (int m = 1; m < segCount; m++)
            {
                int minIdx = bounds[m - 1] + 1;
                int maxIdx = atomicSegs.Length - (segCount - m);
                if (minIdx > maxIdx) return false;

                Point3d targetPt = sourcePolySegments[m].PointAtStart;
                double targetLen = cumPolyLen[m];

                int bestIdx = -1;
                double bestCost = double.MaxValue;

                for (int idx = minIdx; idx <= maxIdx; idx++)
                {
                    double ptDist = ncIn.PointAt(tNodes[idx]).DistanceTo(targetPt);
                    double lenDiff = Math.Abs(cumAtomLen[idx] - targetLen);
                    double cost = lenDiff + 16.0 * ptDist;
                    if (cost < bestCost)
                    {
                        bestCost = cost;
                        bestIdx = idx;
                    }
                }

                if (bestIdx < 0) return false;
                double matchPtDist = ncIn.PointAt(tNodes[bestIdx]).DistanceTo(targetPt);
                if (matchPtDist > 1e-2) return false;

                bounds[m] = bestIdx;
            }

            segNodeBounds = bounds;
            return true;
        }

        private static Curve ExtractUnconvertedFallback(
            NurbsCurve ncIn,
            double[] tNodes,
            int startIdx,
            int endIdx,
            IList<Curve> sourcePolySegments,
            int[] polySegNodeBounds)
        {
            if (sourcePolySegments != null && polySegNodeBounds != null)
            {
                for (int m = 0; m < sourcePolySegments.Count; m++)
                {
                    int b0 = polySegNodeBounds[m];
                    int b1 = polySegNodeBounds[m + 1];
                    if (startIdx >= b0 && endIdx <= b1)
                    {
                        Curve origSeg = sourcePolySegments[m];
                        if (startIdx == b0 && endIdx == b1)
                            return origSeg.DuplicateCurve();

                        Point3d pStart = ncIn.PointAt(tNodes[startIdx]);
                        Point3d pEnd = ncIn.PointAt(tNodes[endIdx]);
                        double tS = startIdx == b0 ? origSeg.Domain.Min : double.NaN;
                        double tE = endIdx == b1 ? origSeg.Domain.Max : double.NaN;

                        if (double.IsNaN(tS) && origSeg.ClosestPoint(pStart, out double cs)) tS = cs;
                        if (double.IsNaN(tE) && origSeg.ClosestPoint(pEnd, out double ce)) tE = ce;

                        if (!double.IsNaN(tS) && !double.IsNaN(tE) && tS < tE)
                        {
                            Curve trimmedOrig = origSeg.Trim(new Interval(tS, tE));
                            if (trimmedOrig != null && trimmedOrig.IsValid &&
                                trimmedOrig.PointAtStart.DistanceTo(pStart) <= 1e-4 &&
                                trimmedOrig.PointAtEnd.DistanceTo(pEnd) <= 1e-4)
                            {
                                return trimmedOrig;
                            }
                            trimmedOrig?.Dispose();
                        }
                        break;
                    }
                }
            }

            return ncIn.Trim(new Interval(tNodes[startIdx], tNodes[endIdx]));
        }

        private static void DisposeConvertedIfOwned(Curve cand, NurbsCurve ncIn, Curve[] atomicSegs)
        {
            if (cand == null || ReferenceEquals(cand, ncIn)) return;
            for (int i = 0; i < atomicSegs.Length; i++)
            {
                if (ReferenceEquals(cand, atomicSegs[i]))
                    return;
            }
            cand.Dispose();
        }

        private static void DisposeCurveArray(Curve[] curves, Curve ownerGuard)
        {
            if (curves == null) return;
            for (int i = 0; i < curves.Length; i++)
            {
                if (curves[i] != null && !ReferenceEquals(curves[i], ownerGuard))
                    curves[i].Dispose();
                curves[i] = null;
            }
        }

        private static void DisposeAtomicSegments(Curve[] atomicSegs, List<Curve> keptSegments)
        {
            for (int i = 0; i < atomicSegs.Length; i++)
            {
                if (atomicSegs[i] != null && (keptSegments == null || !keptSegments.Contains(atomicSegs[i])))
                    atomicSegs[i].Dispose();
            }
        }

        internal static bool IsHardKinkAtParameter(Curve crv, double t, double minKinkAngleDeg)
        {
            if (crv == null) return true;

            var vBelow = ContinuityUtils.GetContinuityVectorsAt(crv, t, CurveEvaluationSide.Below);
            var vAbove = ContinuityUtils.GetContinuityVectorsAt(crv, t, CurveEvaluationSide.Above);
            if (vBelow.Tangent.IsTiny() || vAbove.Tangent.IsTiny())
                return true;

            double angDeg = RhinoMath.ToDegrees(Vector3d.VectorAngle(vBelow.Tangent, vAbove.Tangent));
            return angDeg >= minKinkAngleDeg;
        }

        internal static bool IsHardKinkBetweenSegments(Curve prevSeg, Curve nextSeg, double minKinkAngleDeg)
        {
            if (prevSeg == null || nextSeg == null) return true;

            var vPrev = ContinuityUtils.GetContinuityVectorsAt(prevSeg, prevSeg.Domain.T1, CurveEvaluationSide.Below);
            var vNext = ContinuityUtils.GetContinuityVectorsAt(nextSeg, nextSeg.Domain.T0, CurveEvaluationSide.Above);
            if (vPrev.Tangent.IsTiny() || vNext.Tangent.IsTiny())
                return true;

            double angDeg = RhinoMath.ToDegrees(Vector3d.VectorAngle(vPrev.Tangent, vNext.Tangent));
            return angDeg >= minKinkAngleDeg;
        }

        internal static bool IsWithinDeviationTolerance(Curve original, Curve converted, double dev, bool tolByRatio, double tolRatio, double devTol)
        {
            if (tolByRatio)
            {
                double crvLength = converted.GetLength();
                double ratio = dev > 0.0 ? crvLength / dev : double.MaxValue;
                return ratio >= tolRatio;
            }
            else
            {
                return dev <= devTol;
            }
        }
    }
}
