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
            double minKinkAngleDeg = -1.0)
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
            for (int i = 0; i < atomicSegs.Length; i++)
            {
                if (atomicSegs[i] == null) continue;
                var eval = evaluator(atomicSegs[i]);
                isSegWithinTol[i] = (eval.Converted != null &&
                                     IsWithinDeviationTolerance(atomicSegs[i], eval.Converted, eval.Deviation, tolByRatio, tolRatio, devTol));
                if (eval.Converted != null && !ReferenceEquals(eval.Converted, atomicSegs[i]) && !ReferenceEquals(eval.Converted, ncIn))
                {
                    eval.Converted.Dispose();
                }
            }

            if (!isSegWithinTol.Contains(true))
            {
                for (int i = 0; i < atomicSegs.Length; i++)
                    atomicSegs[i]?.Dispose();
                return null;
            }

            List<Block> blocks = new List<Block>();
            int segIdx = 0;

            while (segIdx < atomicSegs.Length)
            {
                RhinoApp.Wait();

                if (!isSegWithinTol[segIdx] || atomicSegs[segIdx] == null)
                {
                    blocks.Add(new Block { StartIdx = segIdx, EndIdx = segIdx + 1, IsValid = false, ConvertedCurve = atomicSegs[segIdx], Dev = 0.0 });
                    segIdx++;
                    continue;
                }

                int j;
                Curve lastValidSeg = null;
                double lastValidDev = 0.0;

                for (j = segIdx; j < atomicSegs.Length; j++)
                {
                    if (j > segIdx && enforceMinKink && hasHardKinkBefore[j]) break;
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
                    // Fixed Indexing: Maps strictly to j without overflowing
                    blocks.Add(new Block { StartIdx = segIdx, EndIdx = j, IsValid = true, ConvertedCurve = lastValidSeg, Dev = lastValidDev });
                    segIdx = j;
                }
                else
                {
                    blocks.Add(new Block { StartIdx = segIdx, EndIdx = segIdx + 1, IsValid = false, ConvertedCurve = atomicSegs[segIdx], Dev = 0.0 });
                    segIdx++;
                }
            }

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
                            if (blocks[0].ConvertedCurve != null && !ReferenceEquals(blocks[0].ConvertedCurve, ncIn))
                                blocks[0].ConvertedCurve.Dispose();
                            if (blocks[blocks.Count - 1].ConvertedCurve != null && !ReferenceEquals(blocks[blocks.Count - 1].ConvertedCurve, ncIn))
                                blocks[blocks.Count - 1].ConvertedCurve.Dispose();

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

            List<Curve> finalSegments = new List<Curve>();
            List<double> tolsUsed = new List<double>();

            foreach (var block in blocks)
            {
                // Final Threshold Checks applied ONLY to the fully assembled segments
                bool accept = block.IsValid && block.ConvertedCurve != null && block.ConvertedCurve.GetLength() >= minNewCrvLen;

                if (accept && arcBulgeTol > 0.0 && block.ConvertedCurve is ArcCurve arc)
                {
                    double sagitta = arc.Radius * (1.0 - Math.Cos(arc.AngleRadians / 2.0));
                    if (sagitta < arcBulgeTol) accept = false;
                }

                if (accept)
                {
                    finalSegments.Add(block.ConvertedCurve);
                    tolsUsed.Add(block.Dev);
                }
                else
                {
                    if (block.IsValid && block.ConvertedCurve != null && !ReferenceEquals(block.ConvertedCurve, ncIn))
                    {
                        bool isAtomicRef = false;
                        for (int i = 0; i < atomicSegs.Length; i++)
                        {
                            if (ReferenceEquals(block.ConvertedCurve, atomicSegs[i]))
                            {
                                isAtomicRef = true;
                                break;
                            }
                        }
                        if (!isAtomicRef)
                            block.ConvertedCurve.Dispose();
                    }

                    Curve fallback = null;
                    if (block.StartIdx > block.EndIdx) // Wrapped across the closed seam
                    {
                        Curve p1 = ncIn.Trim(new Interval(tNodes[block.StartIdx], tNodes[tNodes.Length - 1]));
                        Curve p2 = ncIn.Trim(new Interval(tNodes[0], tNodes[block.EndIdx]));
                        var joinedFallback = (p1 != null && p2 != null) ? Curve.JoinCurves(new[] { p1, p2 }) : null;
                        if (joinedFallback != null && joinedFallback.Length > 0)
                        {
                            fallback = joinedFallback[0];
                            for (int k = 1; k < joinedFallback.Length; k++)
                                joinedFallback[k]?.Dispose();
                            p1?.Dispose();
                            p2?.Dispose();
                        }
                        else
                        {
                            fallback = p1;
                            p2?.Dispose();
                        }
                    }
                    else
                    {
                        fallback = ncIn.Trim(new Interval(tNodes[block.StartIdx], tNodes[block.EndIdx]));
                    }

                    if (fallback != null) finalSegments.Add(fallback);
                }
            }

            for (int i = 0; i < atomicSegs.Length; i++)
            {
                if (atomicSegs[i] != null && !finalSegments.Contains(atomicSegs[i]))
                    atomicSegs[i].Dispose();
            }

            double maxDev = tolsUsed.Count > 0 ? tolsUsed.Max() : 0.0;
            return (finalSegments.ToArray(), maxDev);
        }

        private static bool IsHardKinkAtParameter(Curve crv, double t, double minKinkAngleDeg)
        {
            if (crv == null) return true;

            var vBelow = ContinuityUtils.GetContinuityVectorsAt(crv, t, CurveEvaluationSide.Below);
            var vAbove = ContinuityUtils.GetContinuityVectorsAt(crv, t, CurveEvaluationSide.Above);
            if (vBelow.Tangent.IsTiny() || vAbove.Tangent.IsTiny())
                return true;

            double angDeg = RhinoMath.ToDegrees(Vector3d.VectorAngle(vBelow.Tangent, vAbove.Tangent));
            return angDeg >= minKinkAngleDeg;
        }

        private static bool IsHardKinkBetweenSegments(Curve prevSeg, Curve nextSeg, double minKinkAngleDeg)
        {
            if (prevSeg == null || nextSeg == null) return true;

            var vPrev = ContinuityUtils.GetContinuityVectorsAt(prevSeg, prevSeg.Domain.T1, CurveEvaluationSide.Below);
            var vNext = ContinuityUtils.GetContinuityVectorsAt(nextSeg, nextSeg.Domain.T0, CurveEvaluationSide.Above);
            if (vPrev.Tangent.IsTiny() || vNext.Tangent.IsTiny())
                return true;

            double angDeg = RhinoMath.ToDegrees(Vector3d.VectorAngle(vPrev.Tangent, vNext.Tangent));
            return angDeg >= minKinkAngleDeg;
        }

        private static bool IsWithinDeviationTolerance(Curve original, Curve converted, double dev, bool tolByRatio, double tolRatio, double devTol)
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
