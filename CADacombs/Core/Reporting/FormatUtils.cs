using System;
using System.Globalization;

namespace CADacombs.Core.Reporting
{
    public static class FormatUtils
    {
        /// <summary>
        /// Formats distance values for command reports.
        /// </summary>
        public static string FormatForReport(double dist, int prec)
        {
            if (double.IsNaN(dist)) return "NaN";
            if (double.IsInfinity(dist)) return dist > 0 ? "Infinity" : "-Infinity";

            prec = Math.Max(0, Math.Min(15, prec));

            if (dist == 0.0) return "0";
            // Format exact zero (including -0.0) with full fixed-point precision (e.g., "0.0000" for prec = 4).
            // if (dist == 0.0) return 0.0.ToString($"F{prec}", CultureInfo.InvariantCulture);

            double abs = Math.Abs(dist);

            // Switch to scientific notation when fixed-point would show < 2 significant digits (for prec >= 2),
            // or when magnitude is too large for readable fixed-point output.
            double minThreshold = prec >= 2 ? Math.Pow(10.0, -(prec - 1)) : Math.Pow(10.0, -prec);
            if (abs < minThreshold || abs >= 1e12)
            {
                return dist.ToString("0.0e0", CultureInfo.InvariantCulture);
            }

            double rounded = Math.Round(dist, prec, MidpointRounding.AwayFromZero);
            return rounded.ToString($"F{prec}", CultureInfo.InvariantCulture);
        }

        /// <summary>
        /// Formats tolerance values for UI TextBoxes (max 15 significant digits, drops trailing zeros, uses scientific notation for microscopic numbers).
        /// </summary>
        public static string FormatForInput(double val, int prec)
        {
            if (double.IsNaN(val)) return "NaN";
            if (double.IsInfinity(val)) return val > 0 ? "Infinity" : "-Infinity";
            if (val == 0.0) return "0";

            prec = Math.Max(0, Math.Min(15, prec));

            double threshold = Math.Pow(10.0, -prec);
            if (Math.Abs(val) < threshold) return val.ToString("0.0e0", CultureInfo.InvariantCulture);

            return val.ToString("0.###############", CultureInfo.InvariantCulture);
        }
    }
}