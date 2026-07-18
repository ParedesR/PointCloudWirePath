using System;
using System.Globalization;
using System.IO;
using System.Text;

namespace WireCenterline
{
    public static class CenterlineIO
    {
        /// <summary>
        /// Saves two CSV sections:
        ///   [CENTERLINE_POINTS] — ordered 3-D sample points + estimated radius
        ///   [SEGMENTS]          — fitted line/arc segment parameters
        /// </summary>
        public static void SaveCsv(Centerline cl, PathSegment[] segments, string path)
        {
            using var sw = new StreamWriter(path, false, Encoding.UTF8);

            // ── Points ────────────────────────────────────────────────────────
            sw.WriteLine("[CENTERLINE_POINTS]");
            sw.WriteLine("index,x,y,z,radius");

            for (int i = 0; i < cl.Points.Length; i++)
            {
                var p = cl.Points[i];
                sw.WriteLine(FormattableString.Invariant(
                    $"{i},{p.X:F6},{p.Y:F6},{p.Z:F6},{cl.Radii[i]:F6}"));
            }

            sw.WriteLine();

            // ── Segments ──────────────────────────────────────────────────────
            sw.WriteLine("[SEGMENTS]");
            sw.WriteLine("seg_index,kind,start_x,start_y,start_z,end_x,end_y,end_z," +
                         "length,rms_residual," +
                         "dir_or_normal_x,dir_or_normal_y,dir_or_normal_z," +
                         "arc_center_x,arc_center_y,arc_center_z," +
                         "arc_radius,arc_angle_deg," +
                         "pt_idx_start,pt_idx_end");

            for (int i = 0; i < segments.Length; i++)
            {
                var s = segments[i];
                var dn = s.Kind == SegmentKind.Line ? s.Direction : s.ArcNormal;

                var ic = CultureInfo.InvariantCulture;
                sw.WriteLine(string.Join(",",
                    i, s.Kind,
                    s.Start.X.ToString("F6", ic), s.Start.Y.ToString("F6", ic), s.Start.Z.ToString("F6", ic),
                    s.End.X.ToString("F6", ic),   s.End.Y.ToString("F6", ic),   s.End.Z.ToString("F6", ic),
                    s.Length.ToString("F6", ic),  s.RmsResidual.ToString("F6", ic),
                    dn.X.ToString("F6", ic), dn.Y.ToString("F6", ic), dn.Z.ToString("F6", ic),
                    s.ArcCenter.X.ToString("F6", ic), s.ArcCenter.Y.ToString("F6", ic), s.ArcCenter.Z.ToString("F6", ic),
                    s.ArcRadius.ToString("F6", ic), s.ArcAngleDeg.ToString("F3", ic),
                    s.IdxStart, s.IdxEnd));
            }
        }
    }
}
