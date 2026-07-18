using System;
using System.IO;
using System.Numerics;
using System.Text;

namespace WireCenterline
{
    /// <summary>
    /// Generates a synthetic wire point cloud for demonstration and unit testing.
    ///
    /// The wire path consists of:
    ///   - A straight section along X
    ///   - A 90° arc bending into Y
    ///   - A straight section along Y
    ///   - A 45° arc bending down
    ///   - A final straight section
    ///
    /// Each skeleton point is surrounded by a ring of noisy surface samples to
    /// simulate a real 3-D scanner point cloud of a cylindrical wire.
    /// </summary>
    public static class SyntheticWireGenerator
    {
        public static void Generate(
            string outputPath,
            float wireRadius   = 1.5f,
            int   ringPts      = 20,
            float noiseSigma   = 0.08f,
            int   seed         = 42)
        {
            var rng  = new Random(seed);
            var pts  = new System.Collections.Generic.List<Vector3>();

            void AddRing(Vector3 center, Vector3 axisDir)
            {
                var (u, v) = Frame(axisDir);
                for (int k = 0; k < ringPts; k++)
                {
                    float angle = (float)(2 * Math.PI * k / ringPts);
                    float nr    = wireRadius + (float)(rng.NextDouble() * 2 - 1) * noiseSigma;
                    pts.Add(center
                        + u * (nr * MathF.Cos(angle))
                        + v * (nr * MathF.Sin(angle)));
                }
                // Optionally add a small scatter on the end caps too
                for (int k = 0; k < 3; k++)
                {
                    float rx = (float)(rng.NextDouble() * 2 - 1) * wireRadius;
                    float ry = (float)(rng.NextDouble() * 2 - 1) * wireRadius;
                    float limit = MathF.Sqrt(rx*rx + ry*ry);
                    if (limit < wireRadius)
                        pts.Add(center + u * rx + v * ry);
                }
            }

            // ── Segment 1: straight line along +X, 0 → 10 ─────────────────
            int steps1 = 30;
            for (int i = 0; i <= steps1; i++)
            {
                float x = 10f * i / steps1;
                AddRing(new Vector3(x, 0, 0), Vector3.UnitX);
            }

            // ── Segment 2: 90° arc in XY-plane, center at (10, 5, 0) ──────
            float arcR2   = 5f;
            Vector3 arc2C = new(10, arcR2, 0);
            int steps2    = 24;
            for (int i = 0; i <= steps2; i++)
            {
                float angle = (float)(-Math.PI / 2 + Math.PI / 2 * i / steps2);
                float x     = arc2C.X + arcR2 * MathF.Cos(angle);
                float y     = arc2C.Y + arcR2 * MathF.Sin(angle);
                // Tangent direction
                float tx    = -MathF.Sin(angle);
                float ty    =  MathF.Cos(angle);
                AddRing(new Vector3(x, y, 0), Vector3.Normalize(new Vector3(tx, ty, 0)));
            }

            // ── Segment 3: straight line along +Y, 5 → 18 ─────────────────
            int steps3 = 30;
            for (int i = 1; i <= steps3; i++)
            {
                float y = arcR2 + 13f * i / steps3;
                AddRing(new Vector3(10 + arcR2, y, 0), Vector3.UnitY);
            }

            // ── Segment 4: 60° arc bending toward -Z ──────────────────────
            float arcR4    = 4f;
            float arc4EndY = arcR2 + 13f;
            Vector3 arc4C  = new(10 + arcR2, arc4EndY, -arcR4);
            int steps4     = 18;
            for (int i = 0; i <= steps4; i++)
            {
                float angle  = (float)(Math.PI / 2 - Math.PI / 3 * i / steps4);
                float y      = arc4C.Y + arcR4 * MathF.Cos(angle);
                float z      = arc4C.Z + arcR4 * MathF.Sin(angle);
                float ty     = -MathF.Sin(angle);
                float tz     =  MathF.Cos(angle);
                AddRing(new Vector3(arc4C.X, y, z), Vector3.Normalize(new Vector3(0, ty, tz)));
            }

            // ── Segment 5: straight line along -Z ─────────────────────────
            float finalY = arc4C.Y + arcR4 * MathF.Cos((float)(Math.PI/2 - Math.PI/3));
            float finalZ = arc4C.Z + arcR4 * MathF.Sin((float)(Math.PI/2 - Math.PI/3));
            int steps5   = 20;
            for (int i = 1; i <= steps5; i++)
            {
                float z = finalZ - 8f * i / steps5;
                AddRing(new Vector3(arc4C.X, finalY, z), -Vector3.UnitZ);
            }

            // ── Write ASCII PLY ───────────────────────────────────────────
            Console.WriteLine($"  Generated {pts.Count} synthetic surface points.");
            using var sw = new StreamWriter(outputPath, false, Encoding.ASCII);
            sw.WriteLine("ply");
            sw.WriteLine("format ascii 1.0");
            sw.WriteLine($"element vertex {pts.Count}");
            sw.WriteLine("property float x");
            sw.WriteLine("property float y");
            sw.WriteLine("property float z");
            sw.WriteLine("end_header");
            foreach (var p in pts)
                sw.WriteLine(FormattableString.Invariant($"{p.X:F6} {p.Y:F6} {p.Z:F6}"));
        }

        private static (Vector3 u, Vector3 v) Frame(Vector3 axis)
        {
            Vector3 up = MathF.Abs(axis.Y) < 0.9f ? Vector3.UnitY : Vector3.UnitX;
            var u = Vector3.Normalize(Vector3.Cross(axis, up));
            var v = Vector3.Cross(axis, u);
            return (u, v);
        }
    }
}
