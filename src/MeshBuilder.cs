using System;
using System.Collections.Generic;
using System.Numerics;

namespace WireCenterline
{
    /// <summary>
    /// Builds a triangular surface mesh from an unorganized point cloud
    /// representing a tubular wire shape.
    ///
    /// Strategy
    /// ────────
    /// 1. Estimate the wire's principal axis via PCA.
    /// 2. Project all points onto that axis and sort them into thin slabs.
    /// 3. Within each slab, find the convex hull of the cross-section (in 2-D).
    /// 4. Connect adjacent rings with triangles (quad-strip stitching).
    ///
    /// This avoids heavy Poisson reconstruction and keeps the code dependency-free.
    /// </summary>
    public static class MeshBuilder
    {
        public static TriangleMesh Build(Vector3[] points, int targetRings = 120)
        {
            if (points.Length < 6)
                throw new ArgumentException("Need at least 6 points to build a mesh.");

            // ── 1. PCA to find dominant axis ───────────────────────────────
            var (axis, origin) = PcaAxis(points);

            // ── 2. Project onto axis, determine range ──────────────────────
            float tMin = float.MaxValue, tMax = float.MinValue;
            foreach (var p in points)
            {
                float t = Vector3.Dot(p - origin, axis);
                if (t < tMin) tMin = t;
                if (t > tMax) tMax = t;
            }

            // ── 3. Assign points to rings (slabs) ─────────────────────────
            int rings = Math.Min(targetRings, points.Length / 4);
            rings = Math.Max(rings, 4);
            float step = (tMax - tMin) / rings;

            var buckets = new List<Vector3>[rings];
            for (int i = 0; i < rings; i++) buckets[i] = new List<Vector3>();

            // Build two perpendicular axes for the cross-section plane
            var (u, v) = BuildFrame(axis);

            foreach (var p in points)
            {
                float t = Vector3.Dot(p - origin, axis);
                int idx = (int)((t - tMin) / step);
                idx = Math.Clamp(idx, 0, rings - 1);
                buckets[idx].Add(p);
            }

            // ── 4. For each ring, compute hull-like ordered polygon ────────
            const int ringVerts = 16;   // vertices per cross-section ring
            var allVerts = new List<Vector3>();

            // ring[i] → first vertex index in allVerts
            int[] ringStart = new int[rings];

            Console.WriteLine($"  [DBG] axis={axis}, origin={origin}, tMin={tMin:F3}, tMax={tMax:F3}, rings={rings}");
            Console.WriteLine($"  [DBG] frame u={u}, v={v}");
            for (int ri = 0; ri < rings; ri++)
            {
                ringStart[ri] = allVerts.Count;
                float t = tMin + (ri + 0.5f) * step;

                Vector3 center;
                float radius;
                if (buckets[ri].Count == 0)
                {
                    // Interpolate from neighbours
                    center = origin + axis * t;
                    radius = EstimateRadius(points, center, axis);
                }
                else
                {
                    center = Centroid(buckets[ri]);
                    radius = EstimateRadius(buckets[ri], center, axis);
                }

                if (ri < 3) Console.WriteLine($"  [DBG] ring {ri}: center={center}, radius={radius}");
                // Emit a circle of vertices
                for (int k = 0; k < ringVerts; k++)
                {
                    float angle = (float)(2 * Math.PI * k / ringVerts);
                    Vector3 vert = center
                        + u * (radius * MathF.Cos(angle))
                        + v * (radius * MathF.Sin(angle));
                    allVerts.Add(vert);
                }
            }

            // ── 5. Stitch adjacent rings into triangles ────────────────────
            var tris = new List<int>();

            for (int ri = 0; ri < rings - 1; ri++)
            {
                int r0 = ringStart[ri];
                int r1 = ringStart[ri + 1];

                for (int k = 0; k < ringVerts; k++)
                {
                    int kn = (k + 1) % ringVerts;
                    int a = r0 + k,  b = r0 + kn;
                    int c = r1 + k,  d = r1 + kn;

                    // Two triangles per quad
                    tris.Add(a); tris.Add(c); tris.Add(b);
                    tris.Add(b); tris.Add(c); tris.Add(d);
                }
            }

            // ── 6. Cap ends ───────────────────────────────────────────────
            // Start cap
            Vector3 startCenter = Centroid(buckets[0].Count > 0 ? buckets[0] : new List<Vector3> { origin });
            int capIdx = allVerts.Count;
            allVerts.Add(startCenter);
            int r0Base = ringStart[0];
            for (int k = 0; k < ringVerts; k++)
            {
                int kn = (k + 1) % ringVerts;
                tris.Add(capIdx); tris.Add(r0Base + kn); tris.Add(r0Base + k);
            }

            // End cap
            int lastRing = rings - 1;
            Vector3 endCenter = Centroid(buckets[lastRing].Count > 0 ? buckets[lastRing] : new List<Vector3> { origin + axis * tMax });
            int endCapIdx = allVerts.Count;
            allVerts.Add(endCenter);
            int rEndBase = ringStart[lastRing];
            for (int k = 0; k < ringVerts; k++)
            {
                int kn = (k + 1) % ringVerts;
                tris.Add(endCapIdx); tris.Add(rEndBase + k); tris.Add(rEndBase + kn);
            }

            return new TriangleMesh(allVerts.ToArray(), tris.ToArray());
        }

        // ── Helpers ──────────────────────────────────────────────────────────

        private static (Vector3 axis, Vector3 centroid) PcaAxis(Vector3[] pts)
        {
            // Centroid
            Vector3 mean = Vector3.Zero;
            foreach (var p in pts) mean += p;
            mean /= pts.Length;
            Console.WriteLine($"  [DBG PCA] n={pts.Length}, mean={mean}");

            // 3×3 covariance (upper triangle)
            double cxx = 0, cxy = 0, cxz = 0, cyy = 0, cyz = 0, czz = 0;
            foreach (var p in pts)
            {
                var d = p - mean;
                cxx += d.X * d.X; cxy += d.X * d.Y; cxz += d.X * d.Z;
                cyy += d.Y * d.Y; cyz += d.Y * d.Z; czz += d.Z * d.Z;
            }
            int n = pts.Length;
            cxx /= n; cxy /= n; cxz /= n; cyy /= n; cyz /= n; czz /= n;

            // Power iteration for dominant eigenvector
            var v = Vector3.Normalize(new Vector3(1, 1, 1));
            for (int iter = 0; iter < 64; iter++)
            {
                var Mv = new Vector3(
                    (float)(cxx * v.X + cxy * v.Y + cxz * v.Z),
                    (float)(cxy * v.X + cyy * v.Y + cyz * v.Z),
                    (float)(cxz * v.X + cyz * v.Y + czz * v.Z));
                float len = Mv.Length();
                if (len < 1e-10f) break;
                v = Mv / len;
            }

            return (v, mean);
        }

        private static (Vector3 u, Vector3 v) BuildFrame(Vector3 axis)
        {
            // Pick a vector not parallel to axis
            Vector3 up   = MathF.Abs(axis.Y) < 0.9f ? Vector3.UnitY : Vector3.UnitX;
            Vector3 u    = Vector3.Normalize(Vector3.Cross(axis, up));
            Vector3 v    = Vector3.Cross(axis, u);
            return (u, v);
        }

        private static float EstimateRadius(IEnumerable<Vector3> pts, Vector3 center, Vector3 axis)
        {
            float maxR = 0f;
            int   cnt  = 0;
            float sum  = 0;
            foreach (var p in pts)
            {
                var d  = p - center;
                var pr = d - Vector3.Dot(d, axis) * axis;  // radial component
                float r = pr.Length();
                if (r > maxR) maxR = r;
                sum += r;
                cnt++;
            }
            if (cnt == 0) return 0.5f;
            // Use a blend of mean + max to avoid pinching
            return (sum / cnt) * 0.7f + maxR * 0.3f;
        }

        private static float EstimateRadius(Vector3[] pts, Vector3 center, Vector3 axis)
            => EstimateRadius((IEnumerable<Vector3>)pts, center, axis);

        private static Vector3 Centroid(IList<Vector3> pts)
        {
            if (pts.Count == 0) return Vector3.Zero;
            Vector3 s = Vector3.Zero;
            foreach (var p in pts) s += p;
            return s / pts.Count;
        }
    }
}
