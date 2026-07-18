using System;
using System.Collections.Generic;
using System.Numerics;

namespace WireCenterline
{
    /// <summary>
    /// Extracts the wire centerline from a triangular mesh.
    ///
    /// Algorithm
    /// ─────────
    /// 1. Find the mesh's principal axis using face-area-weighted PCA.
    /// 2. Slice the mesh with equally-spaced planes perpendicular to that axis.
    /// 3. For each slice, collect face centroids whose midpoint lies in the slab,
    ///    then compute a weighted centroid (weighted by face area).
    /// 4. Smooth the resulting sequence of 3-D points with a Gaussian kernel.
    /// 5. Return the ordered centerline points and estimated local wire radius.
    /// </summary>
    public class Centerline
    {
        public Vector3[] Points  { get; }   // ordered centerline samples
        public float[]   Radii   { get; }   // estimated cross-section radius per point
        public Vector3   Axis    { get; }   // dominant axis direction

        public Centerline(Vector3[] pts, float[] radii, Vector3 axis)
        {
            Points = pts;
            Radii  = radii;
            Axis   = axis;
        }
    }

    public static class CenterlineExtractor
    {
        public static Centerline Extract(TriangleMesh mesh, int numSlices = 200)
        {
            // ── 1. Compute per-face areas and centroids ─────────────────────
            int nFaces = mesh.TriangleCount;
            var faceCentroids = new Vector3[nFaces];
            var faceAreas     = new float[nFaces];

            for (int i = 0; i < nFaces; i++)
            {
                var a = mesh.Vertices[mesh.Triangles[i * 3    ]];
                var b = mesh.Vertices[mesh.Triangles[i * 3 + 1]];
                var c = mesh.Vertices[mesh.Triangles[i * 3 + 2]];
                faceCentroids[i] = (a + b + c) / 3f;
                faceAreas[i]     = Vector3.Cross(b - a, c - a).Length() * 0.5f;
            }

            // ── 2. PCA on face centroids (area-weighted) ───────────────────
            var (axis, meshCenter) = WeightedPca(faceCentroids, faceAreas);

            // Project centroids onto axis
            float tMin = float.MaxValue, tMax = float.MinValue;
            var tValues = new float[nFaces];
            for (int i = 0; i < nFaces; i++)
            {
                float t = Vector3.Dot(faceCentroids[i] - meshCenter, axis);
                tValues[i] = t;
                if (t < tMin) tMin = t;
                if (t > tMax) tMax = t;
            }

            // ── 3. Slice and compute weighted centroids ─────────────────────
            float range  = tMax - tMin;
            float slabW  = range / numSlices;
            float overlap = slabW * 0.5f;   // overlap slabs for smoother result

            var rawPoints = new Vector3[numSlices];
            var rawRadii  = new float[numSlices];
            var valid     = new bool[numSlices];

            for (int si = 0; si < numSlices; si++)
            {
                float tCenter = tMin + (si + 0.5f) * slabW;
                float tLo     = tCenter - overlap;
                float tHi     = tCenter + overlap;

                Vector3 weightedSum = Vector3.Zero;
                float   totalWeight = 0f;
                float   sumR2       = 0f;
                int     cnt         = 0;

                for (int fi = 0; fi < nFaces; fi++)
                {
                    if (tValues[fi] < tLo || tValues[fi] > tHi) continue;

                    float w = faceAreas[fi];
                    weightedSum += faceCentroids[fi] * w;
                    totalWeight  += w;

                    // Radial distance from the axis line for radius estimate
                    var d  = faceCentroids[fi] - (meshCenter + axis * tValues[fi]);
                    var pr = d - Vector3.Dot(d, axis) * axis;
                    sumR2 += pr.LengthSquared() * w;
                    cnt++;
                }

                if (totalWeight > 0f)
                {
                    rawPoints[si] = weightedSum / totalWeight;
                    rawRadii[si]  = MathF.Sqrt(sumR2 / totalWeight);
                    valid[si]     = true;
                }
                else
                {
                    // Fallback: axis point
                    rawPoints[si] = meshCenter + axis * tCenter;
                    rawRadii[si]  = 1f;
                    valid[si]     = false;
                }
            }

            // Fill gaps by linear interpolation
            FillGaps(rawPoints, rawRadii, valid);

            // ── 4. Smooth with Gaussian kernel ─────────────────────────────
            var smoothPts   = GaussianSmooth(rawPoints, sigma: 3.0);
            var smoothRadii = GaussianSmooth1D(rawRadii, sigma: 3.0);

            // ── 5. Trim flat degenerate ends (cap artifacts) ───────────────
            var (trimPts, trimRadii) = TrimEnds(smoothPts, smoothRadii, trimFraction: 0.02f);

            return new Centerline(trimPts, trimRadii, axis);
        }

        // ── Helpers ───────────────────────────────────────────────────────────

        private static (Vector3 axis, Vector3 centroid) WeightedPca(Vector3[] pts, float[] weights)
        {
            double wTotal = 0;
            Vector3 mean = Vector3.Zero;
            for (int i = 0; i < pts.Length; i++) { mean += pts[i] * weights[i]; wTotal += weights[i]; }
            mean /= (float)wTotal;

            double cxx=0,cxy=0,cxz=0,cyy=0,cyz=0,czz=0;
            for (int i = 0; i < pts.Length; i++)
            {
                var d = pts[i] - mean;
                double w = weights[i];
                cxx+=w*d.X*d.X; cxy+=w*d.X*d.Y; cxz+=w*d.X*d.Z;
                cyy+=w*d.Y*d.Y; cyz+=w*d.Y*d.Z; czz+=w*d.Z*d.Z;
            }
            cxx/=wTotal; cxy/=wTotal; cxz/=wTotal;
            cyy/=wTotal; cyz/=wTotal; czz/=wTotal;

            // Power iteration
            var v = Vector3.Normalize(new Vector3(1,1,1));
            for (int iter = 0; iter < 64; iter++)
            {
                var Mv = new Vector3(
                    (float)(cxx*v.X + cxy*v.Y + cxz*v.Z),
                    (float)(cxy*v.X + cyy*v.Y + cyz*v.Z),
                    (float)(cxz*v.X + cyz*v.Y + czz*v.Z));
                float len = Mv.Length();
                if (len < 1e-10f) break;
                v = Mv / len;
            }
            return (v, mean);
        }

        private static void FillGaps(Vector3[] pts, float[] radii, bool[] valid)
        {
            int n = pts.Length;
            // Forward fill first
            for (int i = 1; i < n; i++)
                if (!valid[i] && valid[i-1]) { pts[i] = pts[i-1]; radii[i] = radii[i-1]; valid[i] = true; }
            // Backward fill
            for (int i = n-2; i >= 0; i--)
                if (!valid[i] && valid[i+1]) { pts[i] = pts[i+1]; radii[i] = radii[i+1]; valid[i] = true; }
        }

        private static Vector3[] GaussianSmooth(Vector3[] pts, double sigma)
        {
            int n    = pts.Length;
            int half = (int)(sigma * 3);
            double[] kernel = MakeGaussianKernel(sigma, half);
            var result = new Vector3[n];

            for (int i = 0; i < n; i++)
            {
                Vector3 sum = Vector3.Zero;
                double  w   = 0;
                for (int k = -half; k <= half; k++)
                {
                    int j = Math.Clamp(i + k, 0, n - 1);
                    double kw = kernel[k + half];
                    sum += pts[j] * (float)kw;
                    w   += kw;
                }
                result[i] = sum / (float)w;
            }
            return result;
        }

        private static float[] GaussianSmooth1D(float[] vals, double sigma)
        {
            int n    = vals.Length;
            int half = (int)(sigma * 3);
            double[] kernel = MakeGaussianKernel(sigma, half);
            var result = new float[n];

            for (int i = 0; i < n; i++)
            {
                double sum = 0, w = 0;
                for (int k = -half; k <= half; k++)
                {
                    int j = Math.Clamp(i + k, 0, n - 1);
                    double kw = kernel[k + half];
                    sum += vals[j] * kw;
                    w   += kw;
                }
                result[i] = (float)(sum / w);
            }
            return result;
        }

        private static double[] MakeGaussianKernel(double sigma, int half)
        {
            var k = new double[2 * half + 1];
            for (int i = 0; i <= 2 * half; i++)
            {
                double x = i - half;
                k[i] = Math.Exp(-0.5 * x * x / (sigma * sigma));
            }
            return k;
        }

        private static (Vector3[] pts, float[] radii) TrimEnds(Vector3[] pts, float[] radii, float trimFraction)
        {
            int trim = Math.Max(1, (int)(pts.Length * trimFraction));
            int start = trim, end = pts.Length - trim;
            if (end <= start) return (pts, radii);

            int len = end - start;
            var newPts   = new Vector3[len];
            var newRadii = new float[len];
            Array.Copy(pts,   start, newPts,   0, len);
            Array.Copy(radii, start, newRadii, 0, len);
            return (newPts, newRadii);
        }
    }
}
