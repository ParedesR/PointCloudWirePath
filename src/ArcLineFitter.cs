using System;
using System.Collections.Generic;
using System.Numerics;
using System.Text;

namespace WireCenterline
{
    // ── Segment types ─────────────────────────────────────────────────────────

    public enum SegmentKind { Line, Arc }

    public class PathSegment
    {
        public SegmentKind Kind    { get; }
        public Vector3     Start   { get; }
        public Vector3     End     { get; }
        public float       Length  { get; }

        // Arc-specific
        public Vector3 ArcCenter    { get; }
        public float   ArcRadius    { get; }
        public float   ArcAngleDeg  { get; }   // subtended angle
        public Vector3 ArcNormal    { get; }   // plane normal

        // Line-specific
        public Vector3 Direction { get; }

        // Residual (fit quality)
        public float RmsResidual { get; }

        // Children (index range into centerline.Points)
        public int IdxStart { get; }
        public int IdxEnd   { get; }

        // Line segment
        public PathSegment(Vector3 start, Vector3 end, Vector3 dir, float len,
                           float rms, int iStart, int iEnd)
        {
            Kind       = SegmentKind.Line;
            Start      = start; End = end; Direction = dir;
            Length     = len;   RmsResidual = rms;
            IdxStart   = iStart; IdxEnd = iEnd;
        }

        // Arc segment
        public PathSegment(Vector3 start, Vector3 end, Vector3 center,
                           float radius, float angleDeg, Vector3 normal,
                           float arcLen, float rms, int iStart, int iEnd)
        {
            Kind         = SegmentKind.Arc;
            Start        = start; End = end;
            ArcCenter    = center; ArcRadius = radius;
            ArcAngleDeg  = angleDeg; ArcNormal = normal;
            Length       = arcLen;  RmsResidual = rms;
            IdxStart     = iStart; IdxEnd = iEnd;
        }

        public override string ToString()
        {
            if (Kind == SegmentKind.Line)
                return $"LINE  len={Length:F3}  dir=({Direction.X:F3},{Direction.Y:F3},{Direction.Z:F3})  rms={RmsResidual:F4}  pts[{IdxStart}..{IdxEnd}]";

            return $"ARC   len={Length:F3}  R={ArcRadius:F3}  angle={ArcAngleDeg:F1}°  " +
                   $"center=({ArcCenter.X:F3},{ArcCenter.Y:F3},{ArcCenter.Z:F3})  rms={RmsResidual:F4}  pts[{IdxStart}..{IdxEnd}]";
        }
    }

    /// <summary>
    /// Greedily segments the centerline into line and arc primitives.
    ///
    /// Algorithm
    /// ─────────
    /// For each candidate window of centerline points:
    ///   a) Try to fit a 3-D line (via PCA on the window).
    ///   b) Try to fit a 3-D circular arc (project onto best-fit plane, then
    ///      fit a circle to the 2-D projections using algebraic least-squares).
    ///   c) Accept whichever has the lower RMS residual and satisfies the
    ///      tolerance threshold.
    ///
    /// After a segment is accepted the window advances past it and a new one begins.
    /// </summary>
    public static class ArcLineFitter
    {
        public static PathSegment[] Fit(
            Vector3[] pts,
            float lineTol   = -1f,   // auto
            float arcTol    = -1f,   // auto
            int   minWindow = 5,
            int   maxWindow = 80)
        {
            if (pts.Length < 2) return Array.Empty<PathSegment>();

            // Auto-compute tolerances from point spacing
            if (lineTol < 0 || arcTol < 0)
            {
                float totalLen = 0;
                for (int k = 1; k < pts.Length; k++)
                    totalLen += Vector3.Distance(pts[k], pts[k-1]);
                float avgSpacing = totalLen / (pts.Length - 1);
                if (lineTol < 0) lineTol = avgSpacing * 0.5f;
                if (arcTol  < 0) arcTol  = avgSpacing * 0.6f;
            }

            var segments = new List<PathSegment>();
            int i = 0;

            while (i < pts.Length - 1)
            {
                // Grow a window from i, trying to extend as far as possible
                // while either a line or arc fit remains within tolerance.
                int   bestEnd    = i + Math.Min(minWindow, pts.Length - 1 - i);
                bool  bestIsLine = true;
                float bestRms    = float.MaxValue;

                int   end = i + minWindow;
                while (end < pts.Length)
                {
                    var window = new ArraySegment<Vector3>(pts, i, end - i + 1);

                    (float lineRms, Vector3 lDir) = FitLine(window);
                    (float arcRms, CircleArc3D arc) = FitArc(window);

                    bool lineOk = lineRms <= lineTol;
                    bool arcOk  = arcRms  <= arcTol;

                    if (!lineOk && !arcOk) break;  // can't extend further

                    // Choose the better of the two
                    if (lineOk && (!arcOk || lineRms <= arcRms))
                    {
                        bestEnd    = end;
                        bestIsLine = true;
                        bestRms    = lineRms;
                    }
                    else if (arcOk)
                    {
                        bestEnd    = end;
                        bestIsLine = false;
                        bestRms    = arcRms;
                    }

                    end++;
                    if (end - i > maxWindow) break;
                }

                // Clamp
                bestEnd = Math.Min(bestEnd, pts.Length - 1);

                var seg = new ArraySegment<Vector3>(pts, i, bestEnd - i + 1);

                if (bestIsLine)
                {
                    (_, Vector3 dir) = FitLine(seg);
                    float len = Vector3.Distance(pts[i], pts[bestEnd]);
                    segments.Add(new PathSegment(pts[i], pts[bestEnd], dir, len, bestRms, i, bestEnd));
                }
                else
                {
                    (_, CircleArc3D arc) = FitArc(seg);
                    float arcLen = arc.Radius * Math.Abs(arc.AngleRad);
                    segments.Add(new PathSegment(pts[i], pts[bestEnd],
                                                 arc.Center, arc.Radius,
                                                 arc.AngleRad * (180f / MathF.PI),
                                                 arc.Normal, arcLen, bestRms, i, bestEnd));
                }

                i = bestEnd;
                if (i >= pts.Length - 1) break;
            }

            return segments.ToArray();
        }

        // ── Line fit ──────────────────────────────────────────────────────────

        /// <summary>Fits a 3-D line via PCA. Returns (RMS residual, unit direction).</summary>
        private static (float rms, Vector3 dir) FitLine(ArraySegment<Vector3> pts)
        {
            if (pts.Count < 2) return (0f, Vector3.UnitX);

            // Centroid
            Vector3 mean = Vector3.Zero;
            foreach (var p in pts) mean += p;
            mean /= pts.Count;

            // Covariance (power iteration for first eigenvector)
            double cxx=0,cxy=0,cxz=0,cyy=0,cyz=0,czz=0;
            foreach (var p in pts)
            {
                var d = p - mean;
                cxx+=d.X*d.X; cxy+=d.X*d.Y; cxz+=d.X*d.Z;
                cyy+=d.Y*d.Y; cyz+=d.Y*d.Z; czz+=d.Z*d.Z;
            }
            int n = pts.Count;
            cxx/=n; cxy/=n; cxz/=n; cyy/=n; cyz/=n; czz/=n;

            var v = Vector3.Normalize(new Vector3(1,1,1));
            for (int iter = 0; iter < 32; iter++)
            {
                var Mv = new Vector3(
                    (float)(cxx*v.X + cxy*v.Y + cxz*v.Z),
                    (float)(cxy*v.X + cyy*v.Y + cyz*v.Z),
                    (float)(cxz*v.X + cyz*v.Y + czz*v.Z));
                float len = Mv.Length();
                if (len < 1e-10f) break;
                v = Mv / len;
            }

            // RMS of perpendicular distances
            double sumSq = 0;
            foreach (var p in pts)
            {
                var d  = p - mean;
                var pr = d - Vector3.Dot(d, v) * v;
                sumSq += pr.LengthSquared();
            }
            float rms = (float)Math.Sqrt(sumSq / n);
            return (rms, v);
        }

        // ── Arc fit ───────────────────────────────────────────────────────────

        private struct CircleArc3D
        {
            public Vector3 Center;
            public float   Radius;
            public float   AngleRad;   // subtended angle (signed)
            public Vector3 Normal;     // plane normal
        }

        /// <summary>
        /// Fits a 3-D circular arc to a set of points.
        /// 1) Project onto the best-fit plane (PCA, smallest eigenvector).
        /// 2) Fit a 2-D circle via algebraic least-squares (Coope's method).
        /// 3) Compute the subtended angle and lift back to 3-D.
        /// Returns (RMS residual, arc description).
        /// </summary>
        private static (float rms, CircleArc3D arc) FitArc(ArraySegment<Vector3> pts)
        {
            if (pts.Count < 3) return (float.MaxValue, default);

            // ── Best-fit plane via full 3×3 eigen-decomp (Jacobi) ─────────
            Vector3 mean = Vector3.Zero;
            foreach (var p in pts) mean += p;
            mean /= pts.Count;

            double[,] C = new double[3, 3];
            foreach (var p in pts)
            {
                double dx = p.X - mean.X, dy = p.Y - mean.Y, dz = p.Z - mean.Z;
                C[0,0]+=dx*dx; C[0,1]+=dx*dy; C[0,2]+=dx*dz;
                C[1,1]+=dy*dy; C[1,2]+=dy*dz;
                C[2,2]+=dz*dz;
            }
            C[1,0]=C[0,1]; C[2,0]=C[0,2]; C[2,1]=C[1,2];

            JacobiEigen3x3(C, out double[] eigenVals, out double[,] eigenVecs);

            // Smallest eigenvalue → plane normal
            int minIdx = eigenVals[0] < eigenVals[1]
                ? (eigenVals[0] < eigenVals[2] ? 0 : 2)
                : (eigenVals[1] < eigenVals[2] ? 1 : 2);
            var normal = Vector3.Normalize(new Vector3(
                (float)eigenVecs[0, minIdx],
                (float)eigenVecs[1, minIdx],
                (float)eigenVecs[2, minIdx]));

            // Two in-plane axes
            var (eu, ev) = BuildFrame(normal);

            // Project points onto 2-D
            int n = pts.Count;
            var px = new float[n]; var py = new float[n];
            for (int i = 0; i < n; i++)
            {
                var d = pts.Array![pts.Offset + i] - mean;
                px[i] = Vector3.Dot(d, eu);
                py[i] = Vector3.Dot(d, ev);
            }

            // ── Algebraic circle fit (Coope / Pratt-style) ─────────────────
            // Minimise Σ (x²+y² + Dx + Ey + F)²  →  linear system
            // Rewrite as: minimize |B c - z|  where c=(D,E,F), z = -(x²+y²)
            // Normal equations: BᵀB c = Bᵀz
            double sxx=0,sxy=0,sxz=0,syy=0,syz=0,szz=0,sx=0,sy=0,sz=0;
            // z_j = x_j²+y_j²
            for (int j = 0; j < n; j++)
            {
                double x=px[j], y=py[j], z=x*x+y*y;
                sx+=x; sy+=y; sz+=z;
                sxx+=x*x; sxy+=x*y; sxz+=x*z;
                syy+=y*y; syz+=y*z; szz+=z*z;
            }
            // 3x3 normal equation:  [sxx sxy sx]   [D]   [-sxz]
            //                       [sxy syy sy] * [E] = [-syz]
            //                       [sx  sy  n ]   [F]   [-sz ]
            double[,] M = { {sxx,sxy,sx}, {sxy,syy,sy}, {sx,sy,n} };
            double[] rhs = { -sxz, -syz, -sz };
            if (!Solve3x3(M, rhs, out double D, out double E, out double F))
                return (float.MaxValue, default);

            float cx2d = (float)(-D * 0.5);
            float cy2d = (float)(-E * 0.5);
            float r    = (float)Math.Sqrt(cx2d * cx2d + cy2d * cy2d - F);
            if (r < 1e-5f || float.IsNaN(r)) return (float.MaxValue, default);

            // Circle center in 3-D
            Vector3 center3d = mean + eu * cx2d + ev * cy2d;

            // ── RMS residual ───────────────────────────────────────────────
            double sumSq = 0;
            for (int j = 0; j < n; j++)
            {
                double dx = px[j] - cx2d, dy = py[j] - cy2d;
                double res = Math.Sqrt(dx*dx + dy*dy) - r;
                sumSq += res * res;
            }
            float rms = (float)Math.Sqrt(sumSq / n);

            // ── Subtended angle ────────────────────────────────────────────
            var startV = new Vector2(px[0] - cx2d, py[0] - cy2d);
            var endV   = new Vector2(px[n-1] - cx2d, py[n-1] - cy2d);
            float angle = MathF.Atan2(
                startV.X * endV.Y - startV.Y * endV.X,   // cross
                startV.X * endV.X + startV.Y * endV.Y);  // dot

            var arc = new CircleArc3D
            {
                Center   = center3d,
                Radius   = r,
                AngleRad = angle,
                Normal   = normal
            };
            return (rms, arc);
        }

        // ── Math helpers ──────────────────────────────────────────────────────

        private static (Vector3 u, Vector3 v) BuildFrame(Vector3 n)
        {
            Vector3 up = MathF.Abs(n.Y) < 0.9f ? Vector3.UnitY : Vector3.UnitX;
            Vector3 u  = Vector3.Normalize(Vector3.Cross(n, up));
            Vector3 v  = Vector3.Cross(n, u);
            return (u, v);
        }

        /// <summary>3×3 Jacobi eigenvalue decomposition (symmetric matrix).</summary>
        private static void JacobiEigen3x3(double[,] A, out double[] vals, out double[,] vecs)
        {
            // Make a working copy
            var a = (double[,])A.Clone();
            vecs = new double[3, 3] { {1,0,0},{0,1,0},{0,0,1} };
            // Sanitize: replace NaN/Inf with 0
            for (int ri = 0; ri < 3; ri++)
                for (int ci2 = 0; ci2 < 3; ci2++)
                    if (!double.IsFinite(a[ri, ci2])) a[ri, ci2] = 0;

            for (int iter = 0; iter < 50; iter++)
            {
                // Find largest off-diagonal
                int p = 0, q = 1;
                double aMax = Math.Abs(a[0, 1]);
                if (Math.Abs(a[0, 2]) > aMax) { p = 0; q = 2; aMax = Math.Abs(a[0, 2]); }
                if (Math.Abs(a[1, 2]) > aMax) { p = 1; q = 2; }

                if (Math.Abs(a[p, q]) < 1e-14) break;

                double theta = (a[q,q] - a[p,p]) / (2.0 * a[p, q]);
                double t     = Math.Sign(theta) / (Math.Abs(theta) + Math.Sqrt(theta*theta + 1));
                double c     = 1.0 / Math.Sqrt(1 + t*t);
                double s     = t * c;

                // Apply rotation
                double app = a[p,p], aqq = a[q,q], apq = a[p,q];
                a[p,p] = app - t * apq;
                a[q,q] = aqq + t * apq;
                a[p,q] = a[q,p] = 0;
                for (int r = 0; r < 3; r++)
                {
                    if (r == p || r == q) continue;
                    double arp = a[r, p], arq = a[r, q];
                    a[r, p] = a[p, r] = c * arp - s * arq;
                    a[r, q] = a[q, r] = s * arp + c * arq;
                }
                for (int r = 0; r < 3; r++)
                {
                    double vrp = vecs[r, p], vrq = vecs[r, q];
                    vecs[r, p] = c * vrp - s * vrq;
                    vecs[r, q] = s * vrp + c * vrq;
                }
            }
            vals = new double[] { a[0,0], a[1,1], a[2,2] };
        }

        /// <summary>Solves a 3×3 linear system via Gaussian elimination with partial pivoting.</summary>
        private static bool Solve3x3(double[,] A, double[] b, out double x0, out double x1, out double x2)
        {
            x0 = x1 = x2 = 0;
            // Augmented matrix
            var m = new double[3, 4];
            for (int i = 0; i < 3; i++) { m[i,0]=A[i,0]; m[i,1]=A[i,1]; m[i,2]=A[i,2]; m[i,3]=b[i]; }

            for (int col = 0; col < 3; col++)
            {
                // Pivot
                int maxRow = col;
                for (int row = col + 1; row < 3; row++)
                    if (Math.Abs(m[row, col]) > Math.Abs(m[maxRow, col])) maxRow = row;

                for (int c = 0; c < 4; c++) (m[col, c], m[maxRow, c]) = (m[maxRow, c], m[col, c]);

                if (Math.Abs(m[col, col]) < 1e-14) return false;

                for (int row = col + 1; row < 3; row++)
                {
                    double f = m[row, col] / m[col, col];
                    for (int c = col; c < 4; c++) m[row, c] -= f * m[col, c];
                }
            }

            // Back-substitution
            double z = m[2, 3] / m[2, 2];
            double y = (m[1, 3] - m[1, 2] * z) / m[1, 1];
            double x = (m[0, 3] - m[0, 2] * z - m[0, 1] * y) / m[0, 0];
            x0 = x; x1 = y; x2 = z;
            return true;
        }
    }
}
