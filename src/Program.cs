using System;
using System.IO;

namespace WireCenterline
{
    class Program
    {
        static void Main(string[] args)
        {
            Console.WriteLine("=== Wire Path Centerline Estimator ===\n");

            string inputFile  = args.Length > 0 ? args[0] : "wire.ply";
            string meshOut    = args.Length > 1 ? args[1] : "mesh.ply";
            string centerOut  = args.Length > 2 ? args[2] : "centerline.csv";

            if (!File.Exists(inputFile))
            {
                Console.WriteLine($"Input file not found: {inputFile}");
                Console.WriteLine("Generating synthetic wire point cloud for demo...");
                SyntheticWireGenerator.Generate(inputFile);
            }

            // ── 1. Load point cloud ────────────────────────────────────────
            Console.WriteLine($"[1/4] Loading point cloud from '{inputFile}'...");
            var points = PointCloudIO.Load(inputFile);
            Console.WriteLine($"      Loaded {points.Length} points.");
            if (points.Length > 0)
                Console.WriteLine($"      First 3 pts: {points[0]}, {points[Math.Min(1,points.Length-1)]}, {points[Math.Min(2,points.Length-1)]}");

            // ── 2. Build triangular mesh ───────────────────────────────────
            Console.WriteLine("[2/4] Building triangular mesh (Ball-Pivot approximation)...");
            var mesh = MeshBuilder.Build(points);
            Console.WriteLine($"      Mesh: {mesh.Vertices.Length} vertices, {mesh.Triangles.Length} triangles.");
            MeshIO.SavePly(mesh, meshOut);
            Console.WriteLine($"      Saved mesh → '{meshOut}'");

            // ── 3. Extract centerline ──────────────────────────────────────
            Console.WriteLine("[3/4] Extracting centerline via cross-sectional centroid tracing...");
            var centerline = CenterlineExtractor.Extract(mesh);
            Console.WriteLine($"      Centerline: {centerline.Points.Length} sample points.");

            // ── 4. Fit lines & arcs ────────────────────────────────────────
            Console.WriteLine("[4/4] Fitting line / arc segments to centerline...");
            var segments = ArcLineFitter.Fit(centerline.Points);
            CenterlineIO.SaveCsv(centerline, segments, centerOut);
            Console.WriteLine($"      Saved centerline + segments → '{centerOut}'");

            Console.WriteLine("\n=== Summary ═══════════════════════════════════════");
            foreach (var seg in segments)
                Console.WriteLine($"  {seg}");

            Console.WriteLine("\nDone.");
        }
    }
}
