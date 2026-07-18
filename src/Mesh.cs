using System;
using System.Globalization;
using System.IO;
using System.Numerics;
using System.Text;

namespace WireCenterline
{
    public class TriangleMesh
    {
        public Vector3[] Vertices  { get; }
        public int[]     Triangles { get; }   // triplets of vertex indices

        public TriangleMesh(Vector3[] verts, int[] tris)
        {
            Vertices  = verts;
            Triangles = tris;
        }

        public int TriangleCount => Triangles.Length / 3;

        /// <summary>Face normal (outward) for triangle i.</summary>
        public Vector3 FaceNormal(int i)
        {
            var a = Vertices[Triangles[i * 3    ]];
            var b = Vertices[Triangles[i * 3 + 1]];
            var c = Vertices[Triangles[i * 3 + 2]];
            return Vector3.Normalize(Vector3.Cross(b - a, c - a));
        }

        /// <summary>Face centroid for triangle i.</summary>
        public Vector3 FaceCentroid(int i)
        {
            var a = Vertices[Triangles[i * 3    ]];
            var b = Vertices[Triangles[i * 3 + 1]];
            var c = Vertices[Triangles[i * 3 + 2]];
            return (a + b + c) / 3f;
        }
    }

    public static class MeshIO
    {
        public static void SavePly(TriangleMesh mesh, string path)
        {
            using var sw = new StreamWriter(path, false, Encoding.ASCII);

            sw.WriteLine("ply");
            sw.WriteLine("format ascii 1.0");
            sw.WriteLine($"element vertex {mesh.Vertices.Length}");
            sw.WriteLine("property float x");
            sw.WriteLine("property float y");
            sw.WriteLine("property float z");
            sw.WriteLine($"element face {mesh.TriangleCount}");
            sw.WriteLine("property list uchar int vertex_indices");
            sw.WriteLine("end_header");

            foreach (var v in mesh.Vertices)
                sw.WriteLine(FormattableString.Invariant($"{v.X:F6} {v.Y:F6} {v.Z:F6}"));

            int n = mesh.TriangleCount;
            for (int i = 0; i < n; i++)
                sw.WriteLine($"3 {mesh.Triangles[i*3]} {mesh.Triangles[i*3+1]} {mesh.Triangles[i*3+2]}");
        }
    }
}
