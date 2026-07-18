using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Numerics;
using System.Text;

namespace WireCenterline
{
    /// <summary>
    /// Loads point clouds from PLY (ASCII or binary-little-endian) and XYZ/CSV text files.
    /// </summary>
    public static class PointCloudIO
    {
        public static Vector3[] Load(string path)
        {
            string ext = Path.GetExtension(path).ToLowerInvariant();
            return ext switch
            {
                ".ply" => LoadPly(path),
                ".xyz" => LoadXyz(path),
                ".pts" => LoadXyz(path),
                ".csv" => LoadXyz(path),
                _      => throw new NotSupportedException($"Unsupported format: {ext}")
            };
        }

        // ── PLY ─────────────────────────────────────────────────────────────

        private static Vector3[] LoadPly(string path)
        {
            // Read the whole file as bytes so we can handle the binary body correctly
            byte[] raw = File.ReadAllBytes(path);

            // ── Parse the ASCII header ───────────────────────────────────────
            int pos = 0;

            string NextLine()
            {
                int start = pos;
                while (pos < raw.Length && raw[pos] != (byte)'\n') pos++;
                string line = Encoding.ASCII.GetString(raw, start, pos - start).Trim('\r', ' ');
                if (pos < raw.Length) pos++; // consume '\n'
                return line;
            }

            int  vertexCount  = 0;
            bool isBinary     = false;
            bool isBigEndian  = false;
            bool inVertexEl   = false;

            var propNames = new List<string>();
            var propSizes = new List<int>();
            int propStride = 0;
            int xOffset = -1, yOffset = -1, zOffset = -1;

            while (pos < raw.Length)
            {
                string line = NextLine();

                if (line == "end_header") break;

                if (line.StartsWith("format"))
                {
                    isBinary    = line.Contains("binary");
                    isBigEndian = line.Contains("big_endian");
                }
                else if (line.StartsWith("element vertex"))
                {
                    var parts = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
                    if (parts.Length >= 3) vertexCount = int.Parse(parts[2]);
                    inVertexEl = true;
                }
                else if (line.StartsWith("element"))
                {
                    inVertexEl = false; // switched to a different element
                }
                else if (line.StartsWith("property") && inVertexEl)
                {
                    var parts = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
                    if (parts.Length < 3 || parts[1] == "list") continue;
                    string type = parts[1];
                    string name = parts[2];
                    int size = PlyTypeSize(type);
                    if (name == "x") xOffset = propStride;
                    if (name == "y") yOffset = propStride;
                    if (name == "z") zOffset = propStride;
                    propNames.Add(name);
                    propSizes.Add(size);
                    propStride += size;
                }
            }

            // data starts right after end_header\n (pos is already past it)
            int dataStart = pos;

            if (vertexCount == 0 || xOffset < 0 || yOffset < 0 || zOffset < 0)
                return Array.Empty<Vector3>();

            var pts = new Vector3[vertexCount];

            if (!isBinary)
            {
                // ASCII PLY — re-read remaining text lines
                string dataBlock = Encoding.ASCII.GetString(raw, dataStart, raw.Length - dataStart);
                var lines = dataBlock.Split('\n');
                int li = 0;
                for (int vi = 0; vi < vertexCount && li < lines.Length; li++)
                {
                    string l = lines[li].Trim();
                    if (string.IsNullOrEmpty(l)) continue;
                    var tok = l.Split(new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
                    if (tok.Length < propNames.Count) continue;

                    float px = 0, py = 0, pz = 0;
                    for (int pi = 0; pi < propNames.Count && pi < tok.Length; pi++)
                    {
                        if (propNames[pi] == "x") px = float.Parse(tok[pi], CultureInfo.InvariantCulture);
                        else if (propNames[pi] == "y") py = float.Parse(tok[pi], CultureInfo.InvariantCulture);
                        else if (propNames[pi] == "z") pz = float.Parse(tok[pi], CultureInfo.InvariantCulture);
                    }
                    pts[vi++] = new Vector3(px, py, pz);
                }
            }
            else
            {
                // Binary PLY
                if (propStride <= 0) return Array.Empty<Vector3>();
                byte[] row = new byte[propStride];
                int bpos = dataStart;

                for (int vi = 0; vi < vertexCount && bpos + propStride <= raw.Length; vi++)
                {
                    Array.Copy(raw, bpos, row, 0, propStride);
                    bpos += propStride;

                    if (isBigEndian)
                    {
                        ReverseAt(row, xOffset);
                        ReverseAt(row, yOffset);
                        ReverseAt(row, zOffset);
                    }
                    pts[vi] = new Vector3(
                        BitConverter.ToSingle(row, xOffset),
                        BitConverter.ToSingle(row, yOffset),
                        BitConverter.ToSingle(row, zOffset));
                }
            }

            return pts;
        }

        private static void ReverseAt(byte[] buf, int offset)
        {
            (buf[offset], buf[offset + 3]) = (buf[offset + 3], buf[offset]);
            (buf[offset + 1], buf[offset + 2]) = (buf[offset + 2], buf[offset + 1]);
        }

        private static int PlyTypeSize(string t) => t switch
        {
            "char" or "uchar" or "int8" or "uint8"             => 1,
            "short" or "ushort" or "int16" or "uint16"         => 2,
            "int" or "uint" or "int32" or "uint32"
                or "float" or "float32"                         => 4,
            "double" or "float64" or "int64" or "uint64"       => 8,
            _                                                   => 4
        };

        // ── XYZ / CSV ───────────────────────────────────────────────────────

        private static Vector3[] LoadXyz(string path)
        {
            var list = new List<Vector3>();
            foreach (var raw in File.ReadLines(path))
            {
                string line = raw.Trim();
                if (string.IsNullOrEmpty(line) || line[0] == '#') continue;
                // Skip header rows that start with letters (e.g. "x y z")
                if (char.IsLetter(line[0])) continue;

                var parts = line.Split(new[] { ' ', '\t', ',' },
                                       StringSplitOptions.RemoveEmptyEntries);
                if (parts.Length < 3) continue;

                if (float.TryParse(parts[0], NumberStyles.Float, CultureInfo.InvariantCulture, out float x) &&
                    float.TryParse(parts[1], NumberStyles.Float, CultureInfo.InvariantCulture, out float y) &&
                    float.TryParse(parts[2], NumberStyles.Float, CultureInfo.InvariantCulture, out float z))
                {
                    list.Add(new Vector3(x, y, z));
                }
            }
            return list.ToArray();
        }
    }
}
