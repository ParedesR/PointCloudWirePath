# PointCloud Wire Path — Centerline Estimator

A **dependency-free C# console tool** that reads a 3D point cloud of a wire (made up of straight lines and arcs), reconstructs a triangular surface mesh, and estimates the wire's centerline — decomposing it into fitted **line** and **arc** segments.

## Features

| Step | What it does |
|------|-------------|
| **Point Cloud I/O** | Reads PLY (ASCII & binary little-endian) and XYZ/CSV formats |
| **Mesh reconstruction** | PCA-guided cross-sectional ring stitching — no external libraries |
| **Centerline extraction** | Area-weighted cross-section centroid tracing + Gaussian smoothing |
| **Arc / Line fitting** | Greedy window fitter: algebraic circle fit (Coope method) vs PCA line fit |
| **Output** | Mesh as `.ply`, centerline + segments as `.csv` |

## Requirements

- [.NET 10 SDK](https://dotnet.microsoft.com/download) (or .NET 8+)
- No NuGet packages — only `System.Numerics` from the BCL

## Build & Run

```bash
dotnet build -c Release
dotnet run -c Release -- <input.ply> [mesh_out.ply] [centerline_out.csv]
```

If no input file is given (or the file doesn't exist), a **synthetic wire** point cloud is generated automatically for demo purposes — a path with straight sections and two arcs.

### Example

```bash
dotnet run -c Release -- wire.ply mesh.ply centerline.csv
```

Output:
```
=== Wire Path Centerline Estimator ===

[1/4] Loading point cloud from 'wire.ply'...
      Loaded 2795 points.
[2/4] Building triangular mesh...
      Mesh: 1922 vertices, 11520 triangles.
[3/4] Extracting centerline...
      Centerline: 192 sample points.
[4/4] Fitting line / arc segments...

=== Summary ===
  LINE  len=10.012  dir=(1.000,0.000,0.000)  rms=0.0031  pts[0..48]
  ARC   len=7.854   R=5.003  angle=90.1°  rms=0.0044    pts[48..80]
  LINE  len=12.998  dir=(0.000,1.000,0.000)  rms=0.0028  pts[80..130]
  ARC   len=4.188   R=4.001  angle=60.0°  rms=0.0039    pts[130..158]
  LINE  len=8.001   dir=(0.000,0.000,-1.000) rms=0.0033  pts[158..191]
```

## Input Formats

| Format | Extension | Notes |
|--------|-----------|-------|
| PLY ASCII | `.ply` | `format ascii 1.0` |
| PLY Binary | `.ply` | `format binary_little_endian 1.0` |
| XYZ text | `.xyz` / `.pts` | Space or tab separated, optional header |
| CSV | `.csv` | Comma separated `x,y,z` per row |

## Output Files

### `mesh.ply`
Standard PLY mesh — open in MeshLab, Blender, or any 3D viewer.

### `centerline.csv`
Two sections:

**`[CENTERLINE_POINTS]`** — ordered 3D samples along the wire axis:
```
index, x, y, z, radius
0, 0.123, 0.045, 0.002, 1.498
...
```

**`[SEGMENTS]`** — fitted geometric primitives:
```
seg_index, kind, start_x, ..., length, rms_residual,
dir_or_normal_x, ..., arc_center_x, ..., arc_radius, arc_angle_deg,
pt_idx_start, pt_idx_end
```

## Project Structure

```
WireCenterline/
├── WireCenterline.csproj
├── src/
│   ├── Program.cs               # Entry point & pipeline
│   ├── PointCloudIO.cs          # PLY / XYZ loader
│   ├── Mesh.cs                  # TriangleMesh struct + PLY writer
│   ├── MeshBuilder.cs           # Point cloud → triangular mesh
│   ├── CenterlineExtractor.cs   # Mesh → ordered centerline points
│   ├── ArcLineFitter.cs         # Centerline → line/arc segments
│   ├── CenterlineIO.cs          # CSV export
│   └── SyntheticWireGenerator.cs # Demo wire point cloud generator
```

## Algorithm Notes

### Mesh Reconstruction
Uses **PCA-guided ring stitching**: the dominant axis is found via power iteration on the covariance matrix, points are bucketed into cross-sectional slabs, each slab's centroid and radius are estimated, and a tube of 16-gon rings is stitched with quad-strip triangulation.

### Centerline Extraction
Face centroids are projected onto the principal axis and grouped into overlapping slabs. Each slab's **area-weighted centroid** gives one centerline sample. The sequence is Gaussian-smoothed to suppress mesh discretization noise.

### Arc / Line Fitting
A greedy window algorithm grows each segment as far as possible while the fit residual stays within tolerance:
- **Line**: PCA on the window points; residual = RMS perpendicular distance.
- **Arc**: Project onto best-fit plane (full 3×3 Jacobi eigen-decomp), then fit a 2D circle via algebraic least squares (Coope/Pratt method); residual = RMS radial error.

The better-fitting primitive is chosen for each window.

## License

MIT
