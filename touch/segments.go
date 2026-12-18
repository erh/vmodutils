package touch

import (
	"context"
	"fmt"
	"math"
	"sort"

	"github.com/golang/geo/r3"

	"go.viam.com/rdk/pointcloud"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/rdk/vision/segmentation"
)

const (
	obstaclesVoxels   = "voxels"
	obstaclesSegments = "segments"

	segmentPlaneIterations = 2000        // RANSAC iterations for the ground plane
	segmentPlaneTolDeg     = 30          // how far the plane's normal may tip from straight up
	segmentPlaneMinPoints  = 500         // fewer plane points than this and there's no plane
	segmentPlaneSample     = 20000       // most points the plane search looks at; all points are then classified
	segmentPadMm           = voxelZPadMm // a turned segment box's margin around its points, across
)

// voxelizeSegments splits off a large horizontal plane in reach (the table) and voxelizes it and the
// rest separately, so an object standing on the table doesn't join it into one block. It returns the plane's
// voxels, the rest's voxels, the combined stats, and every voxel seen (for the memory), as voxelize does.
func voxelizeSegments(ctx context.Context, pts []r3.Vector, o voxelOptions, planeDist float64) (
	[]*voxelCell, []*voxelCell, voxelStats, map[voxelKey]*voxelCell, error,
) {
	plane, rest, err := splitGroundPlane(ctx, pts, o, planeDist)
	if err != nil {
		return nil, nil, voxelStats{}, nil, err
	}
	planeCells, ps, planeSeen := voxelize(plane, o)
	ro := o
	ro.keepPoints = true
	cells, rs, seen := voxelize(rest, ro)
	for k, c := range planeSeen {
		if s := seen[k]; s != nil {
			s.n += c.n
			s.minZ, s.maxZ = math.Min(s.minZ, c.minZ), math.Max(s.maxZ, c.maxZ)
		} else {
			seen[k] = c
		}
	}
	st := voxelStats{
		Points: ps.Points + rs.Points, Floor: ps.Floor + rs.Floor, Far: ps.Far + rs.Far, Self: ps.Self + rs.Self,
		KeepOut: ps.KeepOut + rs.KeepOut, Sparse: ps.Sparse + rs.Sparse,
	}
	return planeCells, cells, st, seen, nil
}

// splitGroundPlane returns the points within planeDist of a large horizontal plane found among those above
// the floor and in reach, and all the others. With no such plane, everything is in the second list.
// The plane search (rdk's RANSAC) sees at most segmentPlaneSample of the points, evenly strided; rdk
// doesn't promise the largest plane, so on a busy scene it may pick a smaller one (an object's top). Then
// that slice is a slab and the rest of the object still gets its own box: more cautious, never less.
func splitGroundPlane(ctx context.Context, pts []r3.Vector, o voxelOptions, planeDist float64) ([]r3.Vector, []r3.Vector, error) {
	var cand []r3.Vector
	for _, p := range pts {
		if p.Z >= o.minZ && (o.maxDist <= 0 || p.Sub(o.near).Norm() <= o.maxDist) {
			cand = append(cand, p)
		}
	}
	stride := max(1, len(cand)/segmentPlaneSample)
	cloud := pointcloud.NewBasicEmpty()
	for i := 0; i < len(cand); i += stride {
		if err := cloud.Set(cand[i], nil); err != nil {
			return nil, nil, err
		}
	}
	plane, _, err := segmentation.SegmentPlaneWRTGround(ctx, cloud, segmentPlaneIterations, segmentPlaneTolDeg,
		planeDist, r3.Vector{Z: 1})
	if err != nil {
		return nil, nil, err
	}
	planePC, err := plane.PointCloud()
	if err != nil {
		return nil, nil, err
	}
	if planePC == nil || planePC.Size() == 0 {
		return nil, pts, nil
	}
	eq := plane.Equation()
	n := math.Sqrt(eq[0]*eq[0] + eq[1]*eq[1] + eq[2]*eq[2])
	if n == 0 {
		return nil, pts, nil
	}
	var onPlane, rest []r3.Vector
	for _, p := range pts {
		d := math.Abs(eq[0]*p.X+eq[1]*p.Y+eq[2]*p.Z+eq[3]) / n
		if p.Z >= o.minZ && d <= planeDist {
			onPlane = append(onPlane, p)
		} else {
			rest = append(rest, p)
		}
	}
	if len(onPlane) < segmentPlaneMinPoints {
		return nil, pts, nil
	}
	return onPlane, rest, nil
}

// segmentBoxes boxes each connected group of voxels: one box per object rather than one per voxel. Across, a
// box spans its group's voxels; up and down, its points plus voxelZPadMm, as cellBox does. Plane groups
// stay thin slabs. A group whose footprint reaches a keep-out column (the spot being touched, or the piece
// being grabbed and what's around it) stays one box per voxel, so its box doesn't fill the column back in:
// those voxels are returned loose, for cellsToBoxes to box and cap like any other.
func segmentBoxes(planeCells, cells []*voxelCell, o voxelOptions) ([]spatialmath.Geometry, []*voxelCell, error) {
	var out []spatialmath.Geometry
	var loose []*voxelCell
	for _, g := range []struct {
		cells  []*voxelCell
		prefix string
	}{{planeCells, "camera-plane"}, {cells, "camera-segment"}} {
		for i, comp := range connectedCells(g.cells) {
			name := fmt.Sprintf("%s-%d", g.prefix, i)
			if groupMeetsColumn(comp, o) {
				loose = append(loose, comp...)
				continue
			}
			fit := groupBox
			if g.prefix == "camera-segment" {
				fit = segmentBox
			}
			b, err := fit(comp, o.voxel, name)
			if err != nil {
				return nil, nil, err
			}
			out = append(out, b)
		}
	}
	return out, loose, nil
}

// connectedCells groups cells that touch, faces, edges or corners, in a stable order.
func connectedCells(cells []*voxelCell) [][]*voxelCell {
	byKey := make(map[voxelKey]*voxelCell, len(cells))
	for _, c := range cells {
		byKey[c.k] = c
	}
	sorted := append([]*voxelCell(nil), cells...)
	sort.Slice(sorted, func(i, j int) bool {
		a, b := sorted[i].k, sorted[j].k
		if a.z != b.z {
			return a.z < b.z
		}
		if a.y != b.y {
			return a.y < b.y
		}
		return a.x < b.x
	})
	seen := map[voxelKey]bool{}
	var out [][]*voxelCell
	for _, start := range sorted {
		if seen[start.k] {
			continue
		}
		seen[start.k] = true
		comp, queue := []*voxelCell{}, []*voxelCell{start}
		for len(queue) > 0 {
			c := queue[0]
			queue = queue[1:]
			comp = append(comp, c)
			for dx := int64(-1); dx <= 1; dx++ {
				for dy := int64(-1); dy <= 1; dy++ {
					for dz := int64(-1); dz <= 1; dz++ {
						n := voxelKey{c.k.x + dx, c.k.y + dy, c.k.z + dz}
						if nc := byKey[n]; nc != nil && !seen[n] {
							seen[n] = true
							queue = append(queue, nc)
						}
					}
				}
			}
		}
		out = append(out, comp)
	}
	return out
}

// groupMeetsColumn reports whether the group's voxel footprint comes within a voxel of any keep-out column.
func groupMeetsColumn(comp []*voxelCell, o voxelOptions) bool {
	if len(o.columns) == 0 {
		return false
	}
	x0, x1, y0, y1 := footprint(comp, o.voxel)
	r := o.keepOutRadius + o.voxel
	for _, c := range o.columns {
		dx := math.Max(0, math.Max(x0-c.X, c.X-x1))
		dy := math.Max(0, math.Max(y0-c.Y, c.Y-y1))
		if dx*dx+dy*dy <= r*r {
			return true
		}
	}
	return false
}

func footprint(comp []*voxelCell, voxel float64) (x0, x1, y0, y1 float64) {
	kx0, kx1, ky0, ky1 := comp[0].k.x, comp[0].k.x, comp[0].k.y, comp[0].k.y
	for _, c := range comp {
		kx0, kx1 = min(kx0, c.k.x), max(kx1, c.k.x)
		ky0, ky1 = min(ky0, c.k.y), max(ky1, c.k.y)
	}
	return float64(kx0) * voxel, float64(kx1+1) * voxel, float64(ky0) * voxel, float64(ky1+1) * voxel
}

// segmentBox returns the smaller of the group's grid box and the box turned about z that holds its points
// with segmentPadMm to spare: a long object lying diagonally gets a box along it, a compact one keeps the
// grid box. Both span the same heights.
func segmentBox(comp []*voxelCell, voxel float64, name string) (spatialmath.Geometry, error) {
	x0, x1, y0, y1 := footprint(comp, voxel)
	gridArea := (x1 - x0) * (y1 - y0)
	var pts []r3.Vector
	for _, c := range comp {
		pts = append(pts, c.pts...)
	}
	if len(pts) == 0 {
		return groupBox(comp, voxel, name)
	}
	best, bestDeg := math.Inf(1), 0.0
	var lo, hi [2]float64
	for deg := 0.0; deg < 90; deg++ {
		c, s := math.Cos(deg*math.Pi/180), math.Sin(deg*math.Pi/180)
		l, h := [2]float64{math.Inf(1), math.Inf(1)}, [2]float64{math.Inf(-1), math.Inf(-1)}
		for _, p := range pts {
			u, v := c*p.X+s*p.Y, -s*p.X+c*p.Y
			l[0], l[1], h[0], h[1] = math.Min(l[0], u), math.Min(l[1], v), math.Max(h[0], u), math.Max(h[1], v)
		}
		if a := (h[0] - l[0] + 2*segmentPadMm) * (h[1] - l[1] + 2*segmentPadMm); a < best {
			best, bestDeg, lo, hi = a, deg, l, h
		}
	}
	if best >= gridArea {
		return groupBox(comp, voxel, name)
	}
	zLo, zHi := comp[0].minZ, comp[0].maxZ
	for _, c := range comp {
		zLo, zHi = math.Min(zLo, c.minZ), math.Max(zHi, c.maxZ)
	}
	mu, mv := (lo[0]+hi[0])/2, (lo[1]+hi[1])/2
	c, s := math.Cos(bestDeg*math.Pi/180), math.Sin(bestDeg*math.Pi/180)
	center := r3.Vector{X: c*mu - s*mv, Y: s*mu + c*mv, Z: (zLo + zHi) / 2}
	dims := r3.Vector{X: hi[0] - lo[0] + 2*segmentPadMm, Y: hi[1] - lo[1] + 2*segmentPadMm, Z: zHi - zLo + 2*voxelZPadMm}
	pose := spatialmath.NewPose(center, &spatialmath.OrientationVectorDegrees{OZ: 1, Theta: bestDeg})
	return spatialmath.NewBox(pose, dims, name)
}

func groupBox(comp []*voxelCell, voxel float64, name string) (spatialmath.Geometry, error) {
	x0, x1, y0, y1 := footprint(comp, voxel)
	zLo, zHi := comp[0].minZ, comp[0].maxZ
	for _, c := range comp {
		zLo, zHi = math.Min(zLo, c.minZ), math.Max(zHi, c.maxZ)
	}
	lo := r3.Vector{X: x0, Y: y0, Z: zLo - voxelZPadMm}
	hi := r3.Vector{X: x1, Y: y1, Z: zHi + voxelZPadMm}
	return spatialmath.NewBox(spatialmath.NewPoseFromPoint(lo.Add(hi).Mul(0.5)), hi.Sub(lo), name)
}
