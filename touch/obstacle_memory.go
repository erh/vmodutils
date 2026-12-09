package touch

import (
	"fmt"
	"sort"
	"sync"
	"time"

	"github.com/golang/geo/r3"

	"go.viam.com/rdk/rimage/transform"
	"go.viam.com/rdk/spatialmath"
)

// Camera obstacles are only what the cameras see at that moment. On a robot whose camera turns with the
// body (the G2's head rides on its waist), a move can leave the camera looking away from the table it is
// about to sweep over. So motion-with-obstacles remembers what it has seen: a voxel it saw recently stays an
// obstacle while the cameras can't see that spot, until a camera sees past it (the thing is gone) or it gets
// older than obstacleMemoryTTL.
const obstacleMemoryTTL = 5 * time.Minute

// seeThroughMarginMm: a camera has to see this far beyond a remembered voxel for it to count as gone.
const seeThroughMarginMm = 60.0

// depthCellPx is the pixel size of the coarse depth grid used for that check.
const depthCellPx = 8

type memCell struct {
	c    voxelCell
	seen time.Time
}

type obstacleMemory struct {
	mu    sync.Mutex
	cells map[voxelKey]memCell
}

// camView is one camera's view at this move: where it is, its intrinsics, and how far it can see at each spot.
type camView struct {
	worldToCam spatialmath.Pose
	intr       *transform.PinholeCameraIntrinsics
	depth      depthGrid
}

// depthGrid holds, per depthCellPx x depthCellPx block of the image, the farthest depth seen there.
type depthGrid struct {
	w, h int
	far  []float64 // 0 = nothing seen
}

func newDepthGrid(intr *transform.PinholeCameraIntrinsics, camPts []r3.Vector) depthGrid {
	g := depthGrid{w: (intr.Width + depthCellPx - 1) / depthCellPx, h: (intr.Height + depthCellPx - 1) / depthCellPx}
	g.far = make([]float64, g.w*g.h)
	for _, p := range camPts {
		if i, ok := g.index(intr, p); ok && p.Z > g.far[i] {
			g.far[i] = p.Z
		}
	}
	return g
}

func (g depthGrid) index(intr *transform.PinholeCameraIntrinsics, p r3.Vector) (int, bool) {
	if p.Z <= 0 {
		return 0, false
	}
	u := intr.Fx*p.X/p.Z + intr.Ppx
	v := intr.Fy*p.Y/p.Z + intr.Ppy
	if u < 0 || v < 0 || u >= float64(intr.Width) || v >= float64(intr.Height) {
		return 0, false
	}
	x, y := int(u)/depthCellPx, int(v)/depthCellPx
	if x >= g.w || y >= g.h {
		return 0, false
	}
	return y*g.w + x, true
}

// seesThrough reports whether the camera currently sees something well beyond world point p.
func (v camView) seesThrough(p r3.Vector) bool {
	if v.intr == nil || v.worldToCam == nil {
		return false
	}
	c := spatialmath.Compose(v.worldToCam, spatialmath.NewPoseFromPoint(p)).Point()
	i, ok := v.depth.index(v.intr, c)
	if !ok {
		return false
	}
	return v.depth.far[i] > c.Z+seeThroughMarginMm
}

// update stores the cells seen now and returns the remembered ones that aren't seen now but should still
// count: younger than obstacleMemoryTTL and not seen through by any camera. Expired and seen-through
// cells are forgotten.
func (mem *obstacleMemory) update(now time.Time, current map[voxelKey]*voxelCell, minPoints int, voxel float64, views []camView) []voxelCell {
	mem.mu.Lock()
	defer mem.mu.Unlock()
	if mem.cells == nil {
		mem.cells = map[voxelKey]memCell{}
	}
	for k, c := range current {
		if c.n >= minPoints {
			mem.cells[k] = memCell{c: *c, seen: now}
		}
	}
	var out []voxelCell
	for k, mc := range mem.cells {
		if _, ok := current[k]; ok {
			continue
		}
		if now.Sub(mc.seen) > obstacleMemoryTTL {
			delete(mem.cells, k)
			continue
		}
		center := cellCenter(mc.c, voxel)
		gone := false
		for _, v := range views {
			if v.seesThrough(center) {
				gone = true
				break
			}
		}
		if gone {
			delete(mem.cells, k)
			continue
		}
		out = append(out, mc.c)
	}
	sort.Slice(out, func(i, j int) bool { return cellLess(&out[i], &out[j]) })
	return out
}

// rememberedObstacles turns remembered cells into boxes, skipping the ones a move of this component
// shouldn't avoid (too far, in a keep-out column, on the robot), up to max boxes.
func rememberedObstacles(cells []voxelCell, o voxelOptions, max int) ([]spatialmath.Geometry, error) {
	out := []spatialmath.Geometry{}
	// A remembered voxel counts as in a keep-out column if any of it could be.
	r := o.keepOutRadius + o.voxel/2
	for _, c := range cells {
		if max >= 0 && len(out) >= max {
			break
		}
		p := cellCenter(c, o.voxel)
		if o.maxDist > 0 && p.Sub(o.near).Norm() > o.maxDist {
			continue
		}
		inColumn := false
		for _, col := range o.columns {
			dx, dy := p.X-col.X, p.Y-col.Y
			if dx*dx+dy*dy <= r*r {
				inColumn = true
				break
			}
		}
		if inColumn {
			continue
		}
		if o.isSelf != nil && o.isSelf(p) {
			continue
		}
		b, err := cellBox(&c, o.voxel, fmt.Sprintf("camera-memory-%d", len(out)))
		if err != nil {
			return nil, err
		}
		out = append(out, b)
	}
	return out, nil
}

func cellCenter(c voxelCell, voxel float64) r3.Vector {
	return r3.Vector{
		X: (float64(c.k.x) + 0.5) * voxel,
		Y: (float64(c.k.y) + 0.5) * voxel,
		Z: (c.minZ + c.maxZ) / 2,
	}
}

// cellLess orders fullest first, then by position, so results are stable.
func cellLess(a, b *voxelCell) bool {
	if a.n != b.n {
		return a.n > b.n
	}
	if a.k.x != b.k.x {
		return a.k.x < b.k.x
	}
	if a.k.y != b.k.y {
		return a.k.y < b.k.y
	}
	return a.k.z < b.k.z
}

func cellBox(c *voxelCell, voxel float64, name string) (spatialmath.Geometry, error) {
	// Full voxel across, but only as tall as the points in it (plus a little), so a flat table or board
	// is a thin slab rather than a row of cubes sticking up around the square being grabbed.
	zLo, zHi := c.minZ-voxelZPadMm, c.maxZ+voxelZPadMm
	center := r3.Vector{
		X: (float64(c.k.x) + 0.5) * voxel,
		Y: (float64(c.k.y) + 0.5) * voxel,
		Z: (zLo + zHi) / 2,
	}
	dims := r3.Vector{X: voxel, Y: voxel, Z: zHi - zLo}
	return spatialmath.NewBox(spatialmath.NewPoseFromPoint(center), dims, name)
}
