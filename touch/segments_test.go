package touch

import (
	"context"
	"strings"
	"testing"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/test"
)

// column returns points on the four sides of an upright box [x0,x1]x[y0,y1]x[z0,z1], every step mm.
func column(x0, x1, y0, y1, z0, z1, step float64) []r3.Vector {
	var out []r3.Vector
	for z := z0; z <= z1; z += step {
		for x := x0; x <= x1; x += step {
			out = append(out, r3.Vector{X: x, Y: y0, Z: z}, r3.Vector{X: x, Y: y1, Z: z})
		}
		for y := y0; y <= y1; y += step {
			out = append(out, r3.Vector{X: x0, Y: y, Z: z}, r3.Vector{X: x1, Y: y, Z: z})
		}
	}
	return out
}

func segmentObstacles(t *testing.T, pts []r3.Vector) []spatialmath.Geometry {
	t.Helper()
	return segmentObstaclesWith(t, pts, voxelOptions{voxel: 40, minPoints: 5, minZ: 30})
}

func segmentObstaclesWith(t *testing.T, pts []r3.Vector, o voxelOptions) []spatialmath.Geometry {
	t.Helper()
	plane, cells, st, seen, err := voxelizeSegments(context.Background(), pts, o, 10)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, st.Points, test.ShouldEqual, len(pts))
	test.That(t, len(seen), test.ShouldBeGreaterThan, 0)
	obs, loose, err := segmentBoxes(plane, cells, o)
	test.That(t, err, test.ShouldBeNil)
	vox, _, err := cellsToBoxes(loose, nil, o)
	test.That(t, err, test.ShouldBeNil)
	return append(obs, vox...)
}

func TestSegmentsTableAndObjectStaySeparate(t *testing.T) {
	pts := grid(0, 800, -400, 400, 600, 5)                       // table top at z 600
	pts = append(pts, column(380, 420, -20, 20, 605, 800, 5)...) // a 40x40 post standing on it
	obs := segmentObstacles(t, pts)

	var planes, segs []spatialmath.Geometry
	for _, g := range obs {
		if strings.HasPrefix(g.Label(), "camera-plane") {
			planes = append(planes, g)
		} else {
			segs = append(segs, g)
		}
	}
	test.That(t, len(planes), test.ShouldEqual, 1)
	test.That(t, len(segs), test.ShouldEqual, 1)

	// The table is a thin slab: a gripper 30 mm above it, away from the post, is clear.
	hit, _, err := planes[0].CollidesWith(spatialmath.NewPoint(r3.Vector{X: 100, Y: 300, Z: 630}, ""), 0)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, hit, test.ShouldBeFalse)
	// The post is one box reaching its top.
	hit, _, err = segs[0].CollidesWith(spatialmath.NewPoint(r3.Vector{X: 400, Y: 0, Z: 790}, ""), 0)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, hit, test.ShouldBeTrue)
	// and doesn't spread over the table.
	hit, _, err = segs[0].CollidesWith(spatialmath.NewPoint(r3.Vector{X: 100, Y: 300, Z: 700}, ""), 0)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, hit, test.ShouldBeFalse)
}

func TestSegmentsOneBoxPerObject(t *testing.T) {
	pts := grid(-200, 700, -300, 300, 100, 5)                  // the table they stand on
	pts = append(pts, column(0, 100, 0, 40, 105, 400, 5)...)   // a panel
	pts = append(pts, column(400, 470, 0, 70, 105, 350, 5)...) // a bottle-sized box, 300 mm away
	obs := segmentObstacles(t, pts)
	test.That(t, len(obs), test.ShouldEqual, 3) // the table and two objects
	// Voxel mode gives a box per 40 mm cell.
	vox, _, err := voxelObstacles(pts, voxelOptions{voxel: 40, minPoints: 5, minZ: 30})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(vox), test.ShouldBeGreaterThan, 10)
}

func TestMotionWithObstaclesValidateObstacles(t *testing.T) {
	for _, mode := range []string{"", "voxels", "segments"} {
		_, _, err := (&MotionWithObstaclesConfig{Cameras: []string{"c"}, ObstacleShape: mode}).Validate("x")
		test.That(t, err, test.ShouldBeNil)
	}
	_, _, err := (&MotionWithObstaclesConfig{Cameras: []string{"c"}, ObstacleShape: "blobs"}).Validate("x")
	test.That(t, err, test.ShouldNotBeNil)
}

func collides(t *testing.T, obs []spatialmath.Geometry, p r3.Vector) bool {
	t.Helper()
	pt := spatialmath.NewPoint(p, "")
	for _, g := range obs {
		hit, _, err := g.CollidesWith(pt, 0)
		test.That(t, err, test.ShouldBeNil)
		if hit {
			return true
		}
	}
	return false
}

// A keep-out column through the table and an object must stay open: one box per group would fill it back in.
func TestSegmentsKeepOutColumnStaysOpen(t *testing.T) {
	pts := grid(0, 800, -400, 400, 600, 5)
	pts = append(pts, column(300, 500, -100, 100, 605, 700, 5)...) // a wide object being grabbed
	goal := r3.Vector{X: 400, Y: 0, Z: 650}
	obs := segmentObstaclesWith(t, pts, voxelOptions{
		voxel: 40, minPoints: 5, minZ: 30, keepOutRadius: 50, columns: []r3.Vector{goal},
	})
	test.That(t, collides(t, obs, goal), test.ShouldBeFalse)
	test.That(t, collides(t, obs, r3.Vector{X: 400, Y: 0, Z: 610}), test.ShouldBeFalse) // the square under it
	// Away from the column the table and the object's far walls are still there.
	test.That(t, collides(t, obs, r3.Vector{X: 100, Y: 300, Z: 600}), test.ShouldBeTrue)
	test.That(t, collides(t, obs, r3.Vector{X: 500, Y: 100, Z: 690}), test.ShouldBeTrue)
}

// Every kept point is inside some box, with or without a table to split off.
func TestSegmentsCoverEveryPoint(t *testing.T) {
	scenes := map[string][]r3.Vector{
		"no table": append(column(0, 100, 0, 40, 100, 400, 5), column(400, 470, 0, 70, 100, 350, 5)...),
		"table":    append(grid(-200, 700, -300, 300, 100, 5), column(0, 100, 0, 40, 105, 400, 5)...),
	}
	for name, pts := range scenes {
		t.Run(name, func(t *testing.T) {
			obs := segmentObstacles(t, pts)
			for i := 0; i < len(pts); i += 7 {
				test.That(t, collides(t, obs, pts[i]), test.ShouldBeTrue)
			}
		})
	}
}
