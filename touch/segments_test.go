package touch

import (
	"context"
	"math"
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

// diagonal returns points on the top and sides of a w-wide, h-tall plank from (x0,y0) to (x1,y1).
func diagonal(x0, y0, x1, y1, w, z0, z1, step float64) []r3.Vector {
	d := r3.Vector{X: x1 - x0, Y: y1 - y0}
	l := d.Norm()
	u := d.Mul(1 / l)
	n := r3.Vector{X: -u.Y, Y: u.X}
	var out []r3.Vector
	for s := 0.0; s <= l; s += step {
		for t := -w / 2; t <= w/2; t += step {
			out = append(out, r3.Vector{X: x0 + u.X*s + n.X*t, Y: y0 + u.Y*s + n.Y*t, Z: z1})
		}
		for z := z0; z <= z1; z += step {
			for _, t := range []float64{-w / 2, w / 2} {
				out = append(out, r3.Vector{X: x0 + u.X*s + n.X*t, Y: y0 + u.Y*s + n.Y*t, Z: z})
			}
		}
	}
	return out
}

func footprintArea(t *testing.T, g spatialmath.Geometry) float64 {
	t.Helper()
	d := g.ToProtobuf().GetBox().GetDimsMm()
	return d.X * d.Y
}

func TestSegmentsDiagonalObjectGetsTurnedBox(t *testing.T) {
	pts := grid(-200, 800, -500, 500, 100, 5)             // table
	obj := diagonal(100, -200, 400, 100, 40, 105, 140, 4) // a 424 mm plank lying at 45 degrees
	pts = append(pts, obj...)
	o := voxelOptions{voxel: 30, minPoints: 5, minZ: 30}
	plane, cells, _, _, err := voxelizeSegments(context.Background(), pts, o, 10)
	test.That(t, err, test.ShouldBeNil)
	obs, loose, err := segmentBoxes(plane, cells, o)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(loose), test.ShouldEqual, 0)
	var seg []spatialmath.Geometry
	for _, g := range obs {
		if strings.HasPrefix(g.Label(), "camera-segment") {
			seg = append(seg, g)
		}
	}
	test.That(t, len(seg), test.ShouldEqual, 1)
	ov := seg[0].Pose().Orientation().OrientationVectorDegrees()
	test.That(t, math.Abs(ov.Theta), test.ShouldBeGreaterThan, 30)
	// Far smaller than the ~330 x 330 mm grid box, and it holds every point of the plank.
	test.That(t, footprintArea(t, seg[0]), test.ShouldBeLessThan, 0.5*330*330)
	test.That(t, collidesAll(t, seg, obj), test.ShouldBeTrue)
}

func TestSegmentsCompactObjectKeepsGridBox(t *testing.T) {
	pts := grid(-200, 800, -500, 500, 100, 5)
	obj := column(300, 360, 0, 60, 105, 200, 4)
	pts = append(pts, obj...)
	o := voxelOptions{voxel: 30, minPoints: 5, minZ: 30}
	plane, cells, _, _, err := voxelizeSegments(context.Background(), pts, o, 10)
	test.That(t, err, test.ShouldBeNil)
	obs, _, err := segmentBoxes(plane, cells, o)
	test.That(t, err, test.ShouldBeNil)
	for _, g := range obs {
		if strings.HasPrefix(g.Label(), "camera-segment") {
			test.That(t, g.Pose().Orientation().OrientationVectorDegrees().Theta, test.ShouldAlmostEqual, 0, 1e-6)
			test.That(t, collidesAll(t, []spatialmath.Geometry{g}, obj), test.ShouldBeTrue)
		}
	}
}

func collidesAll(t *testing.T, obs []spatialmath.Geometry, pts []r3.Vector) bool {
	t.Helper()
	for _, p := range pts {
		if !collides(t, obs, p) {
			return false
		}
	}
	return true
}
