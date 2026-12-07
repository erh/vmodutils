package touch

import (
	"context"

	"go.viam.com/rdk/resource"
	"testing"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/test"
)

// grid returns points every step mm over [x0,x1]x[y0,y1] at height z.
func grid(x0, x1, y0, y1, z, step float64) []r3.Vector {
	var out []r3.Vector
	for x := x0; x <= x1; x += step {
		for y := y0; y <= y1; y += step {
			out = append(out, r3.Vector{X: x, Y: y, Z: z})
		}
	}
	return out
}

func TestVoxelObstaclesTableIsThinSlab(t *testing.T) {
	pts := grid(400, 600, -100, 100, 600, 5)
	obs, st, err := voxelObstacles(pts, voxelOptions{voxel: 40, minPoints: 5, minZ: 30})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, st.Obstacles, test.ShouldBeGreaterThan, 0)
	for _, g := range obs {
		p := g.Pose().Point()
		test.That(t, p.Z, test.ShouldAlmostEqual, 600, 0.001)
		// The slab must not reach a gripper 20 mm above the table.
		hit, _, err := g.CollidesWith(spatialmath.NewPoint(r3.Vector{X: p.X, Y: p.Y, Z: 620}, ""), 0)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, hit, test.ShouldBeFalse)
	}
}

func TestVoxelObstaclesFilters(t *testing.T) {
	var pts []r3.Vector
	pts = append(pts, grid(0, 100, 0, 100, 0, 10)...)        // floor
	pts = append(pts, grid(500, 520, 0, 20, 650, 2)...)      // piece in the keep-out column
	pts = append(pts, grid(285, 305, 285, 305, 650, 2)...)   // another piece: an obstacle
	pts = append(pts, grid(3000, 3020, 0, 20, 650, 2)...)    // far away
	pts = append(pts, grid(200, 220, -300, -280, 700, 2)...) // robot's own hand
	pts = append(pts, r3.Vector{X: 100, Y: 100, Z: 400})     // lone noise point

	hand := r3.Vector{X: 210, Y: -290, Z: 700}
	opts := voxelOptions{
		voxel: 40, minPoints: 5, minZ: 30, keepOutRadius: 50,
		columns: []r3.Vector{{X: 510, Y: 10, Z: 900}},
		near:    r3.Vector{X: 400, Y: 0, Z: 700}, maxDist: 1200,
		isSelf: func(p r3.Vector) bool { return p.Sub(hand).Norm() < 40 },
	}
	obs, st, err := voxelObstacles(pts, opts)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, st.Floor, test.ShouldBeGreaterThan, 0)
	test.That(t, st.KeepOut, test.ShouldBeGreaterThan, 0)
	test.That(t, st.Far, test.ShouldBeGreaterThan, 0)
	test.That(t, st.Self, test.ShouldBeGreaterThan, 0)
	test.That(t, st.Sparse, test.ShouldEqual, 1)
	test.That(t, len(obs), test.ShouldBeGreaterThan, 0)
	for _, g := range obs {
		p := g.Pose().Point()
		test.That(t, p.X, test.ShouldBeBetween, 280, 360)
		test.That(t, p.Y, test.ShouldBeBetween, 280, 360)
	}
}

func TestVoxelObstaclesMax(t *testing.T) {
	pts := grid(0, 400, 0, 400, 600, 5)
	obs, st, err := voxelObstacles(pts, voxelOptions{voxel: 40, minPoints: 1, minZ: 30, maxObstacles: 10})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(obs), test.ShouldEqual, 10)
	test.That(t, st.Dropped, test.ShouldBeGreaterThan, 0)
}

func TestMergeWorldState(t *testing.T) {
	box, err := spatialmath.NewBox(spatialmath.NewZeroPose(), r3.Vector{X: 1, Y: 1, Z: 1}, "mine")
	test.That(t, err, test.ShouldBeNil)
	orig, err := referenceframe.NewWorldState(
		[]*referenceframe.GeometriesInFrame{referenceframe.NewGeometriesInFrame("arm", []spatialmath.Geometry{box})}, nil)
	test.That(t, err, test.ShouldBeNil)

	cam, err := spatialmath.NewBox(spatialmath.NewZeroPose(), r3.Vector{X: 1, Y: 1, Z: 1}, "camera-obstacle-0")
	test.That(t, err, test.ShouldBeNil)
	ws, err := mergeWorldState(orig, []spatialmath.Geometry{cam})
	test.That(t, err, test.ShouldBeNil)
	names := ws.ObstacleNames()
	test.That(t, names["mine"], test.ShouldBeTrue)
	test.That(t, names["camera-obstacle-0"], test.ShouldBeTrue)

	ws, err = mergeWorldState(nil, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(ws.ObstacleNames()), test.ShouldEqual, 0)
}

func TestMotionWithObstaclesValidate(t *testing.T) {
	_, _, err := (&MotionWithObstaclesConfig{}).Validate("x")
	test.That(t, err, test.ShouldNotBeNil)
	deps, _, err := (&MotionWithObstaclesConfig{Cameras: []string{"camera-forehead"}}).Validate("x")
	test.That(t, err, test.ShouldBeNil)
	test.That(t, deps, test.ShouldContain, "camera-forehead")
	test.That(t, deps, test.ShouldContain, "rdk:service:motion/builtin")
}

func TestMotionWithObstaclesAlwaysRebuilds(t *testing.T) {
	m := &motionWithObstacles{}
	err := m.Reconfigure(context.Background(), nil, resource.Config{})
	test.That(t, resource.IsMustRebuildError(err), test.ShouldBeTrue)
}
