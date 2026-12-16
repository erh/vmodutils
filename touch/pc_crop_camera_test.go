package touch

import (
	"context"
	"sync/atomic"
	"testing"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/pointcloud"
	"go.viam.com/rdk/testutils/inject"
	"go.viam.com/test"
)

type gatedCamera struct {
	cam      *inject.Camera
	started  chan struct{}
	release  chan struct{}
	captures atomic.Int64
}

func newGatedCropCamera(t *testing.T) (*cropCamera, *gatedCamera) {
	g := &gatedCamera{cam: inject.NewCamera("src"), started: make(chan struct{}, 10), release: make(chan struct{})}
	g.cam.NextPointCloudFunc = func(ctx context.Context, extra map[string]interface{}) (pointcloud.PointCloud, error) {
		n := g.captures.Add(1)
		g.started <- struct{}{}
		<-g.release
		pc := pointcloud.NewBasicEmpty()
		if err := pc.Set(r3.Vector{X: float64(n)}, nil); err != nil {
			return nil, err
		}
		return pc, nil
	}
	cc := &cropCamera{
		cfg:    &CropCameraConfig{Src: "src", CropInLocalFrame: true, Min: r3.Vector{X: -100, Y: -100, Z: -100}, Max: r3.Vector{X: 100, Y: 100, Z: 100}},
		logger: logging.NewTestLogger(t),
		src:    g.cam,
	}
	return cc, g
}

func captureIndex(t *testing.T, pc pointcloud.PointCloud) int {
	idx := -1
	pc.Iterate(0, 0, func(p r3.Vector, d pointcloud.Data) bool {
		idx = int(p.X)
		return false
	})
	test.That(t, pc.Size(), test.ShouldEqual, 1)
	return idx
}

type result struct {
	pc  pointcloud.PointCloud
	err error
}

func callAsync(cc *cropCamera) chan result {
	ch := make(chan result, 1)
	go func() {
		pc, err := cc.NextPointCloud(context.Background(), nil)
		ch <- result{pc, err}
	}()
	return ch
}

func (g *gatedCamera) waitStarted(t *testing.T) {
	t.Helper()
	select {
	case <-g.started:
	case <-time.After(2 * time.Second):
		t.Fatalf("no capture started; %d captures so far", g.captures.Load())
	}
}

func waitForCallerToQueue() {
	time.Sleep(200 * time.Millisecond)
}

func TestCropCameraLateCallerGetsCaptureStartedAfterRequest(t *testing.T) {
	cc, g := newGatedCropCamera(t)

	first := callAsync(cc)
	g.waitStarted(t)

	late := callAsync(cc)
	waitForCallerToQueue()

	g.release <- struct{}{}
	r := <-first
	test.That(t, r.err, test.ShouldBeNil)
	test.That(t, captureIndex(t, r.pc), test.ShouldEqual, 1)

	g.waitStarted(t)
	g.release <- struct{}{}
	r = <-late
	test.That(t, r.err, test.ShouldBeNil)
	test.That(t, captureIndex(t, r.pc), test.ShouldEqual, 2)
}

func TestCropCameraQueuedCallersShareOneCapture(t *testing.T) {
	cc, g := newGatedCropCamera(t)

	first := callAsync(cc)
	g.waitStarted(t)

	lateA := callAsync(cc)
	lateB := callAsync(cc)
	waitForCallerToQueue()

	g.release <- struct{}{}
	<-first
	g.waitStarted(t)
	g.release <- struct{}{}

	a, b := <-lateA, <-lateB
	test.That(t, a.err, test.ShouldBeNil)
	test.That(t, b.err, test.ShouldBeNil)
	test.That(t, captureIndex(t, a.pc), test.ShouldEqual, 2)
	test.That(t, captureIndex(t, b.pc), test.ShouldEqual, 2)
	test.That(t, g.captures.Load(), test.ShouldEqual, 2)
}
