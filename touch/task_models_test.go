package touch

import (
	"context"
	"testing"
	"time"

	"go.viam.com/test"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/camera"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/rimage/transform"
	"go.viam.com/rdk/services/task"
	"go.viam.com/rdk/testutils/inject"
	viz "go.viam.com/rdk/vision"
	"go.viam.com/rdk/vision/objectdetection"
)

// testBaseApproach is a base-approach with no safety sensors and no self filter, whose vision service
// finds no objects unless objects is set.
func testBaseApproach(t *testing.T, objects func(ctx context.Context) ([]*viz.Object, error)) (*BaseApproach, *inject.Base) {
	b := inject.NewBase("base")
	b.MoveStraightFunc = func(ctx context.Context, distanceMm int, mmPerSec float64, extra map[string]interface{}) error {
		t.Fatal("base should not move")
		return nil
	}
	b.SpinFunc = func(ctx context.Context, angleDeg, degsPerSec float64, extra map[string]interface{}) error {
		t.Fatal("base should not spin")
		return nil
	}
	b.StopFunc = func(ctx context.Context, extra map[string]interface{}) error { return nil }

	cam := inject.NewCamera("camera")
	cam.PropertiesFunc = func(ctx context.Context) (camera.Properties, error) { return camera.Properties{}, nil }

	vis := inject.NewVisionService("vision")
	vis.GetObjectPointCloudsFunc = func(ctx context.Context, cameraName string, extra map[string]interface{}) ([]*viz.Object, error) {
		if objects != nil {
			return objects(ctx)
		}
		return nil, nil
	}

	cfg := &BaseApproachConfig{
		Base: "base", Camera: "camera", VisionService: "vision", Label: "table",
		SelfMarginMm: -1,
		Footprint:    &Footprint{Front: 300, Back: -300, Left: 250, Right: -250},
	}
	ba := &BaseApproach{cfg: cfg, logger: logging.NewTestLogger(t), base: b, camera: cam, vision: vis}
	ba.toLocal, _ = forwardTransform("")
	ba.Runner = task.NewRunner(ba.run)
	return ba, b
}

func TestBaseApproachNoTarget(t *testing.T) {
	ba, _ := testBaseApproach(t, nil)
	res, err := ba.Run(context.Background(), nil, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, res.Outcome, test.ShouldEqual, OutcomeNoTarget)

	st, err := ba.GetTaskStatus(context.Background(), nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, st.Phase, test.ShouldEqual, task.PhaseIdle)
	test.That(t, st.LastResult.Outcome, test.ShouldEqual, OutcomeNoTarget)
}

func TestBaseApproachStopStopsBase(t *testing.T) {
	started := make(chan struct{})
	ba, b := testBaseApproach(t, func(ctx context.Context) ([]*viz.Object, error) {
		close(started)
		<-ctx.Done()
		return nil, ctx.Err()
	})
	stops := 0
	b.StopFunc = func(ctx context.Context, extra map[string]interface{}) error {
		stops++
		return nil
	}

	type ran struct {
		res task.Result
		err error
	}
	done := make(chan ran)
	go func() {
		res, err := ba.Run(context.Background(), nil, nil)
		done <- ran{res, err}
	}()
	<-started

	st, err := ba.GetTaskStatus(context.Background(), nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, st.Phase, test.ShouldEqual, task.PhaseRunning)

	_, err = ba.Run(context.Background(), nil, nil)
	test.That(t, err, test.ShouldEqual, task.ErrAlreadyRunning)

	test.That(t, ba.Stop(context.Background(), nil), test.ShouldBeNil)
	select {
	case r := <-done:
		test.That(t, r.err, test.ShouldBeNil)
		test.That(t, r.res.Outcome, test.ShouldEqual, task.OutcomeCancelled)
	case <-time.After(5 * time.Second):
		t.Fatal("run did not end after Stop")
	}
	test.That(t, stops, test.ShouldEqual, 1)
}

func TestCameraAimNoTarget(t *testing.T) {
	cam := inject.NewCamera("camera")
	cam.PropertiesFunc = func(ctx context.Context) (camera.Properties, error) {
		return camera.Properties{IntrinsicParams: &transform.PinholeCameraIntrinsics{Width: 640, Height: 480, Fx: 500, Fy: 500, Ppx: 320, Ppy: 240}}, nil
	}
	vis := inject.NewVisionService("vision")
	vis.DetectionsFromCameraFunc = func(ctx context.Context, cameraName string, extra map[string]interface{}) ([]objectdetection.Detection, error) {
		return nil, nil
	}
	// inject's DetectionsFromCamera checks DetectionsFunc, not DetectionsFromCameraFunc
	vis.DetectionsFunc = func(ctx context.Context, img *camera.NamedImage, extra map[string]interface{}) ([]objectdetection.Detection, error) {
		return nil, nil
	}
	head := inject.NewArm("head")
	head.MoveToJointPositionsFunc = func(ctx context.Context, positions []float64, extra map[string]interface{}) error {
		t.Fatal("head should not move")
		return nil
	}

	cfg := &CameraAimConfig{Camera: "camera", VisionService: "vision", Label: "board", Arms: []CameraAimArm{{Name: "head"}}}
	ca := &CameraAim{cfg: cfg, logger: logging.NewTestLogger(t), camera: cam, targetCamera: cam, vision: vis,
		arms: map[string]arm.Arm{"head": head}}
	ca.Runner = task.NewRunner(ca.run)

	res, err := ca.Run(context.Background(), nil, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, res.Outcome, test.ShouldEqual, OutcomeNoTarget)
}
