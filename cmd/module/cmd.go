package main

import (
	"go.viam.com/rdk/components/camera"
	"go.viam.com/rdk/components/generic"
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/components/sensor"
	"go.viam.com/rdk/components/switch"
	"go.viam.com/rdk/module"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/services/task"
	"go.viam.com/rdk/services/vision"

	"github.com/erh/vmodutils"
	"github.com/erh/vmodutils/touch"
)

func main() {
	module.ModularMain(
		resource.APIModel{camera.API, touch.CropCameraModel},
		resource.APIModel{camera.API, touch.DetectCropCameraModel},
		resource.APIModel{camera.API, touch.MergeModel},
		resource.APIModel{camera.API, touch.MergeAllObjectsModel},
		resource.APIModel{camera.API, touch.MultipleArmPosesModel},
		resource.APIModel{toggleswitch.API, touch.ArmPositionSaverModel},
		resource.APIModel{gripper.API, touch.ObstacleModel},
		resource.APIModel{gripper.API, touch.ObstacleOpenBoxModel},
		resource.APIModel{vision.API, touch.ClusterModel},
		resource.APIModel{camera.API, touch.LookAtCameraModel},
		resource.APIModel{toggleswitch.API, touch.MultiArmPositionSwitchModel},
		resource.APIModel{task.API, touch.BaseApproachModel},
		resource.APIModel{task.API, touch.CameraAimModel},
		resource.APIModel{sensor.API, touch.CalibrationCheckerModel},
		resource.APIModel{sensor.API, vmodutils.SessionCaptureModel},
		resource.APIModel{generic.API, vmodutils.HTTPRedirectModel},
		resource.APIModel{motion.API, touch.MotionWithObstaclesModel},
	)

}
