"""Single validated RGB-D camera configuration shared by both YuMi arms."""

CAMERA_PATH = "/World/YumiProductionRgbdCamera"
CAMERA_RESOLUTION = (1920, 1440)
CAMERA_FREQUENCY_HZ = 20
CAMERA_FOCAL_LENGTH_MM = 2.7
# Begin perception as soon as the newly created render product has had enough
# updates to publish several 20 Hz RGB-D frames. Failed/partial detections keep
# retrying up to CAMERA_MAX_STARTUP_FRAMES, so this is an earliest-attempt gate
# rather than an assumption that the sensor must be ready by frame 24.
CAMERA_WARMUP_FRAMES = 24
CAMERA_MAX_STARTUP_FRAMES = 360
# The camera looks straight down, so world Z is parallel to its viewing axis
# and cannot also define image-up.  World Y keeps the look-at basis
# non-singular and gives the overhead camera an identity USD orientation.
CAMERA_UP_AXIS = (0.0, 1.0, 0.0)
CAMERA_ORIENTATION_WXYZ = (1.0, 0.0, 0.0, 0.0)

# One field calibration fitted and independently checked for both arms.
RGBD_XY_CALIBRATION_M = (0.0, 0.0)
CAMERA_WORLD_XY_SCALE = (1.0, 1.0)
CAMERA_WORLD_XY_OFFSET = (0.0, 0.0)
# The production camera is now placed directly above each observation region.
# Isaac's depth back-projection is already expressed in world coordinates for
# this geometry. The former affine/residual calibration belonged to the old
# fixed, oblique camera and shifted a true x=0.340 cube to approximately 0.326.
CAMERA_WORLD_XY_AFFINE = (
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
)
CAMERA_WORLD_XY_RESIDUAL_AFFINE = None
CAMERA_WORLD_XY_RESIDUAL_KNOTS = []
CAMERA_RESIDUAL_NEIGHBOUR_COUNT = 4
CAMERA_RESIDUAL_MAXIMUM_SUPPORT_DISTANCE_M = 0.015

# Rendered cube isolation. The green/blue ratio rejects YuMi's dark-blue
# fingertips while preserving the cyan-blue cube under the validated lighting.
RGBD_TARGET_RGB = (0.20, 0.70, 1.00)
RGBD_MINIMUM_COLOR_SIMILARITY = 0.90
RGBD_MINIMUM_SATURATION = 0.20
RGBD_MINIMUM_GREEN_BLUE_RATIO = 0.15
