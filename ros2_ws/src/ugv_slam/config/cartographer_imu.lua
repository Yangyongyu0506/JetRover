include "cartographer.lua"

-- Cartographer requires the tracking origin to coincide with the IMU.
options.tracking_frame = "base_imu_link"
TRAJECTORY_BUILDER_2D.use_imu_data = true

return options
