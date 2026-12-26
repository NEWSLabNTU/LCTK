# One calibration board fitted by a LiDAR detector, carrying what the
# Constellation joint solve and LiDAR board identity need. Published on
# `board_observation`, beside `calibration_board_detections`.

# stamp: mean time of the board's own points when the cloud has a per-point
# time field (point_time_valid), else the cloud's stamp. frame_id: the sensor.
std_msgs/Header header

# The Target Definition this detector fitted.
CalibrationTargetIdentity target

# Board pose in the sensor frame with the 6x6 fit covariance, identical to
# the Detection3D result: [x, y, z, rx, ry, rz], rotations about sensor axes.
geometry_msgs/PoseWithCovariance pose

# Board centre, and the unit plate normal oriented toward the sensor.
geometry_msgs/Point centre
geometry_msgs/Vector3 normal

# RMS distance from the evidence points to the fitted target model. Lower is a
# better fit; two detectors fitting different targets to the same cluster are
# compared on it for identity.
float64 fit_rms_m
uint32 point_count

# In-plane extent of the selected points along the board's x and y axes
# (2nd to 98th percentile), a size measurement independent of the model.
float64 extent_x_m
float64 extent_y_m

# Per-point time: valid when the cloud carried a recognised time field and
# every board point was matched to it; spread is max minus min over the board.
bool point_time_valid
float64 point_time_spread_s
