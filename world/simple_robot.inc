define laser ranger(
	sensor(
		range [0.0 5.6]
		fov 360.0
		samples 720
	)

	color "blue"
	size [0.06 0.06 0.06]

	block(
		points 4
		point[0] [0 0]
		point[1] [0 1]
		point[2] [1 1]
		point[3] [1 0]
		z [0 1]
	)
)

define simple_robot position(
	odom_error [0.03 0.03 0.00 0.05]
	localization "odom"
	size [0.3 0.2 0.2]
	gui_nose 1
	drive "diff"
	color "red"

	laser(pose [0.17 0.0 -0.15 0.0])
)