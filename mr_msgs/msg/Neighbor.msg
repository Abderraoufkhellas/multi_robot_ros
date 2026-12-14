# One other robot as seen by a robot: where it is and how it moves, in the
# frame of the NeighborArray header (the shared "map" frame).
# Filled the same way whatever the source: ground truth (simulation only),
# lidar tracker, or poses shared by the robots. The controller cannot tell.

string id          # e.g. "tb3_2", or a track number from the lidar tracker
float64 x          # position (m)
float64 y
float64 vx         # velocity (m/s)
float64 vy
float64 w          # turn rate (rad/s); 0 if the source cannot measure it
float64 radius     # radius (m) to keep clear of
