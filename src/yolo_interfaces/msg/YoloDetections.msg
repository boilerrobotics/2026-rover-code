# YOLO detections from one camera frame. All arrays are parallel (index i = detection i).
# Published every processed frame; empty arrays mean "nothing detected".

std_msgs/Header header             # stamp + frame_id of the source image

string[] labels                    # class name, e.g. "mallet"
float32[] confidences              # 0.0 - 1.0

# 3D position relative to the left camera in REP-103 (x forward, y left, z up), meters.
# NaN when no depth is available (webcam mode, or the depth camera had no valid reading).
geometry_msgs/Point32[] positions

float32[] bearings_deg             # horizontal angle to object, REP-103: + = left, - = right

geometry_msgs/Polygon[] bounding_boxes  # 4 pixel corners (z = 0), same as ArucoLocations
geometry_msgs/Point32[] centers         # pixel center (u, v, 0)
float32[] relative_distances