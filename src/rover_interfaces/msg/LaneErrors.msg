std_msgs/Header header
float32[] errors
# Normalized position within the scan area: 0 is the top row, 1 is nearest the frame center.
float32[] scan_y_norm
bool[] valid
bool frame_valid
# Centerline direction in the bird's-eye image, radians; positive points toward image-right ahead.
float32 heading_error
