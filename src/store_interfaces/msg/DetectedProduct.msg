# Vision detection + 3D base pose + VLM inspection result
string track_id
string product_name
string yolo_class
bool is_backside
float32 confidence
int32[4] bbox_px
float64[4] pose_3d_base
float32 grasp_width_mm
uint8 depth_layer
string expiration_raw
string status
string disposal_reason
# [gx, gy, gz, valid]: camera Depth+mask directly measured 3D grasp point in Base mm (valid>0.5 when measured)
float64[4] grasp_point_base
# [ax, ay, az]: 3D inward surface approach unit vector in Base mm (az < 0; zeros = default vertical)
float64[3] approach_vec
