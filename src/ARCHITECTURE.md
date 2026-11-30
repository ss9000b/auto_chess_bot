1st Phase

camera_node (pub)  ->  sensor_msgs.msg Image (raw_camera_image) (10hz) -> camera_bridge_node (sub)

chess_timer (pub) -> int (camera_timer) (10hz) -> camera_bridge_node (sub)

2nd Phase

camera_bridge_node
