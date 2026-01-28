kenji@kenji-RTX4080:~/workspace/rust/r2r-subscriber-for-avia$ ros2 interface show livox_interfaces/msg/CustomMsg
# Livox publish pointcloud msg format.

std_msgs/Header header    # ROS standard message header
        builtin_interfaces/Time stamp
                int32 sec
                uint32 nanosec
        string frame_id
uint64 timebase           # The time of first point
uint32 point_num          # Total number of pointclouds
uint8  lidar_id           # Lidar device id number
uint8[3]  rsvd            # Reserved use
CustomPoint[] points      # Pointcloud data
        uint32 offset_time      #
        float32 x               #
        float32 y               #
        float32 z               #
        uint8 reflectivity      #
        uint8 tag               #
        uint8 line              #