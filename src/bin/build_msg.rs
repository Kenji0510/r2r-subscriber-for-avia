use std::env;

fn main() {
    // Tell cargo to look for shared libraries in the specified directory
    if let Ok(ros_distro) = env::var("ROS_DISTRO") {
        println!("cargo:rerun-if-env-changed=ROS_DISTRO");
        println!("cargo:rerun-if-env-changed=AMENT_PREFIX_PATH");
    }
    
    // r2r generates messages automatically from your ROS2 environment
    // Make sure livox_ros2_driver is installed and sourced
}