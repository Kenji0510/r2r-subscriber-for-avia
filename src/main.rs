use std::{collections::VecDeque, sync::{Arc, Mutex}, time::{Duration, Instant}};

use anyhow::{Context, Result};
use r2r::{QosProfile, sensor_msgs::msg::{Imu, PointCloud2}};
use r2r_subsc::operate_pcd::{PointXYZ, save_pcd};
use tokio::{sync::broadcast, task};
use futures::StreamExt; 

const SAVE_DIR: &str = "data/output";
const IMU_BUFFER_DURATION: Duration = Duration::from_secs(1); // 1秒ごとにグループ化

#[derive(Debug, Clone)]
struct LivoxIMU {
    timestamp: u64,
    angular_velocity: Vec<[f32; 3]>,
    linear_acceleration: Vec<[f32; 3]>,
}

#[tokio::main]
async fn main() -> Result<()> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("debug"))
        .init();

    let (shutdown_tx, _) = broadcast::channel::<()>(1);

    // IMUデータのキューを共有
    let imu_data_queue = Arc::new(Mutex::new(VecDeque::<LivoxIMU>::new()));
    let imu_data_queue_clone = imu_data_queue.clone();

    let shutdown_rx = shutdown_tx.subscribe();
    let spin_task = tokio::spawn(async move {
        run_ros_subscribers(shutdown_rx, imu_data_queue_clone).await
    });

    tokio::select! {
        _ = tokio::signal::ctrl_c() => {
            log::info!("Ctrl-C received, shutting down.");
            let _ = shutdown_tx.send(());

            // IMUデータをJSONに保存
            save_imu_data_to_json(&imu_data_queue).await?;
        }
        res = spin_task => {
            res.context("ROS2 spin task finished")??;
            log::warn!("ROS2 spin task has completed.");

            // IMUデータをJSONに保存
            save_imu_data_to_json(&imu_data_queue).await?;
        }
    }

    Ok(())
}

async fn run_ros_subscribers(
    mut shutdown: broadcast::Receiver<()>,
    imu_data_queue: Arc<Mutex<VecDeque<LivoxIMU>>>,
) -> Result<()> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "subscriber_node", "")?;
    let mut subsc_U011 = node.subscribe::<PointCloud2>("/livox/lidar_3JEDKC50014U011", QosProfile::default())?;
    let mut subsc_X621 = node.subscribe::<PointCloud2>("/livox/lidar_3JEDL3N0015X621", QosProfile::default())?;
    let mut subsc_1691 = node.subscribe::<PointCloud2>("/livox/lidar_3JEDL9M001C1691", QosProfile::default())?;
    // let mut subsc_4201 = node.subscribe::<PointCloud2>("/livox/lidar_192_168_10_185", QosProfile::default())?;
    let mut subsc_4201 = node.subscribe::<PointCloud2>("/livox/lidar", QosProfile::default())?;
    let mut subsc_4201_imu = node.subscribe::<Imu>("/livox/imu", QosProfile::default())?;

    let mut shutdown_U011 = shutdown.resubscribe();
    let mut shutdown_X621 = shutdown.resubscribe();
    let mut shutdown_1691 = shutdown.resubscribe();
    let mut shutdown_4201 = shutdown.resubscribe();
    let mut shutdown_4201_imu = shutdown.resubscribe();

    log::info!("Starting subscriber for /livox/lidar_3JEDKC50014U011 and /livox/lidar_3JEDL3N0015X621.");

    let U011_handle = tokio::spawn(async move {
        let mut U011_msg_count: usize = 0;

        loop {
            tokio::select! {
                _ = shutdown_U011.recv() => {
                    log::info!("Shutdown signal received for U011 subscriber.");
                    break;
                }
                msg = subsc_U011.next() => {
                    match msg {
                        Some(message) => {
                            let points_num = (message.width * message.height) as usize;
                            log::debug!("U011 subscriber points: {}", points_num);

                            let points = match parse_livox_pointcloud2(&message) {
                                Ok(pts) => pts,
                                Err(e) => {
                                    log::error!("Error parsing point cloud for U011: {:?}", e);
                                    continue;
                                }
                            };

                            let filename = format!("U011/frame_{}.pcd", U011_msg_count);
                            match save_pcd(&points, SAVE_DIR, &filename) {
                                Ok(_) => log::info!("Saved U011 point cloud to {}", filename),
                                Err(e) => log::error!("Failed to save U011 point cloud: {:?}", e),
                            }

                            U011_msg_count += 1;
                        }
                        None => break,
                    }
                }
            }
        }
    });

    let a1691_handle = tokio::spawn(async move {
        let mut a1691_msg_count: usize = 0;

        loop {
            tokio::select! {
                _ = shutdown_1691.recv() => {
                    log::info!("Shutdown signal received for 1691 subscriber.");
                    break;
                }
                msg = subsc_1691.next() => {
                    match msg {
                        Some(message) => {
                            let points_num = (message.width * message.height) as usize;
                            log::debug!("1691 subscriber points: {}", points_num);

                            let points = match parse_livox_pointcloud2(&message) {
                                Ok(pts) => pts,
                                Err(e) => {
                                    log::error!("Error parsing point cloud for 1691: {:?}", e);
                                    continue;
                                }
                            };

                            let filename = format!("1691/frame_{}.pcd", a1691_msg_count);
                            match save_pcd(&points, SAVE_DIR, &filename) {
                                Ok(_) => log::info!("Saved 1691 point cloud to {}", filename),
                                Err(e) => log::error!("Failed to save 1691 point cloud: {:?}", e),
                            }

                            a1691_msg_count += 1;
                        }
                        None => break,
                    }
                }
            }
        }
    });

    let X621_handle = tokio::spawn(async move {
        let mut X621_msg_count: usize = 0;

        loop {
            tokio::select! {
                _ = shutdown_X621.recv() => {
                    log::info!("Shutdown signal received for X621 subscriber.");
                    break;
                }
                msg = subsc_X621.next() => {
                    match msg {
                        Some(message) => {
                            let points_num = (message.width * message.height) as usize;
                            log::debug!("X621 subscriber points: {}", points_num);
                            let points = match parse_livox_pointcloud2(&message) {
                                Ok(pts) => pts,
                                Err(e) => {
                                    log::error!("Error parsing point cloud for X621: {:?}", e);
                                    continue;
                                }
                            };

                            let filename = format!("X621/frame_{}.pcd", X621_msg_count);
                            match save_pcd(&points, SAVE_DIR, &filename) {
                                Ok(_) => log::info!("Saved X621 point cloud to {}", filename),
                                Err(e) => log::error!("Failed to save X621 point cloud: {:?}", e),
                            }

                            X621_msg_count += 1;
                        }
                        None => break,
                    }
                }
            }
        }
    });

    let L4201_handle = tokio::spawn(async move {
        let mut L4201_msg_count: usize = 0;

        loop {
            tokio::select! {
                _ = shutdown_4201.recv() => {
                    log::info!("Shutdown signal received for L4201 subscriber.");
                    break;
                }
                msg = subsc_4201.next() => {
                    match msg {
                        Some(message) => {
                            let points_num = (message.width * message.height) as usize;
                            log::debug!("L4201 subscriber points: {}", points_num);
                            let points = match parse_livox_pointcloud2(&message) {
                                Ok(pts) => pts,
                                Err(e) => {
                                    log::error!("Error parsing point cloud for L4201: {:?}", e);
                                    continue;
                                }
                            };

                            // let filename = format!("4201/frame_{}.pcd", L4201_msg_count);
                            let filename = format!("mid360/frame_{}.pcd", L4201_msg_count);
                            match save_pcd(&points, SAVE_DIR, &filename) {
                                Ok(_) => log::info!("Saved 4201 point cloud to {}", filename),
                                Err(e) => log::error!("Failed to save 4201 point cloud: {:?}", e),
                            }

                            L4201_msg_count += 1;
                        }
                        None => break,
                    }
                }
            }
        }
    });

    let imu_handle = tokio::spawn(async move {
        let mut current_batch_angular: Vec<[f32; 3]> = Vec::new();
        let mut current_batch_linear: Vec<[f32; 3]> = Vec::new();
        let mut batch_start_time: Option<Instant> = None;
        let mut first_timestamp: u64 = 0;
        let mut total_received = 0; // デバッグ用

        loop {
            tokio::select! {
                _ = shutdown_4201_imu.recv() => {
                    log::info!("Shutdown signal received for L4201 IMU subscriber.");
                    if !current_batch_angular.is_empty() {
                        let imu_data = LivoxIMU {
                            timestamp: first_timestamp,
                            angular_velocity: current_batch_angular,
                            linear_acceleration: current_batch_linear,
                        };
                        imu_data_queue.lock().unwrap().push_back(imu_data);
                        log::info!("Saved final IMU batch");
                    }
                    break;
                }
                msg = subsc_4201_imu.next() => {
                    match msg {
                        Some(message) => {
                            total_received += 1;
                        let now = Instant::now();
                        let current_timestamp = message.header.stamp.sec as u64 * 1_000_000_000 
                                              + message.header.stamp.nanosec as u64;
                        
                        // 最初のメッセージ
                        if batch_start_time.is_none() {
                            batch_start_time = Some(now);
                            first_timestamp = current_timestamp;
                            current_batch_angular.clear();
                            current_batch_linear.clear();
                            log::info!("Started new IMU batch at timestamp {}", first_timestamp);
                        } 
                        // 1秒経過チェック
                        else if now.duration_since(batch_start_time.unwrap()) >= IMU_BUFFER_DURATION {
                            let batch_size = current_batch_angular.len();
                            
                            // ★重要: std::mem::takeで所有権を移動（clone()不要）
                            let imu_data = LivoxIMU {
                                timestamp: first_timestamp,
                                angular_velocity: std::mem::take(&mut current_batch_angular),
                                linear_acceleration: std::mem::take(&mut current_batch_linear),
                            };
                            
                            // キューに追加（Mutexのロックを最小限に）
                            {
                                let mut queue = imu_data_queue.lock().unwrap();
                                queue.push_back(imu_data);
                            }
                            
                            log::info!("Saved IMU batch: {} samples (expected ~200, total received: {})", 
                                      batch_size, total_received);
                            
                            // 新しいバッチを開始
                            batch_start_time = Some(now);
                            first_timestamp = current_timestamp;
                            current_batch_angular = Vec::with_capacity(250);
                            current_batch_linear = Vec::with_capacity(250);
                        }
                        
                        // 現在のバッチに追加
                        current_batch_angular.push([
                            message.angular_velocity.x as f32,
                            message.angular_velocity.y as f32,
                            message.angular_velocity.z as f32,
                        ]);
                        current_batch_linear.push([
                            message.linear_acceleration.x as f32,
                            message.linear_acceleration.y as f32,
                            message.linear_acceleration.z as f32,
                        ]);
                            
                            // log::debug!("Added IMU sample (total in batch: {}): angular_velocity=({:.3}, {:.3}, {:.3})",
                            //     current_batch.len(),
                            //     message.angular_velocity.x,
                            //     message.angular_velocity.y,
                            //     message.angular_velocity.z,
                            // );
                            
                            // log::debug!("Timestamp={} L4201 IMU data: linear_acceleration=({:.3}, {:.3}, {:.3}), angular_velocity=({:.3}, {:.3}, {:.3})",
                            //     message.header.stamp.sec,
                            //     message.linear_acceleration.x,
                            //     message.linear_acceleration.y,
                            //     message.linear_acceleration.z,
                            //     message.angular_velocity.x,
                            //     message.angular_velocity.y,
                            //     message.angular_velocity.z,
                            // );
                        }
                        None => break,
                    }
                }
            }
        }
    });

    let mut node_for_spin = node;
    let mut shutdown_spin = shutdown.resubscribe();
    let spin_handle = task::spawn_blocking(move || {
        loop {
            node_for_spin.spin_once(std::time::Duration::from_millis(3));

            if shutdown_spin.try_recv().is_ok() {
                log::info!("Spin loop shutting down.");
                break;
            }
        }
    });

    tokio::select! {
        _ = shutdown.recv() => {
            log::info!("Shutdown signal received in main subscriber loop.");
        }
        _ = U011_handle => {
            log::info!("U011 subscriber task has completed.");
        }
        _ = X621_handle => {
            log::info!("X621 subscriber task has completed.");
        }
        _ = a1691_handle => {
            log::info!("1691 subscriber task has completed.");
        }
        _ = L4201_handle => {
            log::info!("L4201 subscriber task has completed.");
        }
        _ = imu_handle => {
            log::info!("L4201 IMU subscriber task has completed.");
        }
        _ = spin_handle => {
            log::info!("Spin task has completed.");
        }
    }

    Ok(())
}

fn parse_livox_pointcloud2(cloud: &PointCloud2) -> Result<Vec<PointXYZ>> {
    let points_num = (cloud.width * cloud.height) as usize;
    let point_step = cloud.point_step as usize;
    let mut points = Vec::with_capacity(points_num);

    for i in 0..points_num {
        let offset = i * point_step;

        if offset + point_step <= cloud.data.len() {
            let p = PointXYZ {
                x: f32::from_le_bytes(cloud.data[offset..offset + 4].try_into().unwrap()),
                y: f32::from_le_bytes(cloud.data[offset + 4..offset + 8].try_into().unwrap()),
                z: f32::from_le_bytes(cloud.data[offset + 8..offset + 12].try_into().unwrap()),
            };
            points.push(p);
        }
    }

    Ok(points)
}

// IMUデータをJSONファイルに保存
async fn save_imu_data_to_json(imu_data_queue: &Arc<Mutex<VecDeque<LivoxIMU>>>) -> Result<()> {
    use serde::Serialize;
    
    #[derive(Serialize)]
    struct SerializableIMU {
        timestamp: u64,
        angular_velocity: Vec<[f32; 3]>,
        linear_acceleration: Vec<[f32; 3]>,
        sample_count: usize,
    }
    
    let queue = imu_data_queue.lock().unwrap();
    let imu_data: Vec<SerializableIMU> = queue
        .iter()
        .map(|imu| SerializableIMU {
            timestamp: imu.timestamp,
            sample_count: imu.angular_velocity.len(),
            angular_velocity: imu.angular_velocity.clone(),
            linear_acceleration: imu.linear_acceleration.clone(),
        })
        .collect();
    
    let json_data = serde_json::to_string_pretty(&imu_data)?;
    // let filename = format!("{}/4201-imu/imu_data.json", SAVE_DIR);
    let filename = format!("{}/mid360-imu/imu_data.json", SAVE_DIR);
    
    tokio::fs::write(&filename, json_data).await?;
    log::info!("Saved {} IMU batches (1-second intervals) to {}", imu_data.len(), filename);
    
    Ok(())
}
