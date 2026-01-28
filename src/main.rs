use std::{
    collections::VecDeque,
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};

use anyhow::{Context, Result};
use futures::StreamExt;
use r2r::{
    QosProfile,
    sensor_msgs::msg::{Imu, PointCloud2},
    std_msgs::msg::Header,
};
use r2r_subsc::operate_pcd::{PointXYZT, save_pcd};
use serde::{Deserialize, Serialize};
use tokio::{sync::broadcast, task};

use r2r::livox_interfaces::msg::CustomMsg;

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
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("debug")).init();

    let (shutdown_tx, _) = broadcast::channel::<()>(1);

    // IMUデータのキューを共有
    let avia_imu_data_queue = Arc::new(Mutex::new(VecDeque::<LivoxIMU>::new()));
    let avia_imu_data_queue_clone = avia_imu_data_queue.clone();
    let mid_imu_data_queue = Arc::new(Mutex::new(VecDeque::<LivoxIMU>::new()));
    let mid_imu_data_queue_clone = mid_imu_data_queue.clone();

    let shutdown_rx = shutdown_tx.subscribe();
    let spin_task = tokio::spawn(async move {
        run_ros_subscribers(
            shutdown_rx,
            avia_imu_data_queue_clone,
            mid_imu_data_queue_clone,
        )
        .await
    });

    tokio::select! {
        _ = tokio::signal::ctrl_c() => {
            log::info!("Ctrl-C received, shutting down.");
            let _ = shutdown_tx.send(());

            // IMUデータをJSONに保存
            save_imu_data_to_json("avia", &avia_imu_data_queue).await?;
            save_imu_data_to_json("mid360", &mid_imu_data_queue).await?;
        }
        res = spin_task => {
            res.context("ROS2 spin task finished")??;
            log::warn!("ROS2 spin task has completed.");

            // IMUデータをJSONに保存
            save_imu_data_to_json("avia", &avia_imu_data_queue).await?;
            save_imu_data_to_json("mid360", &mid_imu_data_queue).await?;
        }
    }

    Ok(())
}

async fn run_ros_subscribers(
    mut shutdown: broadcast::Receiver<()>,
    avia_imu_data_queue: Arc<Mutex<VecDeque<LivoxIMU>>>,
    mid_imu_data_queue: Arc<Mutex<VecDeque<LivoxIMU>>>,
) -> Result<()> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "subscriber_node", "")?;
    let mut subsc_1691 =
        node.subscribe::<CustomMsg>("/livox/lidar_3JEDL9M001C1691", QosProfile::default())?;
    let mut subsc_1691_imu =
        node.subscribe::<Imu>("/livox/imu_3JEDL9M001C1691", QosProfile::default())?;
    let mut subsc_4201 =
        node.subscribe::<PointCloud2>("/livox/lidar_192_168_10_185", QosProfile::default())?;
    let mut subsc_4201_imu =
        node.subscribe::<Imu>("/livox/imu_192_168_10_185", QosProfile::default())?;
    // let mut subsc_4201 = node.subscribe::<PointCloud2>("/livox/lidar_192_168_10_185", QosProfile::default())?;
    // let mut subsc_4201_imu = node.subscribe::<Imu>("/livox/imu_192_168_10_185", QosProfile::default())?;

    let mut shutdown_1691 = shutdown.resubscribe();
    let mut shutdown_1691_imu = shutdown.resubscribe();
    let mut shutdown_4201 = shutdown.resubscribe();
    let mut shutdown_4201_imu = shutdown.resubscribe();

    log::info!(
        "Starting subscriber for /livox/lidar_192_168_10_185 and /livox/lidar_3JEDL9M001C1691."
    );

    let avia_1691_handle = tokio::spawn(async move {
        let mut avia_1691_msg_count: usize = 0;

        loop {
            tokio::select! {
                _ = shutdown_1691.recv() => {
                    log::info!("Shutdown signal received for avia_1691 subscriber.");
                    break;
                }
                msg = subsc_1691.next() => {
                    match msg {
                        Some(message) => {
                            log::debug!("avia_1691 subscriber points: {}", message.point_num as usize);
                            let points = parse_livox_custom_msg(&message);

                            let filename = format!("avia/pcd/frame_{}.pcd", avia_1691_msg_count);
                            match save_pcd(&points, SAVE_DIR, &filename) {
                                Ok(_) => log::info!("Saved avia_1691 point cloud to {}", filename),
                                Err(e) => log::error!("Failed to save avia_1691 point cloud: {:?}", e),
                            }

                            avia_1691_msg_count += 1;
                        }
                        None => break,
                    }
                }
            }
        }
    });

    let mid_4201_handle = tokio::spawn(async move {
        let mut mid_4201_msg_count: usize = 0;

        loop {
            tokio::select! {
                _ = shutdown_4201.recv() => {
                    log::info!("Shutdown signal received for mid360 subscriber.");
                    break;
                }
                msg = subsc_4201.next() => {
                    match msg {
                        Some(message) => {
                            let points_num = (message.width * message.height) as usize;
                            log::debug!("mid360 subscriber points: {}", points_num);
                            let points = match parse_livox_pointcloud2(&message) {
                                Ok(pts) => pts,
                                Err(e) => {
                                    log::error!("Error parsing point cloud for mid360: {:?}", e);
                                    continue;
                                }
                            };

                            // let filename = format!("4201/frame_{}.pcd", L4201_msg_count);
                            let filename = format!("mid360/pcd/frame_{}.pcd", mid_4201_msg_count);
                            match save_pcd(&points, SAVE_DIR, &filename) {
                                Ok(_) => log::info!("Saved mid360 point cloud to {}", filename),
                                Err(e) => log::error!("Failed to save mid360 point cloud: {:?}", e),
                            }

                            mid_4201_msg_count += 1;
                        }
                        None => break,
                    }
                }
            }
        }
    });

    let mid_imu_handle = tokio::spawn(async move {
        let mut current_batch_angular: Vec<[f32; 3]> = Vec::new();
        let mut current_batch_linear: Vec<[f32; 3]> = Vec::new();
        let mut batch_start_time: Option<Instant> = None;
        let mut first_timestamp: u64 = 0;
        let mut total_received = 0; // デバッグ用

        loop {
            tokio::select! {
                _ = shutdown_4201_imu.recv() => {
                    log::info!("Shutdown signal received for mid360 IMU subscriber.");
                    if !current_batch_angular.is_empty() {
                        let imu_data = LivoxIMU {
                            timestamp: first_timestamp,
                            angular_velocity: current_batch_angular,
                            linear_acceleration: current_batch_linear,
                        };
                        mid_imu_data_queue.lock().unwrap().push_back(imu_data);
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
                                    let mut queue = mid_imu_data_queue.lock().unwrap();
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
                        }
                        None => break,
                    }
                }
            }
        }
    });

    let avia_imu_handle = tokio::spawn(async move {
        let mut current_batch_angular: Vec<[f32; 3]> = Vec::new();
        let mut current_batch_linear: Vec<[f32; 3]> = Vec::new();
        let mut batch_start_time: Option<Instant> = None;
        let mut first_timestamp: u64 = 0;
        let mut total_received = 0; // デバッグ用

        loop {
            tokio::select! {
                _ = shutdown_1691_imu.recv() => {
                    log::info!("Shutdown signal received for avia 1691 IMU subscriber.");
                    if !current_batch_angular.is_empty() {
                        let imu_data = LivoxIMU {
                            timestamp: first_timestamp,
                            angular_velocity: current_batch_angular,
                            linear_acceleration: current_batch_linear,
                        };
                        avia_imu_data_queue.lock().unwrap().push_back(imu_data);
                        log::info!("Saved final IMU batch");
                    }
                    break;
                }
                msg = subsc_1691_imu.next() => {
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
                                    let mut queue = avia_imu_data_queue.lock().unwrap();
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
        _ = avia_1691_handle => {
            log::info!("avia_1691 subscriber task has completed.");
        }
        _ = avia_imu_handle => {
            log::info!("avia_1691 IMU subscriber task has completed.");
        }
        _ = mid_4201_handle => {
            log::info!("mid360 subscriber task has completed.");
        }
        _ = mid_imu_handle => {
            log::info!("mid360 IMU subscriber task has completed.");
        }
        _ = spin_handle => {
            log::info!("Spin task has completed.");
        }
    }

    Ok(())
}

fn parse_livox_custom_msg(msg: &CustomMsg) -> Vec<PointXYZT> {
    let mut points = Vec::with_capacity(msg.point_num as usize);

    for p in &msg.points {
        let timestamp_ns = msg.timebase + p.offset_time as u64;
        let timestamp_sec = timestamp_ns as f64 * 1.0e-9;

        points.push(PointXYZT {
            x: p.x,
            y: p.y,
            z: p.z,
            timestamp: timestamp_sec,
        });
    }

    points
}

fn parse_livox_pointcloud2(cloud: &PointCloud2) -> Result<Vec<PointXYZT>> {
    let points_num = (cloud.width * cloud.height) as usize;
    let point_step = cloud.point_step as usize;
    let mut points = Vec::with_capacity(points_num);

    log::debug!(
        "PointCloud2: width={}, height={}, point_step={}, data_len={}, expected_size={}",
        cloud.width,
        cloud.height,
        point_step,
        cloud.data.len(),
        points_num * point_step
    );

    // ★判定: point_stepで形式を自動判別
    let has_timestamp = point_step >= 26;

    for i in 0..points_num {
        let offset = i * point_step;

        // ★XYZは共通（12バイト）、タイムスタンプは条件付き
        if offset + 12 <= cloud.data.len() {
            let timestamp = if has_timestamp && offset + 26 <= cloud.data.len() {
                f64::from_le_bytes(cloud.data[offset + 18..offset + 26].try_into().unwrap())
            } else {
                0.0 // タイムスタンプなしの場合はデフォルト値
            };

            let p = PointXYZT {
                x: f32::from_le_bytes(cloud.data[offset..offset + 4].try_into().unwrap()),
                y: f32::from_le_bytes(cloud.data[offset + 4..offset + 8].try_into().unwrap()),
                z: f32::from_le_bytes(cloud.data[offset + 8..offset + 12].try_into().unwrap()),
                timestamp,
            };
            points.push(p);
        } else {
            log::warn!(
                "Skipping point {} due to insufficient data (offset={}, available={})",
                i,
                offset,
                cloud.data.len()
            );
            break;
        }
    }

    Ok(points)
}

// IMUデータをJSONファイルに保存
async fn save_imu_data_to_json(
    device_type: &str,
    imu_data_queue: &Arc<Mutex<VecDeque<LivoxIMU>>>,
) -> Result<()> {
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
    let filename = format!("{}/{}/imu/imu_data.json", SAVE_DIR, device_type);

    tokio::fs::write(&filename, json_data).await?;
    log::info!(
        "Saved {} IMU batches (1-second intervals) to {}",
        imu_data.len(),
        filename
    );

    Ok(())
}
