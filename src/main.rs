use anyhow::{Context, Result};
use r2r::{sensor_msgs::msg::PointCloud2, QosProfile};
use r2r_subsc::operate_pcd::{PointXYZ, save_pcd};
use tokio::{sync::broadcast, task};
use futures::StreamExt; 

const SAVE_DIR: &str = "data/output";

#[tokio::main]
async fn main() -> Result<()> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or("debug"))
        .init();

    let (shutdown_tx, _) = broadcast::channel::<()>(1);

    let shutdown_rx = shutdown_tx.subscribe();
    let spin_task = tokio::spawn(async move {
        run_ros_subscribers(shutdown_rx).await
    });

    tokio::select! {
        _ = tokio::signal::ctrl_c() => {
            log::info!("Ctrl-C received, shutting down.");
            let _ = shutdown_tx.send(());
        }
        res = spin_task => {
            res.context("ROS2 spin task finished")??;
            log::warn!("ROS2 spin task has completed.");
        }
    }

    Ok(())
}

async fn run_ros_subscribers(
    mut shutdown: broadcast::Receiver<()>,
) -> Result<()> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "subscriber_node", "")?;
    let mut subsc_U011 = node.subscribe::<PointCloud2>("/livox/lidar_3JEDKC50014U011", QosProfile::default())?;
    let mut subsc_X621 = node.subscribe::<PointCloud2>("/livox/lidar_3JEDL3N0015X621", QosProfile::default())?;

    let mut shutdown_U011 = shutdown.resubscribe();
    let mut shutdown_X621 = shutdown.resubscribe();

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

    let mut node_for_spin = node;
    let mut shutdown_spin = shutdown.resubscribe();
    let spin_handle = task::spawn_blocking(move || {
        loop {
            node_for_spin.spin_once(std::time::Duration::from_millis(20));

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