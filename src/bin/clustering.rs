use anyhow::Result;
use async_std::{fs, path::PathBuf, stream::StreamExt};
use linfa::dataset::AsSingleTargets;
use linfa::prelude::*;
use linfa_clustering::Dbscan;
use ndarray::Array2;
use r2r_subsc::operate_pcd::{PointXYZ, load_pcd_only_xyz, save_pcd, save_pcd_only_xyz};
use r2r_subsc::operate_pcd::{PointXYZT, load_pcd_xyz};
use regex::Regex;

const LOAD_DIR: &str =
    "/home/kenji/workspace/python/operation_pcd/data/output/backsubtracted/20251219/test";
const SAVE_DIR: &str = "data/output/clustering/20251219/test";

#[tokio::main]
async fn main() -> Result<()> {
    let dir = load_filenames(LOAD_DIR).await?;

    let mut count = 0;
    for file_path in dir {
        println!("Processing file: {:?}", file_path);
        let points = match load_pcd_only_xyz(file_path.to_str().unwrap()) {
            Ok(p) => p,
            Err(e) => {
                eprintln!("Failed to load PCD file {:?}: {:?}", file_path, e);
                continue;
            }
        };

        let points_arr = transform_pcd_to_array2(&points).await;

        let start = std::time::Instant::now();

        let eps = 0.25; // 2.5cm

        // 1. アルゴリズム（DBSCAN）に渡す「密度の定義」
        // (min_samplesに相当)
        // ★ ここを 10 に設定
        let dbscan_density_min_points: usize = 10;

        // 2. クラスタリング後の「合計サイズのフィルタ」
        // ★ ここを 1500 に設定
        let filter_total_min_size: usize = 600;

        // --- アルゴリズムの実行 ---
        // (1) の「密度」パラメータを使う
        let clusters = Dbscan::params(dbscan_density_min_points)
            .tolerance(eps)
            .transform(&points_arr)
            .unwrap();

        let labels = clusters.as_single_targets();

        let mut cluster_counts = std::collections::HashMap::new();
        for label in labels.iter() {
            *cluster_counts.entry(label).or_insert(0) += 1;
        }

        // (デバッグ用出力はそのまま残しておくと便利です)
        println!("--- Detected Clusters (Before Filtering) ---");
        for (label_opt, count) in cluster_counts.iter() {
            match label_opt {
                Some(id) => println!("  Cluster {}: {} points", id, count),
                None => println!("  Noise: {} points", count),
            }
        }
        println!("----------------------------------------------");

        // --- 後処理のフィルタリング ---
        // (2) の「合計サイズ」パラメータ (1500) を使う
        // let large_clusters: Vec<_> = cluster_counts
        //     .iter()
        //     .filter(|(_, count)| **count >= filter_total_min_size) // ★ 1500 でフィルタ
        //     .collect();

        let min_height = 1.0; // 0.9m以上
        let large_clusters: Vec<_> = cluster_counts
            .iter()
            .filter(|(label_opt, count)| {
                if **count < filter_total_min_size {
                    return false;
                }

                if label_opt.is_none() {
                    return false;
                }

                let cluster_z_values: Vec<f32> = labels
                    .iter()
                    .enumerate()
                    .filter_map(|(idx, lbl)| {
                        if lbl == **label_opt {
                            Some(points[idx].z)
                        } else {
                            None
                        }
                    })
                    .collect();

                if cluster_z_values.is_empty() {
                    return false;
                }

                // z軸の最大値と最小値を計算
                let z_min = cluster_z_values
                    .iter()
                    .copied()
                    .fold(f32::INFINITY, f32::min);
                let z_max = cluster_z_values
                    .iter()
                    .copied()
                    .fold(f32::NEG_INFINITY, f32::max);
                let height = z_max - z_min;

                // 高さが0.9m以上かチェック
                height >= min_height
            }) // ★ 1500 でフィルタ
            .collect();

        // --- 保存処理 (以降は変更不要) ---
        println!(
            "Found {} large clusters (>= {} points)",
            large_clusters.len(),
            filter_total_min_size
        );

        for (label_opt, point_count) in large_clusters {
            if let Some(id) = *label_opt {
                // (cluster_indices と cluster_points の取得)
                // ... (省略) ...
                let cluster_indices: Vec<usize> = labels
                    .iter()
                    .enumerate()
                    .filter_map(
                        |(idx, lbl)| {
                            if lbl == *label_opt { Some(idx) } else { None }
                        },
                    )
                    .collect();

                // let cluster_points: Vec<PointXYZT> = cluster_indices
                //     .iter()
                //     .map(|&idx| points[idx].clone())
                //     .collect();
                let cluster_points: Vec<PointXYZ> = cluster_indices
                    .iter()
                    .map(|&idx| points[idx].clone())
                    .collect();

                println!("Clustering took: {:?}", start.elapsed());

                println!("Saving Cluster {} ({} points)", id, cluster_points.len());

                let filename = format!("H927_cluster_{}_frame_{}.pcd", id, count);

                match save_pcd_only_xyz(&cluster_points, SAVE_DIR, &filename) {
                    Ok(_) => println!("  Saved cluster point cloud to {}", filename),
                    Err(e) => eprintln!("  Failed to save cluster point cloud: {:?}", e),
                }
            } else {
                println!("Ignoring large noise cluster ({} points)", point_count);
            }
        }

        count += 1;
    }

    Ok(())
}

async fn load_filenames(dir_path: &str) -> Result<Vec<PathBuf>> {
    let mut entries = fs::read_dir(dir_path).await?;
    let mut filenames = Vec::new();

    while let Some(entry) = entries.next().await {
        let entry = entry?;
        let path = entry.path();
        if path.is_file().await {
            filenames.push(path);
        }
    }

    let re = Regex::new(r"overlapped_frame_(\d+)\_subtracted.pcd$").unwrap();
    filenames.sort_by_key(|path| {
        path.to_str()
            .and_then(|s| re.captures(s))
            .and_then(|cap| cap.get(1))
            .and_then(|m| m.as_str().parse::<u32>().ok())
            .unwrap()
    });

    Ok(filenames)
}

// async fn transform_pcd_to_array2(
//     points: &[PointXYZT],
// ) -> Array2<f64> {
//     let mut points_arr = Array2::<f64>::zeros((points.len(), 3));
//     for (i, p) in points.iter().enumerate() {
//         points_arr[[i, 0]] = p.x as f64;
//         points_arr[[i, 1]] = p.y as f64;
//         points_arr[[i, 2]] = p.z as f64;
//     }
//     points_arr
// }

async fn transform_pcd_to_array2(points: &[PointXYZ]) -> Array2<f64> {
    let mut points_arr = Array2::<f64>::zeros((points.len(), 3));
    for (i, p) in points.iter().enumerate() {
        points_arr[[i, 0]] = p.x as f64;
        points_arr[[i, 1]] = p.y as f64;
        points_arr[[i, 2]] = p.z as f64;
    }
    points_arr
}
