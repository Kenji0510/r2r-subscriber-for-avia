// use anyhow::Result;
// use async_std::{fs, path::PathBuf, stream::StreamExt};
// use r2r_subsc::operate_pcd::{PointXYZT, load_pcd_xyz, save_pcd};
// use regex::Regex;

// const U011_SAVE_DIR: &str = "data/output/U011";
// const X621_SAVE_DIR: &str = "data/output/X621";

// const TRANSFORM_MATRIX: [[f32; 4]; 4] = [
//     [-0.682926, 0.012863, -0.730375, 6.316483],
//     [0.033874, -0.998212, -0.049254, -0.816730],
//     [-0.729702, -0.058378, 0.681269, 2.811927],
//     [0.000000, 0.000000, 0.000000, 1.000000],
// ];

// const SAVE_DIR: &str = "data/output/overlapped";

// #[tokio::main]
// async fn main() -> Result<()> {
//     let u011_dir = load_filenames(U011_SAVE_DIR).await?;
//     let x621_dir = load_filenames(X621_SAVE_DIR).await?;

//     println!("U011 files:");
//     for file in u011_dir.clone() {
//         println!("{:?}", file);
//     }

//     println!("X621 files:");
//     for file in x621_dir.clone() {
//         println!("{:?}", file);
//     }

//     let file_num = u011_dir.len().min(x621_dir.len());

//     for i in 0..(file_num / 2) {
//         let u011_pcd_0 = match load_pcd_xyz(u011_dir[i].to_str().unwrap()) {
//             Ok(p) => p,
//             Err(e) => {
//                 eprintln!("Failed to load U011 PCD file: {:?}", e);
//                 continue;
//             }
//         };
//         let u011_pcd_1 = match load_pcd_xyz(u011_dir[i + 1].to_str().unwrap()) {
//             Ok(p) => p,
//             Err(e) => {
//                 eprintln!("Failed to load U011 PCD file: {:?}", e);
//                 continue;
//             }
//         };
//         let x621_pcd_0 = match load_pcd_xyz(x621_dir[i].to_str().unwrap()) {
//             Ok(p) => p,
//             Err(e) => {
//                 eprintln!("Failed to load X621 PCD file: {:?}", e);
//                 continue;
//             }
//         };
//         let x621_pcd_1 = match load_pcd_xyz(x621_dir[i + 1].to_str().unwrap()) {
//             Ok(p) => p,
//             Err(e) => {
//                 eprintln!("Failed to load X621 PCD file: {:?}", e);
//                 continue;
//             }
//         };

//         // Transform point clouds
//         let u011_pcd_0_transformed = transform_pointcloud(&u011_pcd_0, &TRANSFORM_MATRIX);
//         let u011_pcd_1_transformed = transform_pointcloud(&u011_pcd_1, &TRANSFORM_MATRIX);

//         // Overlap each pcd
//         let mut overlapped_pcd = Vec::new();
//         overlapped_pcd.extend(u011_pcd_0_transformed);
//         overlapped_pcd.extend(u011_pcd_1_transformed);
//         overlapped_pcd.extend(x621_pcd_0);
//         overlapped_pcd.extend(x621_pcd_1);

//         // Save
//         let file_name = format!("overlapped_frame_{}.pcd", i);
//         match save_pcd(&overlapped_pcd, SAVE_DIR, &file_name) {
//             Ok(_) => println!("Saved {}", format!("{}/{}", SAVE_DIR, file_name)),
//             Err(e) => eprintln!("Failed to save {}: {:?}", file_name, e),
//         }
//     }

//     Ok(())
// }

// async fn load_filenames(dir_path: &str) -> Result<Vec<PathBuf>> {
//     let mut entries = fs::read_dir(dir_path).await?;
//     let mut filenames = Vec::new();

//     while let Some(entry) = entries.next().await {
//         let entry = entry?;
//         let path = entry.path();
//         if path.is_file().await {
//             filenames.push(path);
//         }
//     }

//     let re = Regex::new(r"frame_(\d+)\.pcd$").unwrap();
//     filenames.sort_by_key(|path| {
//         path.to_str()
//             .and_then(|s| re.captures(s))
//             .and_then(|cap| cap.get(1))
//             .and_then(|m| m.as_str().parse::<u32>().ok())
//             .unwrap()
//     });

//     Ok(filenames)
// }

// fn transform_pointcloud(points: &[PointXYZT], matrix: &[[f32; 4]; 4]) -> Vec<PointXYZT> {
//     points
//         .iter()
//         .map(|p| {
//             let x = matrix[0][0] * p.x + matrix[0][1] * p.y + matrix[0][2] * p.z + matrix[0][3];
//             let y = matrix[1][0] * p.x + matrix[1][1] * p.y + matrix[1][2] * p.z + matrix[1][3];
//             let z = matrix[2][0] * p.x + matrix[2][1] * p.y + matrix[2][2] * p.z + matrix[2][3];

//             PointXYZT { x, y, z, }
//         })
//         .collect()
// }
