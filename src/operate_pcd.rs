use anyhow::{Context, Result};
use pcd_rs::{PcdDeserialize, PcdSerialize, Reader, WriterInit};

#[derive(Clone, Debug, PcdDeserialize, PcdSerialize)]
pub struct PointXYZT {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub timestamp: f64,
}

#[derive(Clone, Debug, PcdDeserialize, PcdSerialize)]
pub struct PointXYZ {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

pub fn save_pcd(points: &[PointXYZT], save_dir: &str, filename: &str) -> Result<()> {
    let save_path = format!("{}/{}", save_dir, filename);
    let mut writer = WriterInit {
        width: 1,
        height: points.len() as u64,
        viewpoint: Default::default(),
        data_kind: pcd_rs::DataKind::Ascii,
        schema: None,
    }
    .create(&save_path)
    .context("Failed to create PCD file")?;

    for p in points {
        writer
            .push(p)
            .context("Failed to write point to PCD file")?;
    }
    writer
        .finish()
        .context("Failed to finish writing PCD file")?;

    Ok(())
}

pub fn save_pcd_only_xyz(points: &[PointXYZ], save_dir: &str, filename: &str) -> Result<()> {
    let save_path = format!("{}/{}", save_dir, filename);
    let mut writer = WriterInit {
        width: 1,
        height: points.len() as u64,
        viewpoint: Default::default(),
        data_kind: pcd_rs::DataKind::Ascii,
        schema: None,
    }
    .create(&save_path)
    .context("Failed to create PCD file")?;

    for p in points {
        writer
            .push(p)
            .context("Failed to write point to PCD file")?;
    }
    writer
        .finish()
        .context("Failed to finish writing PCD file")?;

    Ok(())
}

pub fn load_pcd_xyz(file_path: &str) -> Result<Vec<PointXYZT>> {
    let reader = match Reader::open(file_path) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("Failed to open PCD file: {}", e);
            return Err(anyhow::anyhow!("Failed to open PCD file: {}", e));
        }
    };

    let points: Vec<PointXYZT> = match reader.collect() {
        Ok(p) => p,
        Err(e) => {
            eprintln!("Failed to read PCD data: {}", e);
            return Err(anyhow::anyhow!("Failed to read PCD data: {}", e));
        }
    };

    Ok(points)
}

pub fn load_pcd_only_xyz(file_path: &str) -> Result<Vec<PointXYZ>> {
    let reader = match Reader::open(file_path) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("Failed to open PCD file: {}", e);
            return Err(anyhow::anyhow!("Failed to open PCD file: {}", e));
        }
    };

    let points: Vec<PointXYZ> = match reader.collect() {
        Ok(p) => p,
        Err(e) => {
            eprintln!("Failed to read PCD data: {}", e);
            return Err(anyhow::anyhow!("Failed to read PCD data: {}", e));
        }
    };

    Ok(points)
}
