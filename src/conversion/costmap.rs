use common::CostMap;
use crate::conversion::ros_time_to_core;
use crate::msg::nav_msgs::OccupancyGrid;

pub fn occupancy_grid_to_core(grid: &OccupancyGrid) -> Result<CostMap, String> {
    let width = grid.info.width as usize;
    let height = grid.info.height as usize;
    let resolution = grid.info.resolution;

    if width == 0 || height == 0 {
        return Err("OccupancyGrid has zero size".to_string());
    }

    if !resolution.is_finite() || resolution <= 0.0 {
        return Err(format!("Invalid map resolution: {}", resolution));
    }

    let expected_len = width
        .checked_mul(height)
        .ok_or_else(|| "OccupancyGrid size overflow".to_string())?;

    if grid.data.len() != expected_len {
        return Err(format!(
            "OccupancyGrid data length mismatch: expected {}, got {}",
            expected_len,
            grid.data.len()
        ));
    }

    let origin_x = grid.info.origin.position.x as f32;
    let origin_y = grid.info.origin.position.y as f32;

    Ok(CostMap {
        width,
        height,
        resolution: resolution.into(),
        origin_x: origin_x.into(),
        origin_y: origin_y.into(),
        costs: CostMap::convert_ros_data(grid.data.iter().copied()),
        last_update: ros_time_to_core(&grid.header.stamp),
    })
}
