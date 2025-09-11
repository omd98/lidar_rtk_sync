#!/usr/bin/env python3
# Fixed version that avoids Open3D's translate() method
# Uses manual point translation to avoid segmentation fault

import os
import glob
import pandas as pd
import numpy as np
import sys
import traceback
from pathlib import Path

# Import Open3D with error handling
try:
    import open3d as o3d
    print(f"Open3D version: {o3d.__version__}")
except ImportError as e:
    print(f"Failed to import Open3D: {e}")
    sys.exit(1)

try:
    from pyproj import Transformer
except ImportError as e:
    print(f"Failed to import pyproj: {e}")
    sys.exit(1)

import logging

# Configure logging
def setup_logging():
    logger = logging.getLogger(__name__)
    logger.setLevel(logging.DEBUG)
    
    # Clear existing handlers
    logger.handlers.clear()
    
    # File handler
    file_handler = logging.FileHandler('georeference_debug.log')
    file_handler.setLevel(logging.DEBUG)
    
    # Console handler
    console_handler = logging.StreamHandler(sys.stdout)
    console_handler.setLevel(logging.INFO)
    
    # Formatter
    formatter = logging.Formatter('%(asctime)s - %(levelname)s - %(message)s')
    file_handler.setFormatter(formatter)
    console_handler.setFormatter(formatter)
    
    logger.addHandler(file_handler)
    logger.addHandler(console_handler)
    
    return logger

logger = setup_logging()

def manual_translate_points(points, translation):
    """
    Manually translate points by adding translation vector
    This avoids the problematic Open3D translate() method
    """
    if len(points) == 0:
        return points
        
    # Convert to numpy array if needed
    if not isinstance(points, np.ndarray):
        points = np.asarray(points)
    
    # Ensure translation is numpy array
    translation = np.asarray(translation)
    
    # Validate shapes
    if points.shape[1] != 3:
        raise ValueError(f"Points must have 3 dimensions, got {points.shape[1]}")
    if translation.shape[0] != 3:
        raise ValueError(f"Translation must have 3 dimensions, got {translation.shape[0]}")
    
    # Apply translation
    translated_points = points + translation
    
    return translated_points

def safe_read_point_cloud(pcd_file):
    """Safely read point cloud without using problematic methods"""
    try:
        logger.debug(f"Reading PCD file: {pcd_file}")
        
        # Check file exists and is readable
        if not os.path.exists(pcd_file):
            logger.error(f"File does not exist: {pcd_file}")
            return None
            
        file_size = os.path.getsize(pcd_file)
        if file_size == 0:
            logger.error(f"File is empty: {pcd_file}")
            return None
            
        logger.debug(f"File size: {file_size} bytes")
        
        # Try to read the PCD file
        pcd = o3d.io.read_point_cloud(pcd_file)
        
        if pcd is None:
            logger.error(f"Open3D returned None for file: {pcd_file}")
            return None
            
        # Extract points safely
        points = np.asarray(pcd.points)
        
        if len(points) == 0:
            logger.warning(f"Empty point cloud: {pcd_file}")
            return None
            
        logger.debug(f"Successfully loaded PCD with {len(points)} points")
        
        # Check for invalid coordinates
        if np.any(np.isnan(points)) or np.any(np.isinf(points)):
            logger.warning(f"Point cloud contains NaN/Inf values: {pcd_file}")
            # Clean the data
            valid_mask = np.isfinite(points).all(axis=1)
            if np.any(valid_mask):
                points = points[valid_mask]
                logger.info(f"Cleaned point cloud: {len(points)} valid points")
                # Create new point cloud with cleaned data
                clean_pcd = o3d.geometry.PointCloud()
                clean_pcd.points = o3d.utility.Vector3dVector(points)
                return clean_pcd
            else:
                logger.error(f"No valid points found in: {pcd_file}")
                return None
        
        return pcd
        
    except Exception as e:
        logger.error(f"Failed to read PCD file {pcd_file}: {e}")
        logger.debug(f"Traceback: {traceback.format_exc()}")
        return None

def safe_write_point_cloud(output_path, points, colors=None):
    """
    Safely write point cloud using manual point creation
    Avoids problematic Open3D methods
    """
    try:
        logger.debug(f"Creating point cloud for save: {len(points)} points")
        
        # Create new point cloud
        pcd = o3d.geometry.PointCloud()
        
        # Set points
        pcd.points = o3d.utility.Vector3dVector(points)
        
        # Set colors if provided
        if colors is not None:
            pcd.colors = o3d.utility.Vector3dVector(colors)
        
        # Write to file
        logger.debug(f"Writing to: {output_path}")
        success = o3d.io.write_point_cloud(output_path, pcd)
        
        if success:
            logger.debug(f"Successfully wrote point cloud to {output_path}")
            return True
        else:
            logger.error(f"Failed to write point cloud to {output_path}")
            return False
            
    except Exception as e:
        logger.error(f"Error writing point cloud: {e}")
        logger.debug(f"Write traceback: {traceback.format_exc()}")
        return False

def process_point_cloud(pcd_file, timestamp, rtk_times, utm_x, utm_y, utm_z, ref_x, ref_y, ref_z, output_folder):
    """Process point cloud using manual translation to avoid segfault"""
    try:
        logger.debug(f"Processing file: {pcd_file}")
        logger.debug(f"Timestamp: {timestamp}")
        
        # Validate timestamp range
        if timestamp <= rtk_times[0] or timestamp >= rtk_times[-1]:
            logger.warning(f"Timestamp {timestamp} outside RTK range [{rtk_times[0]}, {rtk_times[-1]}]")
            return False

        # Find interpolation indices
        idx_after = np.searchsorted(rtk_times, timestamp)
        idx_before = idx_after - 1
        
        if idx_before < 0 or idx_after >= len(rtk_times):
            logger.error(f"Invalid interpolation indices: {idx_before}, {idx_after}")
            return False
        
        logger.debug(f"Interpolating between indices {idx_before} and {idx_after}")

        # Interpolation
        t0, t1 = rtk_times[idx_before], rtk_times[idx_after]
        
        if t1 == t0:
            logger.error("Division by zero in interpolation")
            return False
            
        alpha = (timestamp - t0) / (t1 - t0)
        
        x_interp = utm_x[idx_before] + alpha * (utm_x[idx_after] - utm_x[idx_before])
        y_interp = utm_y[idx_before] + alpha * (utm_y[idx_after] - utm_y[idx_before])
        z_interp = utm_z[idx_before] + alpha * (utm_z[idx_after] - utm_z[idx_before])
        
        logger.debug(f"Interpolated position: ({x_interp:.2f}, {y_interp:.2f}, {z_interp:.2f})")

        # Load PCD file
        pcd = safe_read_point_cloud(pcd_file)
        if pcd is None:
            return False

        # Extract points and colors
        points = np.asarray(pcd.points)
        colors = None
        if pcd.has_colors():
            colors = np.asarray(pcd.colors)
            logger.debug("Point cloud has color information")

        # Calculate translation
        # translation = np.array([x_interp - ref_x, y_interp - ref_y, z_interp - ref_z])
        translation = np.array([x_interp , y_interp , z_interp ])  # No reference subtraction

        logger.debug(f"Translation vector: [{translation[0]:.2f}, {translation[1]:.2f}, {translation[2]:.2f}]")
        
        # Validate translation
        if np.any(np.isnan(translation)) or np.any(np.isinf(translation)):
            logger.error(f"Invalid translation vector: {translation}")
            return False

        # Apply manual translation (AVOID pcd.translate() which causes segfault)
        logger.debug("Applying manual translation...")
        translated_points = manual_translate_points(points, translation)
        logger.debug("Manual translation completed successfully")

        # Save using safe write method
        output_path = os.path.join(output_folder, os.path.basename(pcd_file))
        
        if safe_write_point_cloud(output_path, translated_points, colors):
            logger.info(f"✅ Successfully processed: {os.path.basename(pcd_file)}")
            return True
        else:
            logger.error(f"❌ Failed to save: {os.path.basename(pcd_file)}")
            return False

    except Exception as e:
        logger.exception(f"Error processing {os.path.basename(pcd_file)}: {e}")
        return False

def test_manual_translation():
    """Test the manual translation method"""
    logger.info("=== Testing manual translation method ===")
    
    try:
        # Create test points
        test_points = np.array([[0.0, 0.0, 0.0], [1.0, 1.0, 1.0], [2.0, 2.0, 2.0]])
        test_translation = np.array([10.0, 20.0, 30.0])
        
        logger.info("Test 1: Manual translation...")
        translated = manual_translate_points(test_points, test_translation)
        logger.info(f"Original: {test_points[0]}")
        logger.info(f"Translated: {translated[0]}")
        logger.info("✅ Manual translation successful")
        
        logger.info("Test 2: Save test...")
        test_output = "test_manual_translation.pcd"
        if safe_write_point_cloud(test_output, translated):
            logger.info("✅ Save test successful")
            if os.path.exists(test_output):
                os.remove(test_output)
        else:
            logger.error("❌ Save test failed")
            return False
            
        return True
        
    except Exception as e:
        logger.error(f"Manual translation test failed: {e}")
        return False

def create_rotation_matrix(angle_degrees):
    """Create rotation matrix from global angle (CW from North)"""
    # Convert to radians and adjust for clockwise rotation from North
    angle_rad = np.radians(-angle_degrees)  # Negative for CW rotation
    
    # Create rotation matrix (around Z axis)
    cos_theta = np.cos(angle_rad)
    sin_theta = np.sin(angle_rad)
    
    R = np.array([
        [cos_theta, -sin_theta, 0],
        [sin_theta, cos_theta, 0],
        [0, 0, 1]
    ])
    
    return R

def georeference_pcd_with_orientation(pcd_file, timestamp, global_angle, rtk_times, utm_x, utm_y, utm_z, output_path):
    """Process single PCD file with orientation"""
    try:
        logger.debug(f"Processing file: {pcd_file}")
        logger.debug(f"Timestamp: {timestamp}")
        logger.debug(f"Global angle: {global_angle}°")
        
        # Load PCD file
        pcd = safe_read_point_cloud(pcd_file)
        if pcd is None:
            return False

        # Get interpolated position
        idx_after = np.searchsorted(rtk_times, timestamp)
        idx_before = idx_after - 1
        
        if idx_before < 0 or idx_after >= len(rtk_times):
            logger.error(f"Timestamp {timestamp} outside RTK range")
            return False
        
        # Interpolation
        t0, t1 = rtk_times[idx_before], rtk_times[idx_after]
        alpha = (timestamp - t0) / (t1 - t0)
        
        x_interp = utm_x[idx_before] + alpha * (utm_x[idx_after] - utm_x[idx_before])
        y_interp = utm_y[idx_before] + alpha * (utm_y[idx_after] - utm_y[idx_before])
        z_interp = utm_z[idx_before] + alpha * (utm_z[idx_after] - utm_z[idx_before])

        # Get points and create rotation matrix
        points = np.asarray(pcd.points)
        R = create_rotation_matrix(global_angle)
        
        # Apply rotation
        rotated_points = np.dot(points, R.T)
        
        # Apply translation
        translation = np.array([x_interp, y_interp, z_interp])
        transformed_points = manual_translate_points(rotated_points, translation)
        
        # Get colors if available
        colors = np.asarray(pcd.colors) if pcd.has_colors() else None
        
        # Save transformed point cloud
        logger.info(f"Transformed bounds: min={transformed_points.min(axis=0)}, max={transformed_points.max(axis=0)}")
        logger.info("Saving transformed point cloud...")
        
        return safe_write_point_cloud(output_path, transformed_points, colors)
        
    except Exception as e:
        logger.exception(f"Error processing {pcd_file}: {e}")
        return False

def main():
    """Main function for single PCD georeferencing with orientation"""
    try:
        logger.info("=== PCD Georeferencing with Orientation ===")
        logger.info(f"Python version: {sys.version}")
        logger.info(f"Open3D version: {o3d.__version__}")
        
        # Direct variable assignments
        pcd_file = '/home/leggeed/dbh_PostProcess/PCD/v01_busstation/pcd_timestamp/scan_1756888638.8.pcd'
        rtk_csv = '/home/leggeed/legged_ws/bags/v01_bustation/RTK_records/03-09/ublox_log_20250903_163651.csv'
        output_dir = 'georefrence/'
        angle = 205.0  # Global angle in degrees (CW from North)
        timestamp = 1756888638.8

        # Create output directory if it doesn't exist
        os.makedirs(output_dir, exist_ok=True)
        
        # Set output path
        base_name = os.path.splitext(os.path.basename(pcd_file))[0]
        output_path = os.path.join(output_dir, f"georeferenced_{base_name}.pcd")
        
        logger.info(f"Input PCD: {pcd_file}")
        logger.info(f"Output PCD: {output_path}")
        logger.info(f"Timestamp: {timestamp}")
        logger.info(f"Global angle: {angle}°")
        logger.info(f"RTK CSV: {rtk_csv}")

        # Load RTK data
        df = pd.read_csv(rtk_csv)
        logger.info(f"Loaded RTK data with {len(df)} records")

        if df.empty:
            logger.error("RTK CSV file is empty")
            return 1

        # Extract RTK data
        rtk_times = df['timestamp'].to_numpy()
        lats = df['lat'].to_numpy()
        lons = df['lon'].to_numpy()
        alts = df['height'].to_numpy()

        # UTM conversion (assuming zone 48N for Malaysia)
        transformer = Transformer.from_crs("epsg:4326", "epsg:32648", always_xy=True)
        utm_x, utm_y = transformer.transform(lons, lats)
        utm_z = alts.copy()
        
        # Process the PCD file
        success = georeference_pcd_with_orientation(
            pcd_file, timestamp, angle, 
            rtk_times, utm_x, utm_y, utm_z, output_path
        )
        
        if success:
            logger.info("🎉 Georeferencing completed successfully!")
            return 0
        else:
            logger.error("❌ Georeferencing failed!")
            return 1

    except Exception as e:
        logger.exception("Fatal error occurred")
        return 1

if __name__ == "__main__":
    exit_code = main()
    logger.info(f"Script finished with exit code: {exit_code}")
    sys.exit(exit_code)