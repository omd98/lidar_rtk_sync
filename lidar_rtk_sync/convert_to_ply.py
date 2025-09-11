import open3d as o3d
import numpy as np

pcd = o3d.io.read_point_cloud("georefrence/georeferenced_scan_1756888638.8.pcd")
o3d.io.write_point_cloud("georefrence/georeferenced_scan_1756888638.8.ply", pcd)

# def remove_invalid_points(input_file, output_file, max_abs=1e2):
#     # Load PCD
#     pcd = o3d.io.read_point_cloud(input_file)
#     points = np.asarray(pcd.points)

#     # Keep only finite values
#     mask = np.isfinite(points).all(axis=1)

#     mask &= (np.abs(points) < max_abs).all(axis=1)

#     clean_points = points[mask]

#     # Create cleaned cloud
#     clean_pcd = o3d.geometry.PointCloud()
#     clean_pcd.points = o3d.utility.Vector3dVector(clean_points)

#     # Preserve colors if present
#     # if pcd.has_colors():
#     #     colors = np.asarray(pcd.colors)[mask]
#     #     clean_pcd.colors = o3d.utility.Vector3dVector(colors)

#     o3d.io.write_point_cloud(output_file, clean_pcd)
#     print(f"✅ Cleaned cloud saved: {output_file}")
#     print(f"   Original points: {len(points)}, Cleaned points: {len(clean_points)}")
    
#     return clean_pcd
#     # Save



# if __name__ == "__main__":
#     input_file = "georefrence/scan_1756888648.4.pcd"   # change to your file
#     output_file = "georefrence/scan_1756888648.4_cleaned.pcd"
#     clean_pcd = remove_invalid_points(input_file, output_file, max_abs=1e6)
#     o3d.io.write_point_cloud("georefrence/scan_1756888648.4.ply", clean_pcd)