import open3d as o3d
import glob
import os

# Folder containing all georeferenced PCD files
pcd_folder = 'pcd_georeferenced'  # Change if needed
output_file = 'global_map.pcd'

# Make sure the folder exists
if not os.path.exists(pcd_folder):
    print(f"[❌] Folder '{pcd_folder}' not found.")
    exit(1)

# Get all .pcd files sorted by name
pcd_files = sorted(glob.glob(os.path.join(pcd_folder, '*.pcd')))

if not pcd_files:
    print(f"[❌] No .pcd files found in '{pcd_folder}'")
    exit(1)

# Combine all point clouds
combined_pcd = o3d.geometry.PointCloud()
print(f"[ℹ️] Found {len(pcd_files)} .pcd files. Merging...")

for f in pcd_files:
    pcd = o3d.io.read_point_cloud(f)
    combined_pcd += pcd

# Save to a global PCD file
o3d.io.write_point_cloud(output_file, combined_pcd)
print(f"[✅] Merged map saved as: {output_file}")
