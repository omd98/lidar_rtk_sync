import open3d as o3d
pcd = o3d.io.read_point_cloud("global_map.pcd")
o3d.io.write_point_cloud("global_map.ply", pcd)
