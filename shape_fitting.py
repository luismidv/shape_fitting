"""
Simplified, Practical Pipeline (All Point Clouds)
Step 1. Clean each point cloud with RANSAC plane segmentation

We use RANSAC to remove background noise and isolate the main object faces.
This keeps only the relevant geometric surfaces.
"""

import open3d as o3d
import numpy as np

def clean_with_ransac(pcd, distance_threshold=0.005):
    planes = []
    remaining = pcd
    for _ in range(6):  # up to 6 faces for a cube-like object
        plane_model, inliers = remaining.segment_plane(
            distance_threshold=distance_threshold,
            ransac_n=3,
            num_iterations=1000
        )
        inlier_cloud = remaining.select_by_index(inliers)
        planes.append(inlier_cloud)
        remaining = remaining.select_by_index(inliers, invert=True)
    # Merge planes (denoised shape)
    merged = planes[0]
    for p in planes[1:]:
        merged += p
    return merged

"""
Step 2. Get bounding boxes directly from point clouds

Instead of reconstructing equations, compute bounding boxes — which are geometric and easy to compare.
"""

def get_obb(pcd):
    return pcd.get_oriented_bounding_box()

def get_aabb(pcd):
    return pcd.get_axis_aligned_bounding_box()

"""
Step 3. Check fit (containment test)

We can check if all object points lie within the shelf bounding box.
"""

def check_pointcloud_fit(object_pcd, shelf_pcd):
    obb_obj = object_pcd.get_oriented_bounding_box()
    obb_shelf = shelf_pcd.get_oriented_bounding_box()

    # Get object points in world coordinates
    points = np.asarray(object_pcd.points)

    # Transform into shelf's local frame
    R_inv = obb_shelf.R.T
    local_points = (R_inv @ (points - obb_shelf.center).T).T

    # Check bounds
    half_extent = obb_shelf.extent / 2.0
    fits = np.all(np.abs(local_points) <= (half_extent + 1e-3))

    return fits

#Step 4. Visualize and confirm
o3d.visualization.draw_geometries([
    object_pcd.paint_uniform_color([1, 0, 0]),
    shelf_pcd.paint_uniform_color([0, 1, 0])
])