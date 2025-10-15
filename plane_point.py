import open3d as o3d
import numpy as np

# Generate random points on a plane z = 0.5x + 0.2y + 0.1

def plane_point_cloud(filename):
    x = np.random.uniform(-1, 1, 500)
    y = np.random.uniform(-1, 1, 500)
    z = 0.5 * x + 0.2 * y + 0.1

    points = np.vstack((x, y, z)).T

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)

    o3d.io.write_point_cloud(filename, pcd)
    print("✅ Saved point cloud to plane.ply")

def cube_point_cloud(filename):
    mesh = o3d.geometry.TriangleMesh.create_box(width=1.0, height=1.0, depth=1.0)

    # Sample points on surface
    pcd = mesh.sample_points_poisson_disk(number_of_points=2000)

    o3d.io.write_point_cloud("cube.ply", pcd)
    print("✅ Saved point cloud to cube.ply")

def sphere_point_cloud(filename):
    center = np.array([0, 0, 0])
    radius = 1.0

    # Generate random points on sphere
    phi = np.random.uniform(0, np.pi, 1000)
    theta = np.random.uniform(0, 2*np.pi, 1000)
    x = radius * np.sin(phi) * np.cos(theta)
    y = radius * np.sin(phi) * np.sin(theta)
    z = radius * np.cos(phi)

    points = np.vstack((x, y, z)).T

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    o3d.io.write_point_cloud("sphere.ply", pcd)
    print("✅ Saved point cloud to sphere.ply")



def ransac_forward(filename):
    pcd = o3d.io.read_point_cloud(filename)
    plane_model, inliers = pcd.segment_plane(
        distance_threshold=0.01,
        ransac_n = 3,
        num_iterations=1000
    )

    [a,b,c,d]  = plane_model
    print(f"Plane equation: {a:.4f}x + {b:.4f}y + {c:.4f}z + {d:.4f} = 0")
    return plane_model



