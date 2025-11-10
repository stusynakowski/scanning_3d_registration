# load the scan representation

import open3d as o3d
import numpy as np


import copy 

def load_ply(path: str):
    mesh = o3d.io.read_triangle_mesh(path)
    if mesh is not None and not mesh.is_empty() and len(mesh.triangles) > 0:
        mesh.compute_vertex_normals()
    #geometries.append(mesh)
    else:
        pcd = o3d.io.read_point_cloud(path)
    if pcd is None or pcd.is_empty():
        raise ValueError(f"Could not load a mesh or point cloud from: {path}")
    if not pcd.has_normals():
        pcd.estimate_normals(
            search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.02, max_nn=30)
        )
    #geometries.append(pcd)
    return pcd



def detect_plane(pcd):

    plane_model, inliers = pcd.segment_plane(distance_threshold=0.02,
                                             ransac_n=3,
                                             num_iterations=200)
    return plane_model, inliers


def create_plane_mesh(center, normal, width=0.6, height=0.6, color=(1.0, 0.0, 0.0)):
    normal = np.asarray(normal, dtype=float)
    normal /= np.linalg.norm(normal)

    # Pick any vector not parallel to normal to build a basis
    ref = np.array([0.0, 0.0, 1.0]) if abs(normal[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    u = np.cross(normal, ref)
    u /= np.linalg.norm(u)
    v = np.cross(normal, u)

    hw, hh = width / 2.0, height / 2.0
    c = np.asarray(center, dtype=float)
    corners = np.array([
        c - hw * u - hh * v,
        c + hw * u - hh * v,
        c + hw * u + hh * v,
        c - hw * u + hh * v,
    ])

    mesh = o3d.geometry.TriangleMesh()
    mesh.vertices = o3d.utility.Vector3dVector(corners)
    mesh.triangles = o3d.utility.Vector3iVector(np.array([[0, 1, 2], [0, 2, 3]]))
    mesh.compute_vertex_normals()
    mesh.paint_uniform_color(color)
    return mesh



def distinguish_plane_points(pcd, inliers, template=False):

    if template:
        template_color=[0.0, 0.0, 1.0]
    else:
        template_color=[1.0, 0.0, 0.0]

    plane_cloud = pcd.select_by_index(inliers)
    plane_cloud.paint_uniform_color([0.0, 0, 1.0])
    non_plane_cloud = pcd.select_by_index(inliers, invert=True)


    non_plane_cloud.paint_uniform_color( template_color)
    #o3d.visualization.draw_geometries([plane_cloud, non_plane_cloud])
    return plane_cloud, non_plane_cloud




#def icp_transformation(template_pcd, new_scan_pcd):



    
    

#  --------------------------------------------------------------
# 
# 
#  --------------------------------------------------------------



sample_scan1 = "./sample_scans/Candle_1.ply"
sample_scan2 = "./sample_scans/Candle_2.ply"



all_geometries = [load_ply(sample_scan1), load_ply(sample_scan2)]


all_planes =list()
objects_of_interest=list()







for i, geometry in enumerate(all_geometries):
    #print(geometry)
    #print(np.asarray(geometry.points).shape)
    current_plane_model, inliers = detect_plane(geometry)
    #draw_plane_inliers(geometry, inliers)

    if i ==0:
        template=True
    else:
        template=False

    plane_points,non_plane_points = distinguish_plane_points(geometry, inliers, template=template)
    all_planes.append(plane_points)
    objects_of_interest.append(non_plane_points)
    

    #planes.append(current_plane)




# def object_

# de



#def

#all_geometries = [load_ply(sample_scan1)] #, load_ply(sample_scan2)]


#  





#sample_scan1 = "./sample_scans/Candle_1.ply"
'''
mesh = o3d.io.read_triangle_mesh(str(sample_scan1))
geometries = []

if mesh is not None and not mesh.is_empty() and len(mesh.triangles) > 0:
    mesh.compute_vertex_normals()
    geometries.append(mesh)
else:
    pcd = o3d.io.read_point_cloud(sample_scan1)
    if pcd is None or pcd.is_empty():
        raise ValueError(f"Could not load a mesh or point cloud from: {path}")
    if not pcd.has_normals():
        pcd.estimate_normals(
            search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.02, max_nn=30)
        )
    geometries.append(pcd)

''' 


# Add a small coordinate frame for reference

#cl, ind = pcd.remove_radius_outlier(nb_points=16, radius=1.0)
#pcd = pcd.select_by_index(ind)

#geometries.append(o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.1))

threshold = 2
trans_init = np.asarray([[1, 0, 0, 0 ],
                         [0, 1, 0, 0],
                         [0, 0, 1, 0], 
                         [0, 0, 0, 1]])





# registraion

mu, sigma = 0, 0.1  # mean and standard deviation
loss = o3d.pipelines.registration.TukeyLoss(k=sigma)
print("Using robust loss:", loss)
p2l = o3d.pipelines.registration.TransformationEstimationPointToPlane(loss)
reg_p2l = o3d.pipelines.registration.registration_icp(objects_of_interest[1], objects_of_interest[0],
                                                      threshold, trans_init,
                                                      p2l)

#target_object=objects_of_interest[1]

new_object=copy.deepcopy(objects_of_interest[1])
registered_objects= objects_of_interest#.copy()
registered_objects.append(new_object.transform(reg_p2l.transformation))
registered_objects[2].paint_uniform_color([0,1,0])
o3d.visualization.draw_geometries(
    registered_objects,
    window_name=f"both scans",
    width=1280,
    height=800,
    left=100,
    top=100,
    mesh_show_back_face=True,
)


