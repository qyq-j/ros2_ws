#!/usr/bin/env python3
"""RGB PCD -> vertex-colored mesh in its native frame, without PGO/HBA poses."""
import argparse,json,time
from pathlib import Path
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from reconstruct_mesh import clean_mesh,save_mesh,mesh_quality,transfer_colors
from pcd_to_mesh import digest,previews


def run(input_path,output,voxel=.12,max_points=500000,depth=10,max_faces=500000,method='poisson'):
    source=Path(input_path).expanduser().resolve();out=Path(output).expanduser().resolve()
    if not source.is_file():raise ValueError('Input PCD not found')
    if out.exists():raise ValueError('Use a NEW output directory; do not mkdir it beforehand')
    if source.parent.is_relative_to(out):raise ValueError('output must not contain source')
    if not .03<=voxel<=1 or not 1000<=max_points<=800000 or not 7<=depth<=11 or not 1000<=max_faces<=1500000:raise ValueError('invalid resource/geometry bounds')
    before=digest(source);start=time.monotonic();pcd=o3d.io.read_point_cloud(str(source))
    if not pcd.has_colors():raise ValueError('This tool requires real RGB; XYZI alone is not a colored map')
    raw_points=len(pcd.points);pcd.remove_non_finite_points();pcd.remove_duplicated_points()
    if len(pcd.points)<1000:raise ValueError('Insufficient finite points')
    original=pcd;leaf=voxel
    while True:
        pcd=original.voxel_down_sample(leaf);print('Voxel',round(leaf,4),'points',len(pcd.points),flush=True)
        if len(pcd.points)<=max_points:break
        leaf*=1.2
    del original
    pcd,_=pcd.remove_statistical_outlier(nb_neighbors=24,std_ratio=2.5)
    points=np.asarray(pcd.points)
    if len(points)<1000:raise ValueError('Too few points after cleanup')
    spacing=float(np.median(cKDTree(points).query(points,k=2,workers=2)[0][:,1]));radius=float(np.clip(max(4*leaf,5*spacing),.35,1.2))
    print('Estimate normals; points',len(points),'radius',radius,flush=True)
    pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=radius,max_nn=40))
    print('Orient normals using local tangent-plane consistency; no trajectory alignment',flush=True)
    pcd.orient_normals_consistent_tangent_plane(30)
    normals=np.asarray(pcd.normals)
    if not np.isfinite(normals).all():raise ValueError('nonfinite estimated normals')
    support=float(np.clip(max(2*leaf,2.5*spacing),.15,.5));edge=float(np.clip(max(4*leaf,6*spacing),.4,1.2))
    if method=='poisson':
        print('Poisson depth',depth,'threads 2',flush=True)
        mesh,density=o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pcd,depth=depth,scale=1.02,linear_fit=True,n_threads=2)
        raw_faces=len(mesh.triangles);density=np.asarray(density);distance=cKDTree(points).query(np.asarray(mesh.vertices),workers=2)[0]
        mesh.remove_vertices_by_mask((density<np.quantile(density,.03))|(distance>support))
    else:
        radii=np.clip(spacing*np.array([1.5,2.5,4.]),.08,.6)
        mesh=o3d.geometry.TriangleMesh.create_from_point_cloud_ball_pivoting(pcd,o3d.utility.DoubleVector(radii));raw_faces=len(mesh.triangles)
    mesh=clean_mesh(mesh,points,edge,support,100);supported_faces=len(mesh.triangles)
    if supported_faces>max_faces:
        mesh=mesh.simplify_quadric_decimation(max_faces);mesh.remove_degenerate_triangles();mesh.remove_unreferenced_vertices();mesh.compute_vertex_normals()
    transfer_colors(mesh,pcd)
    out.mkdir(parents=True);o3d.io.write_point_cloud(str(out/'cloud_rgb_clean_oriented.ply'),pcd)
    files=save_mesh(mesh,out,'mesh_rgb_'+method)
    quality=mesh_quality(mesh,points)
    if not digest(source)==before:raise ValueError('Input changed during meshing')
    report=dict(source=str(source),source_sha256=before,source_unchanged=True,method=method,raw_points=raw_points,clean_points=len(points),requested_voxel_m=voxel,actual_voxel_m=leaf,
                median_nn_m=spacing,normal_radius_m=radius,normal_orientation='local tangent-plane consistency, no trajectory',depth=depth,raw_triangles=raw_faces,supported_triangles_before_simplify=supported_faces,
                source_has_rgb=True,color='RGB vertex colors; no photo UV texture',source_frame='native input coordinates; no PGO/HBA transform applied',files=files,fit_to_input_only=quality,elapsed_seconds=time.monotonic()-start,
                limitations=['Normals have no sensor-view direction constraint','Partial observed surfaces with holes; not a closed solid','Poisson may interpolate gaps despite trimming','No photo texture baking or global pose optimization'])
    (out/'mesh_report.json').write_text(json.dumps(report,indent=2));previews(pcd,mesh,out)
    print(json.dumps(report,indent=2),flush=True);print('OUTPUT='+str(out),flush=True)
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--input',required=True);p.add_argument('--output',required=True)
    p.add_argument('--voxel',type=float,default=.12);p.add_argument('--max-points',type=int,default=500000);p.add_argument('--depth',type=int,default=10);p.add_argument('--max-faces',type=int,default=500000);p.add_argument('--method',choices=['poisson','bpa'],default='poisson')
    a=p.parse_args();run(a.input,a.output,a.voxel,a.max_points,a.depth,a.max_faces,a.method)
if __name__=='__main__':main()
