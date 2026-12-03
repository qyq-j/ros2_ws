#!/usr/bin/env python3
"""Mesh a PGO/HBA map using its own optimized poses/patches; no 3DGS required."""
import argparse,json,time,hashlib,os
from pathlib import Path
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from reconstruct_mesh import clean_mesh,save_mesh,mesh_quality,transfer_colors


def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(1024*1024),b''):h.update(b)
    return h.hexdigest()


def load_poses(root):
    result=[]
    for line in (root/'poses.txt').read_text().splitlines():
        if not line.strip() or line.lstrip().startswith('#'):continue
        a=line.split()
        if len(a)!=8:raise ValueError('poses.txt must have filename x y z qw qx qy qz')
        v=np.asarray(a[1:],dtype=float)
        if not np.isfinite(v).all() or np.linalg.norm(v[3:])<1e-8:raise ValueError('invalid keyframe pose')
        patch=(root/'patches'/a[0]).resolve()
        if not patch.is_relative_to(root/'patches') or not patch.is_file():raise ValueError('invalid/missing patch '+a[0])
        R=Rotation.from_quat(np.roll(v[3:],-1)).as_matrix();result.append((patch,R,v[:3]))
    if not result:raise ValueError('no optimized poses')
    return result


def observer_origins(points,poses,tolerance):
    tree=cKDTree(points);best=np.full(len(points),np.inf);origin=np.zeros_like(points)
    for i,(path,R,position) in enumerate(poses):
        patch=o3d.io.read_point_cloud(str(path));xyz=np.asarray(patch.points)
        world=xyz@R.T+position
        d,index=tree.query(world,k=1,workers=2);good=d<tolerance;index=index[good]
        if len(index):
            dist2=np.sum((points[index]-position)**2,axis=1)
            order=np.lexsort((dist2,index));ids=index[order];_,first=np.unique(ids,return_index=True)
            ids=ids[first];dist2=dist2[order][first];improved=dist2<best[ids]
            use=ids[improved];best[use]=dist2[improved];origin[use]=position
        if (i+1)%100==0:print('Pose/patch normal association',i+1,'/',len(poses),flush=True)
    matched=np.isfinite(best)
    if not matched.all():
        centers=np.asarray([x[2] for x in poses]);_,j=cKDTree(centers).query(points[~matched],workers=2);origin[~matched]=centers[j]
    return origin,float(matched.mean())


def previews(pcd,mesh,out):
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    points=np.asarray(pcd.points);lo=points.min(0);hi=points.max(0)
    display=mesh.simplify_quadric_decimation(100000) if len(mesh.triangles)>100000 else mesh
    v=np.asarray(display.vertices);f=np.asarray(display.triangles)
    normals=np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]]);normals/=np.maximum(np.linalg.norm(normals,axis=1,keepdims=True),1e-12)
    rgb=np.asarray(display.vertex_colors)[f].mean(axis=1);light=np.array([.3,-.5,1.]);light/=np.linalg.norm(light);rgb*=.5+.5*np.abs(normals@light[:,None])
    for elevation,azimuth,name in [(28,-60,'overview'),(70,-90,'top')]:
        fig=plt.figure(figsize=(14,7),dpi=140)
        for i,label in enumerate(['Source cloud (display subset)','Supported mesh (simplified preview)']):
            ax=fig.add_subplot(1,2,i+1,projection='3d')
            if i==0:
                ids=np.linspace(0,len(points)-1,min(60000,len(points)),dtype=int);ax.scatter(*points[ids].T,c=points[ids,2],cmap='terrain',s=.2,depthshade=False)
            else:ax.add_collection3d(Poly3DCollection(v[f],facecolors=np.clip(rgb,0,1),edgecolors='none',linewidths=0))
            ax.set_xlim(lo[0],hi[0]);ax.set_ylim(lo[1],hi[1]);ax.set_zlim(lo[2],hi[2]);ax.set_box_aspect(hi-lo);ax.view_init(elevation,azimuth);ax.set_title(label);ax.set_xlabel('X / m');ax.set_ylabel('Y / m');ax.set_zlabel('Z / m')
        fig.tight_layout();fig.savefig(out/('preview_'+name+'.png'));plt.close(fig)


def run(map_dir,output,voxel=.15,max_points=800000,depth=10,max_faces=500000):
    root=Path(map_dir).expanduser().resolve();source=root/'map.pcd';out=Path(output).expanduser().resolve()
    if not source.is_file():raise ValueError('Expected '+str(source))
    if out.exists():raise ValueError('Use a NEW output directory')
    if not .03<=voxel<=1 or not 10000<=max_points<=1500000 or not 7<=depth<=11 or not 10000<=max_faces<=1500000:raise ValueError('invalid resource/geometry bounds')
    poses=load_poses(root);hashes={'map.pcd':digest(source),'poses.txt':digest(root/'poses.txt')}
    out.mkdir(parents=True);start=time.monotonic()
    pcd=o3d.io.read_point_cloud(str(source));raw_count=len(pcd.points);source_rgb=pcd.has_colors()
    pcd.remove_non_finite_points();pcd.remove_duplicated_points()
    original=pcd;leaf=voxel
    while True:
        pcd=original.voxel_down_sample(leaf);print('Voxel',round(leaf,4),'points',len(pcd.points),flush=True)
        if len(pcd.points)<=max_points:break
        leaf*=1.2
    del original
    pcd,_=pcd.remove_statistical_outlier(nb_neighbors=24,std_ratio=2.5)
    if len(pcd.points)<1000:raise ValueError('too few points after cleanup')
    points=np.asarray(pcd.points);origins,match=observer_origins(points,poses,leaf*1.3)
    print('Optimized pose/patch match fraction',match,flush=True)
    if match<.95:raise ValueError('map/poses/patches are inconsistent; matching fraction below 95%')
    normal_radius=float(np.clip(4*leaf,.5,1.2));pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=normal_radius,max_nn=40))
    normals=np.asarray(pcd.normals).copy();normals[np.einsum('ij,ij->i',normals,origins-points)<0]*=-1;pcd.normals=o3d.utility.Vector3dVector(normals)
    if not source_rgb:pcd.paint_uniform_color([.65,.68,.72])
    o3d.io.write_point_cloud(str(out/'cloud_clean_oriented.ply'),pcd)
    dist=cKDTree(points).query(points,k=2,workers=2)[0][:,1];spacing=float(np.median(dist))
    support=float(np.clip(max(2*leaf,2.5*spacing),.2,.5));edge=float(np.clip(max(4*leaf,6*spacing),.6,1.2))
    print('Poisson depth',depth,'threads 2; points',len(points),'support',support,'edge',edge,flush=True)
    mesh,density=o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pcd,depth=depth,scale=1.02,linear_fit=True,n_threads=2)
    density=np.asarray(density);distance=cKDTree(points).query(np.asarray(mesh.vertices),workers=2)[0]
    raw_vertices=len(mesh.vertices);raw_faces=len(mesh.triangles)
    mesh.remove_vertices_by_mask((density<np.quantile(density,.03))|(distance>support))
    mesh=clean_mesh(mesh,points,edge,support,200);supported_faces=len(mesh.triangles)
    if supported_faces>max_faces:
        mesh=mesh.simplify_quadric_decimation(max_faces);mesh.remove_degenerate_triangles();mesh.remove_unreferenced_vertices();mesh.compute_vertex_normals()
    transfer_colors(mesh,pcd)
    name='mesh_color' if source_rgb else 'mesh_geometry'
    files=save_mesh(mesh,out,name);quality=mesh_quality(mesh,points)
    for name_source,value in hashes.items():assert digest(root/name_source)==value,'source changed during meshing'
    report=dict(source=str(source),source_hashes=hashes,raw_points=raw_count,clean_points=len(points),optimized_keyframes=len(poses),normal_origin_match_fraction=match,
                requested_voxel_m=voxel,actual_voxel_m=leaf,normal_radius_m=normal_radius,median_nn_m=spacing,depth=depth,support_limit_m=support,edge_limit_m=edge,
                raw_poisson_vertices=raw_vertices,raw_poisson_triangles=raw_faces,supported_triangles_before_simplify=supported_faces,
                source_has_rgb=source_rgb,color_description='source RGB vertex colors' if source_rgb else 'uniform display material; intensity is NOT RGB',
                files=files,fit_to_input_only=quality,source_unchanged=True,elapsed_seconds=time.monotonic()-start,
                limitations=['Open observed surfaces, not a watertight solid','No photo texture or color recovery from intensity','Mesh fitting error is not absolute SLAM accuracy'])
    (out/'mesh_report.json').write_text(json.dumps(report,indent=2))
    previews(pcd,mesh,out)
    print(json.dumps(report,indent=2),flush=True);print('OUTPUT='+str(out),flush=True)
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--map-dir',required=True);p.add_argument('--output',required=True)
    p.add_argument('--voxel',type=float,default=.15);p.add_argument('--max-points',type=int,default=800000);p.add_argument('--depth',type=int,default=10);p.add_argument('--max-faces',type=int,default=500000)
    a=p.parse_args();run(a.map_dir,a.output,a.voxel,a.max_points,a.depth,a.max_faces)
if __name__=='__main__':main()
