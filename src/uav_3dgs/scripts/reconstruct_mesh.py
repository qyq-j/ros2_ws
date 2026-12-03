#!/usr/bin/env python3
"""Offline colored mesh from an ordinary XYZ/RGB PLY, not Gaussian centers."""
import argparse,json,time,hashlib,os
from pathlib import Path
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
import trimesh


def view_centers(points,capture,max_distance=.03):
    meta=json.loads((capture/'capture.json').read_text())
    rows=[json.loads(x) for x in (capture/'frames.jsonl').read_text().splitlines() if x.strip()]
    tree=cKDTree(points);centers=np.full_like(points,np.nan);best=np.full(len(points),np.inf)
    cameras=[]
    for row in rows:
        q=np.asarray(row['q_camera_world_wxyz']);from scipy.spatial.transform import Rotation
        R=Rotation.from_quat(np.roll(q,-1)).as_matrix();cam=-R.T@np.asarray(row['t_camera_world']);cameras.append(cam)
        file=(capture/row['frame_file']).resolve()
        if not file.is_relative_to(capture):raise ValueError('capture file escapes root')
        with np.load(file,allow_pickle=False) as data:xyz=data['world_xyz']
        dist,idx=tree.query(xyz,k=1,workers=2);valid=dist<max_distance;idx=idx[valid]
        # Use the nearest observing camera for each exact seed point, not one global viewpoint.
        for j in np.unique(idx):
            d=np.linalg.norm(points[j]-cam)
            if d<best[j]:best[j]=d;centers[j]=cam
    known=np.isfinite(centers).all(axis=1)
    cameras=np.asarray(cameras)
    if not len(cameras):raise ValueError('capture contains no camera poses')
    if not known.all():
        _,ids=cKDTree(cameras).query(points[~known]);centers[~known]=cameras[ids]
    return centers,int(known.sum())


def clean_mesh(mesh,points,edge_limit,support_limit,min_component):
    mesh.remove_duplicated_vertices();mesh.remove_duplicated_triangles();mesh.remove_degenerate_triangles()
    v=np.asarray(mesh.vertices);f=np.asarray(mesh.triangles)
    if not len(f):raise ValueError('reconstruction generated no faces')
    tri=v[f];edges=np.maximum.reduce([np.linalg.norm(tri[:,0]-tri[:,1],axis=1),np.linalg.norm(tri[:,1]-tri[:,2],axis=1),np.linalg.norm(tri[:,2]-tri[:,0],axis=1)])
    distance=cKDTree(points).query(tri.mean(axis=1),workers=2)[0]
    mesh.remove_triangles_by_mask((edges>edge_limit)|(distance>support_limit));mesh.remove_unreferenced_vertices()
    labels,counts,_=mesh.cluster_connected_triangles();labels=np.asarray(labels);counts=np.asarray(counts)
    if len(labels):mesh.remove_triangles_by_mask(counts[labels]<min_component);mesh.remove_unreferenced_vertices()
    mesh.remove_degenerate_triangles();mesh.compute_vertex_normals()
    if len(mesh.triangles)<100:raise ValueError('mesh has too few supported faces after cleanup')
    return mesh


def transfer_colors(mesh,pcd):
    points=np.asarray(pcd.points);colors=np.asarray(pcd.colors)
    d,idx=cKDTree(points).query(np.asarray(mesh.vertices),k=3,workers=2)
    weights=1/np.maximum(d,1e-5);weights/=weights.sum(axis=1,keepdims=True)
    mesh.vertex_colors=o3d.utility.Vector3dVector((colors[idx]*weights[:,:,None]).sum(axis=1))


def save_mesh(mesh,folder,name):
    ply=folder/(name+'.ply');glb=folder/(name+'.glb')
    assert o3d.io.write_triangle_mesh(str(ply),mesh,write_ascii=False,compressed=False,write_vertex_colors=True,write_vertex_normals=True)
    tm=trimesh.Trimesh(vertices=np.asarray(mesh.vertices),faces=np.asarray(mesh.triangles),vertex_normals=np.asarray(mesh.vertex_normals),vertex_colors=np.rint(np.asarray(mesh.vertex_colors)*255).astype(np.uint8),process=False)
    def double_sided(tree):
        if not tree.get('materials'):
            tree['materials']=[{'name':'VertexRGB_DoubleSided','doubleSided':True,'pbrMetallicRoughness':{'baseColorFactor':[1,1,1,1],'metallicFactor':0,'roughnessFactor':1}}]
        for material in tree['materials']:material['doubleSided']=True
        for item in tree.get('meshes',[]):
            for primitive in item.get('primitives',[]):primitive.setdefault('material',0)
    glb.write_bytes(trimesh.exchange.gltf.export_glb(tm,tree_postprocessor=double_sided))
    # Read both formats back rather than trusting write return codes alone.
    check=o3d.io.read_triangle_mesh(str(ply));assert len(check.triangles)==len(mesh.triangles)
    scene=trimesh.load(str(glb),force='scene',process=False);assert sum(len(g.faces) for g in scene.geometry.values())==len(mesh.triangles)
    return {'ply':str(ply),'glb':str(glb),'vertices':len(mesh.vertices),'triangles':len(mesh.triangles),'watertight':bool(mesh.is_watertight()),'ply_bytes':ply.stat().st_size,'glb_bytes':glb.stat().st_size}


def mesh_quality(mesh,points):
    scene=o3d.t.geometry.RaycastingScene(nthreads=2);scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
    take=np.linspace(0,len(points)-1,min(20000,len(points)),dtype=int)
    d=scene.compute_distance(o3d.core.Tensor(points[take].astype(np.float32))).numpy()
    return {'point_to_surface_m_quantiles':np.quantile(d,[.5,.9,.99]).tolist(), 'source_samples_within_15cm':float((d<.15).mean()),'source_samples_within_30cm':float((d<.3).mean())}


def preview(pcd,meshes,folder):
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    points=np.asarray(pcd.points);colors=np.asarray(pcd.colors);lo=points.min(axis=0);hi=points.max(axis=0)
    for elevation,azimuth,name in [(28,-60,'overview'),(65,-90,'top')]:
        fig=plt.figure(figsize=(18,6),dpi=140)
        for i,(label,mesh) in enumerate([('Input point cloud',None)]+list(meshes.items())):
            ax=fig.add_subplot(1,3,i+1,projection='3d')
            if mesh is None:
                ids=np.linspace(0,len(points)-1,min(len(points),45000),dtype=int);ax.scatter(*points[ids].T,c=colors[ids],s=.25,depthshade=False)
            else:
                display=mesh.simplify_quadric_decimation(100000) if len(mesh.triangles)>100000 else mesh
                f=np.asarray(display.triangles);v=np.asarray(display.vertices);rgb=np.asarray(display.vertex_colors)[f].mean(axis=1)
                normal=np.cross(v[f[:,1]]-v[f[:,0]],v[f[:,2]]-v[f[:,0]]);normal/=np.maximum(np.linalg.norm(normal,axis=1,keepdims=True),1e-12)
                light=np.array([.3,-.5,1.]);light/=np.linalg.norm(light);shade=.55+.45*np.abs(normal@light)
                collection=Poly3DCollection(v[f],facecolors=np.clip(rgb*shade[:,None],0,1),edgecolors='none',linewidths=0);ax.add_collection3d(collection)
            ax.set_xlim(lo[0],hi[0]);ax.set_ylim(lo[1],hi[1]);ax.set_zlim(lo[2],hi[2]);ax.set_box_aspect(hi-lo);ax.view_init(elevation,azimuth);ax.set_title(label);ax.set_xlabel('X / m');ax.set_ylabel('Y / m');ax.set_zlabel('Z / m')
        fig.tight_layout();fig.savefig(folder/('preview_'+name+'.png'));plt.close(fig)


def run(input_path,capture,output,depth=10):
    source=Path(input_path).expanduser().resolve();capture=Path(capture).expanduser().resolve();out=Path(output).expanduser().resolve()
    if out.exists():raise ValueError('Use a NEW output directory; never overwrite source/results')
    if source.parent.is_relative_to(out):raise ValueError('output contains source')
    out.mkdir(parents=True);start=time.monotonic();before_hash=hashlib.sha256(source.read_bytes()).hexdigest()
    pcd=o3d.io.read_point_cloud(str(source));pcd.remove_non_finite_points();pcd.remove_duplicated_points()
    if not pcd.has_colors() or len(pcd.points)<1000:raise ValueError('requires ordinary XYZ/RGB cloud with sufficient points')
    original=np.asarray(pcd.points).copy();camera,matched=view_centers(original,capture)
    print('Input points',len(original),'camera-associated',matched,flush=True)
    if matched<.95*len(original):raise ValueError('Input/capture coordinate mismatch: fewer than 95% of points have matching observations')
    pcd,kept=pcd.remove_statistical_outlier(nb_neighbors=20,std_ratio=2.5);camera=camera[np.asarray(kept)]
    points=np.asarray(pcd.points);dist=cKDTree(points).query(points,k=2,workers=2)[0][:,1];spacing=float(np.median(dist))
    normal_radius=float(np.clip(6*spacing,.5,1.0));pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=normal_radius,max_nn=40))
    normals=np.asarray(pcd.normals).copy();normals[np.einsum('ij,ij->i',normals,camera-points)<0]*=-1;pcd.normals=o3d.utility.Vector3dVector(normals)
    o3d.io.write_point_cloud(str(out/'input_clean_oriented.ply'),pcd)
    edge_limit=float(np.clip(8*spacing,.6,1.0));support=float(np.clip(2.5*spacing,.2,.4));radii=np.clip(spacing*np.array([1.5,2.5,4.]),.1,.6)
    print('Clean points',len(points),'median spacing',spacing,'BPA radii',radii.tolist(),flush=True)
    bpa=o3d.geometry.TriangleMesh.create_from_point_cloud_ball_pivoting(pcd,o3d.utility.DoubleVector(radii))
    bpa=clean_mesh(bpa,points,edge_limit,support,50);transfer_colors(bpa,pcd)
    report={'source':str(source),'source_sha256':before_hash,'capture':str(capture),'source_points':len(original),'clean_points':len(points),'camera_associations':matched,
            'median_spacing_m':spacing,'normal_radius_m':normal_radius,'edge_limit_m':edge_limit,'support_limit_m':support,'bpa_radii_m':radii.tolist(),
            'color_type':'vertex RGB; no photo UV texture baking','variants':{}}
    report['variants']['ball_pivoting']=save_mesh(bpa,out,'mesh_bpa_color');report['variants']['ball_pivoting'].update(mesh_quality(bpa,points))
    print('BPA saved',report['variants']['ball_pivoting'],flush=True)
    print('Poisson depth',depth,'threads 2',flush=True)
    poisson,density=o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pcd,depth=depth,scale=1.02,linear_fit=True,n_threads=2)
    density=np.asarray(density);vertex_distance=cKDTree(points).query(np.asarray(poisson.vertices),workers=2)[0]
    poisson.remove_vertices_by_mask((density<np.quantile(density,.03))|(vertex_distance>support))
    poisson=clean_mesh(poisson,points,edge_limit,support,100);transfer_colors(poisson,pcd)
    report['variants']['poisson_trimmed']=save_mesh(poisson,out,'mesh_poisson_trimmed_color');report['variants']['poisson_trimmed'].update(mesh_quality(poisson,points))
    print('Poisson saved',report['variants']['poisson_trimmed'],flush=True)
    assert hashlib.sha256(source.read_bytes()).hexdigest()==before_hash,'source changed'
    report['elapsed_seconds']=time.monotonic()-start;report['source_unchanged']=True
    report['limitations']=['Partial observed surfaces; not watertight or dimensionally certified','Poisson may interpolate gaps despite support trimming','Mesh is from input point cloud, not Gaussian surface extraction']
    (out/'mesh_report.json').write_text(json.dumps(report,indent=2))
    preview(pcd,{'Ball pivoting':bpa,'Poisson + support trim':poisson},out)
    print('OUTPUT='+str(out),flush=True)
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--input',required=True);p.add_argument('--capture',required=True);p.add_argument('--output',required=True);p.add_argument('--depth',type=int,default=10)
    a=p.parse_args()
    if not 7<=a.depth<=11:raise ValueError('depth must be 7..11')
    run(a.input,a.capture,a.output,a.depth)
if __name__=='__main__':main()
