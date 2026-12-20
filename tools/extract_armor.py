"""Separate the four inclined CAD armor modules from the reduced chassis STL."""
import numpy as np
import scipy.sparse as sparse
from scipy.sparse.csgraph import connected_components
import trimesh

from project_env import ROOT


def extract(mesh):
    edges=mesh.face_adjacency
    graph=sparse.coo_matrix((np.ones(len(edges)),(edges[:,0],edges[:,1])),shape=(len(mesh.faces),)*2)
    _,labels=connected_components(graph,directed=False)
    plates={}
    removed=np.zeros(len(mesh.faces),dtype=bool)
    for label in np.flatnonzero(np.bincount(labels)>=100):
        mask=labels==label
        points=mesh.triangles[mask].reshape(-1,3)
        lo,hi=points.min(0),points.max(0)
        center,span=(lo+hi)/2,hi-lo
        if not ((abs(center[0])>.255 and span[1]>.085 and span[2]>.045) or
                (abs(center[1])>.192 and span[0]>.085 and span[2]>.045)):
            continue
        face=np.flatnonzero(mask)
        normal=mesh.face_normals[face[np.argmax(mesh.area_faces[face])]]
        tangent=np.cross([0,0,1],normal)
        tangent/=np.linalg.norm(tangent)
        frame=np.column_stack((normal,tangent,np.cross(normal,tangent)))
        local=points@frame
        low,high=local.min(0),local.max(0)
        origin=np.r_[high[0],((low+high)/2)[1:]]
        plate_id=int(round(np.arctan2(normal[1],normal[0])/(np.pi/2)))%4
        plates[plate_id]=(local-origin).reshape(-1,3,3)
        removed|=mask
        print("CAD armor",plate_id,"face center",np.round(frame@origin,6),"dimensions",np.round(high-low,6))
    if set(plates)!=set(range(4)):
        raise ValueError(f"Expected four distinct CAD armor modules, got {list(plates)}")
    return mesh.triangles[~removed],plates


def main():
    mesh=trimesh.load(ROOT/"assets/heavy/meshes/Link_base.stl",force="mesh")
    _,plates=extract(mesh)
    folder=ROOT/"assets/heavy/armor"
    folder.mkdir(exist_ok=True)
    for index,triangles in plates.items():
        plate=trimesh.Trimesh(vertices=triangles.reshape(-1,3),faces=np.arange(triangles.size//3).reshape(-1,3),process=False)
        plate.export(folder/f"plate{index+1}.stl")


if __name__=="__main__":
    main()
