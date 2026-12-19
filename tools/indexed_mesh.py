"""Index reflected CAD triangles while retaining dominant-direction creases."""
import numpy as np


def indexed(triangles):
    triangles=np.asarray(triangles,dtype=np.float32).reshape(-1,3,3)
    normals=np.cross(triangles[:,2]-triangles[:,0],triangles[:,1]-triangles[:,0])
    dominant=np.argmax(np.abs(normals),axis=1)
    groups=2*dominant+(normals[np.arange(len(normals)),dominant]<0)
    payload=np.column_stack((np.round(triangles.reshape(-1,3),4),np.repeat(groups,3)))
    unique,indices=np.unique(payload,axis=0,return_inverse=True)
    smooth=np.zeros((len(unique),3),dtype=np.float32)
    np.add.at(smooth,indices,np.repeat(normals,3,axis=0))
    smooth/=np.maximum(np.linalg.norm(smooth,axis=1)[:,None],1e-12)
    return np.asarray(np.column_stack((unique[:,:3],smooth)),dtype="<f4"),np.asarray(indices,dtype="<u4")
