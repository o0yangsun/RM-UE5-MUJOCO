"""Bake the seven reduced heavy robot links as UE procedural mesh sections."""
import struct

import numpy as np
import trimesh

from project_env import ROOT


def main():
    links={1:("Link_base",1),4:("Link_yaw",2),6:("Link_pitch",4),
           **{18+i:(f"Link_wheel{i+1}",7) for i in range(4)}}
    source=ROOT/"assets/heavy/meshes"
    target=ROOT/"ue/RMUe/Content/RMTraining/heavy_vehicle.bin"
    with target.open("wb") as output:
        output.write(struct.pack("<III",2502,0,len(links)))
        for identifier,(name,material) in links.items():
            mesh=trimesh.load(source/f"{name}.stl",force="mesh",process=False)
            triangles=np.asarray(mesh.triangles*[100,-100,100],dtype=np.float32)
            # Reflection reverses winding. Split vertices on the six major
            # normal directions to retain CAD panel creases; accumulate
            # area-weighted normals within each smooth connected direction.
            normals=np.cross(triangles[:,2]-triangles[:,0],triangles[:,1]-triangles[:,0])
            dominant=np.argmax(np.abs(normals),axis=1)
            groups=2*dominant+(normals[np.arange(len(normals)),dominant]<0)
            payload=np.column_stack((np.round(triangles.reshape(-1,3),4),np.repeat(groups,3)))
            unique,indices=np.unique(payload,axis=0,return_inverse=True)
            smooth=np.zeros((len(unique),3),dtype=np.float32)
            np.add.at(smooth,indices,np.repeat(normals,3,axis=0))
            smooth/=np.maximum(np.linalg.norm(smooth,axis=1)[:,None],1e-12)
            vertices=np.column_stack((unique[:,:3],smooth))
            output.write(struct.pack("<IIII",identifier,material,len(vertices),len(indices)))
            output.write(np.asarray(vertices,dtype="<f4").tobytes())
            output.write(np.asarray(indices,dtype="<u4").tobytes())
            print(name,len(indices),"corners ->",len(vertices),"vertices",flush=True)
    print(target,target.stat().st_size,"bytes")


if __name__=="__main__":
    main()
