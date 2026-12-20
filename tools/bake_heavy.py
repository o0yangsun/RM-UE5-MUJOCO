"""Bake the seven reduced heavy robot links as UE procedural mesh sections."""
import struct

import numpy as np
import trimesh
from indexed_mesh import indexed
from extract_armor import extract

from project_env import ROOT


def main():
    links={1:("Link_base",1),4:("Link_yaw",2),6:("Link_pitch",4),
           **{18+i:(f"Link_wheel{i+1}",7) for i in range(4)}}
    source=ROOT/"assets/heavy/meshes"
    target=ROOT/"ue/RMUe/Content/RMTraining/heavy_vehicle.bin"
    base=trimesh.load(source/"Link_base.stl",force="mesh")
    chassis,plates=extract(base)
    with target.open("wb") as output:
        output.write(struct.pack("<III",2502,0,len(links)))
        for identifier,(name,material) in links.items():
            triangles=chassis if identifier==1 else trimesh.load(source/f"{name}.stl",force="mesh",process=False).triangles
            triangles=np.asarray(triangles*[100,-100,100],dtype=np.float32)
            vertices,indices=indexed(triangles)
            output.write(struct.pack("<IIII",identifier,material,len(vertices),len(indices)))
            output.write(np.asarray(vertices,dtype="<f4").tobytes())
            output.write(np.asarray(indices,dtype="<u4").tobytes())
            print(name,len(indices),"corners ->",len(vertices),"vertices",flush=True)
    print(target,target.stat().st_size,"bytes")
    with (target.parent/"armor_plate.bin").open("wb") as output:
        output.write(struct.pack("<III",2502,0,4))
        for index,triangles in sorted(plates.items()):
            vertices,indices=indexed(np.asarray(triangles*[100,-100,100],dtype=np.float32))
            output.write(struct.pack("<IIII",120+index,7,len(vertices),len(indices)))
            output.write(vertices.tobytes())
            output.write(indices.tobytes())


if __name__=="__main__":
    main()
