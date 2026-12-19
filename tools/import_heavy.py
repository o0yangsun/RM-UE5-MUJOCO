"""Prepare reduced visual STL links from the supplied heavy-vehicle URDF ZIP."""
from pathlib import Path
import argparse
import math
import zipfile
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

from project_env import ROOT

LINKS=("Link_base","Link_yaw","Link_pitch",*(f"Link_wheel{i}" for i in range(1,5)))
STL=np.dtype([("normal","<f4",3),("vertices","<f4",(3,3)),("attribute","<u2")])


def write_model(source,output):
    """Keep URDF link frames and inertias, add lightweight collision primitives."""
    root=ET.Element("mujoco",model="heavy_42mm")
    ET.SubElement(root,"compiler",angle="radian",autolimits="true",balanceinertia="true")
    ET.SubElement(root,"option",timestep=".001",integrator="implicitfast")
    world=ET.SubElement(root,"worldbody")
    base=ET.SubElement(world,"body",name="base_link")
    ET.SubElement(base,"freejoint",name="root")
    bodies={"Link_base":base}
    actuators=ET.SubElement(root,"actuator")
    joints=source.findall("joint")
    for joint in joints:
        name=joint.get("name")
        link=joint.find("child").get("link")
        parent=bodies[joint.find("parent").get("link")]
        origin=joint.find("origin")
        body=ET.SubElement(parent,"body",name=link,pos=origin.get("xyz"),euler=origin.get("rpy"))
        bodies[link]=body
        axis=joint.find("axis").get("xyz")
        params={"name":name,"type":"hinge","axis":axis,"damping":".06","armature":".003"}
        if name=="Joint_pitch":
            params.update(limited="true",range=f"{math.radians(-15)} {math.radians(35)}")
        else:
            params.update(limited="false")
        ET.SubElement(body,"joint",params)
        if "wheel" in name:
            ET.SubElement(actuators,"velocity",name=name+"_act",joint=name,kv="18",ctrllimited="true",ctrlrange="-40 40",forcelimited="true",forcerange="-20 20")
        else:
            p={"name":name+"_act","joint":name,"kp":"65","kv":"3","forcelimited":"true","forcerange":"-25 25","ctrllimited":"false"}
            if name=="Joint_pitch": p.update(ctrllimited="true",ctrlrange=params["range"])
            ET.SubElement(actuators,"position",p)
    for link in source.findall("link"):
        name=link.get("name")
        body=bodies[name]
        inert=link.find("inertial")
        center=np.fromstring(inert.find("origin").get("xyz"),sep=" ")
        if "wheel" in name:
            center[:2]=0
        inertia=inert.find("inertia")
        ET.SubElement(body,"inertial",pos=" ".join(map(str,center)),mass=inert.find("mass").get("value"),
                      fullinertia=" ".join(inertia.get(k) for k in ("ixx","iyy","izz","ixy","ixz","iyz")))
        if "wheel" in name:
            ET.SubElement(body,"geom",name=name+"_tire",type="cylinder",pos="0 0 -.014",size=".0762 .022",friction=".015 .001 .0001",priority="5",solref=".016 1")
        elif name=="Link_base":
            ET.SubElement(body,"geom",name="chassis",type="box",pos="0 0 .087",size=".28 .221 .114")
        elif name=="Link_yaw":
            ET.SubElement(body,"geom",type="box",pos="-.06 .034 .08",size=".139 .113 .088")
        else:
            ET.SubElement(body,"geom",type="box",pos=".008 0 -.035",size=".107 .073 .105")
            direction=np.array([.39034,0,-.92067]); direction/=np.linalg.norm(direction)
            muzzle=.296*direction+np.array([.001,-.002,0])
            ET.SubElement(body,"geom",name="barrel",type="capsule",fromto=" ".join(map(str,np.r_[.11*direction,muzzle-.025*direction])),size=".034")
            ET.SubElement(body,"site",name="muzzle",pos=" ".join(map(str,muzzle)),zaxis=" ".join(map(str,direction)),size=".008")
    ET.indent(root)
    ET.ElementTree(root).write(output/"heavy.xml",encoding="utf-8",xml_declaration=True)


def prepare(source):
    from fast_simplification import simplify

    output=ROOT/"assets/heavy"
    meshes=output/"meshes"
    meshes.mkdir(parents=True,exist_ok=True)
    with zipfile.ZipFile(source) as archive:
        urdf=next(n for n in archive.namelist() if n.lower().endswith(".urdf"))
        root=ET.fromstring(archive.read(urdf))
        for name in LINKS:
            source_mesh=next(n for n in archive.namelist() if Path(n).name.lower()==f"{name.lower()}.stl")
            raw=archive.read(source_mesh)
            records=np.frombuffer(raw,dtype=STL,offset=84)
            points,indices=np.unique(np.round(records["vertices"].reshape(-1,3),6),axis=0,return_inverse=True)
            if "wheel" in name:
                # In the supplied export the rear wheel meshes are offset by
                # about 436 mm from their own joint axes. Recenter the tire
                # in the wheel plane while preserving axial placement.
                points[:,:2]-=(points[:,:2].max(axis=0)+points[:,:2].min(axis=0))/2
            faces=indices.reshape(-1,3).astype(np.int32)
            limit=210000 if name=="Link_base" else 35000 if name=="Link_pitch" else 22000
            vertices,faces=simplify(points.astype(np.float64),faces,target_count=min(limit,len(faces)),agg=5.,preserve_border=True)
            mesh=trimesh.Trimesh(vertices=vertices,faces=faces,process=False)
            mesh.export(meshes/f"{name}.stl")
            print(name,len(records),"->",len(mesh.faces),"bounds",mesh.bounds.round(4),flush=True)
        for mesh in root.iter("mesh"):
            mesh.set("filename","meshes/"+Path(mesh.get("filename")).stem+".stl")
        ET.indent(root)
        ET.ElementTree(root).write(output/"source.urdf",encoding="utf-8",xml_declaration=True)
        write_model(root,output)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("zip",type=Path)
    prepare(parser.parse_args().zip)
