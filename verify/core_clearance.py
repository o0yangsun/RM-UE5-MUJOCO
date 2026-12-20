"""Measure actual render-mesh clearance from the central platform (metres)."""
from pathlib import Path
import sys
import struct
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/"bridge"),str(ROOT/"tools")]
from bake_field import read
from field_layout import FRAME,ORIGINS
from rmuc_field import CORE_HOME,CORE_LEVELS,CORE_LIFT,CORE_RECOVERY,arm_pose,core_rotation,smooth,paired_core_pose


class Platform:
    def __init__(self):
        self.step=.003
        self.low=-1.8
        self.high=1.8
        size=round((self.high-self.low)/self.step)+1
        self.height=np.full((size,size),-.5)
        vertices,faces=read(5)
        triangles=(vertices@FRAME)[faces]
        for triangle in triangles:
            p=triangle[0]
            a,b=triangle[1:]-p
            determinant=a[0]*b[1]-a[1]*b[0]
            if abs(determinant)<1e-9:
                continue
            low=np.maximum(0,np.floor((triangle.min(axis=0)[:2]-self.low)/self.step).astype(int))
            high=np.minimum(size-1,np.ceil((triangle.max(axis=0)[:2]-self.low)/self.step).astype(int))
            if np.any(high<low):
                continue
            ix,iy=np.mgrid[low[0]:high[0]+1,low[1]:high[1]+1]
            x=ix*self.step+self.low-p[0]
            y=iy*self.step+self.low-p[1]
            u=(x*b[1]-y*b[0])/determinant
            v=(a[0]*y-a[1]*x)/determinant
            mask=(u>=-1e-5)&(v>=-1e-5)&(u+v<=1+1e-5)
            z=p[2]+u*a[2]+v*b[2]
            self.height[ix[mask],iy[mask]]=np.maximum(self.height[ix[mask],iy[mask]],z[mask])

    def clearance(self,world):
        q=world@FRAME
        xy=np.floor((q[:,:2]-self.low)/self.step).astype(int)
        xy=np.clip(xy,0,len(self.height)-2)
        z=np.maximum.reduce([self.height[xy[:,0]+i,xy[:,1]+j] for i in (0,1) for j in (0,1)])
        return float(np.min(q[:,2]-z))


def meshes():
    result={}
    with (ROOT/"ue/RMUe/Content/RMTraining/field25.bin").open("rb") as fp:
        version,ns,nb=struct.unpack("<III",fp.read(12))
        fp.seek(ns*4,1)
        for _ in range(nb):
            k,_,n=struct.unpack("<III",fp.read(12))
            if version==2502:
                ni,=struct.unpack("<I",fp.read(4))
                points=np.fromfile(fp,"<f4",6*n).reshape(-1,6)[:,:3]
                indices=np.fromfile(fp,"<u4",ni)
                v=points[indices]*[.01,-.01,.01]
            else:
                v=np.fromfile(fp,"<f4",3*n).reshape(-1,3)*[.01,-.01,.01]
            if k>=200:
                side,segment=divmod(k-200,38)
                k=72+side if segment==37 else 52+3*side
            if k in (52,55,70,71,72,73):
                result.setdefault(k,[]).append(v)
                # Long CAD faces may cross a ledge even when every vertex is
                # clear. Sample their edge midpoints and centres too.
                tri=v.reshape(-1,3,3)
                edge=np.linalg.norm(tri-np.roll(tri,1,axis=1),axis=2)
                large=tri[edge.max(axis=1)>.01]
                if len(large):
                    result[k].extend([large.mean(axis=1),((large+np.roll(large,1,axis=1))/2).reshape(-1,3)])
    return {k:np.unique(np.round(np.concatenate(v),5),axis=0) for k,v in result.items()}


def clearance(platform,geometry,side,parameters,lift=0.,p_flip=0.,q_turn=0.):
    core=52+3*side
    car=70+side
    disk=72+side
    position,_=arm_pose(side,parameters)[0]
    rotation=core_rotation(side,parameters[3:])
    pivot=position+rotation@(ORIGINS[car]-ORIGINS[core]+np.array([0,0,lift]))
    disk_rotation=rotation@core_rotation(side,[0,0,q_turn])@core_rotation(side,[0,p_flip,0])
    return min(platform.clearance(geometry[core]@rotation.T+position),
               platform.clearance(geometry[car]@rotation.T+pivot),
               platform.clearance(geometry[disk]@disk_rotation.T+pivot))


if __name__=="__main__":
    platform=Platform()
    geometry=meshes()
    for side in (0,1):
        targets=[(k,CORE_LEVELS[k]) for k in (1,2,3,4)]+[(4,paired_core_pose(1-side))]
        for level,target in targets:
            times=np.linspace(0,1,31)
            values=[clearance(platform,geometry,side,target*t) for t in times]
            values += [clearance(platform,geometry,side,target,CORE_LIFT[level]*t) for t in times]
            if level>=3:
                values += [clearance(platform,geometry,side,target,CORE_LIFT[level],90*t) for t in times]
                values += [clearance(platform,geometry,side,target,CORE_LIFT[level],90,30*t) for t in times]
            ends=(CORE_RECOVERY,) if level==4 else (CORE_RECOVERY,CORE_HOME,*[CORE_LEVELS[k] for k in (1,2,3)])
            for end in ends:
                for t in times:
                    w=smooth(t)
                    slide=1-smooth(min(1,t*2.5/1.2))
                    values.append(clearance(platform,geometry,side,target*(1-w)+end*w,
                                            CORE_LIFT[level]*slide,90*slide if level>=3 else 0,
                                            30*slide if level>=3 else 0))
            values += [clearance(platform,geometry,side,CORE_RECOVERY*(1-t)) for t in times]
            if level!=4:
                for other in (CORE_LEVELS[k] for k in (1,2,3)):
                    values += [clearance(platform,geometry,side,target*(1-t)+other*t) for t in times]
            print(side,level,"minimum clearance mm",round(1000*min(values),1))
            # The outward L3 socket trades some clearance for reachable
            # wrist/gripper geometry. Require a positive measured margin
            # across every sampled path; L4 retains the wider separation.
            assert min(values)>(.03 if level==4 else .003)
    print("PASS render-mesh swept clearance for both teams and paired L4 positions")
