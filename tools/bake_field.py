"""Partition the original CAD triangles at connected-component boundaries.
Output sections share local origins with bridge/field_layout.py.
"""
from pathlib import Path
import struct
import sys
import os
import time
from collections import defaultdict
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'bridge'))
from field_layout import FRAME,ORIGINS,TRAIN_CELL,NORMAL
from indexed_mesh import indexed
import numpy as np
def read(i):
 with open(ROOT/f'arena/assets/visual_{i:03d}.msh','rb') as f:
  n,m,t,k=np.fromfile(f,'<i4',4)
  v=np.fromfile(f,'<f4',3*n).reshape(-1,3)
  f.seek(4*(3*m+2*t),1)
  a=np.fromfile(f,'<i4',3*k).reshape(-1,3)
  return v,a
np.set_printoptions(precision=3,suppress=True)
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
def pieces(v,f):
 _,idx=np.unique(np.round(v*100000).astype(int),axis=0,return_inverse=True)
 idx=idx.ravel()
 a,b,c=idx[f].T
 n=idx.max()+1
 g=coo_matrix((np.ones(2*len(f)),(np.r_[a,b],np.r_[b,c])),shape=(n,n))
 _,ids=connected_components(g,directed=False)
 labels=ids[a];order=labels.argsort()
 for t in np.split(order,np.flatnonzero(np.diff(labels[order]))+1):
  w=v[f[t].ravel()];lo,hi=w.min(0),w.max(0)
  yield t,(lo+hi)/2,hi-lo


def group(i,c,s):
    # Material indexes: steel, satin, red, blue, porcelain, gold, aqua, rubber.
    if i<26:
        x,y,z=c@FRAME
        u=0 if x>0 else 1
        if z>1.69 and abs(x)>.229 and abs(y)<.94:
            mat=(3 if u==0 else 2) if i in (12,13,16,17) else 4 if i==15 else 0
            return 43,mat
        if (18<=i<=25 or i in (13,17)) and z>.68 and abs(y)<1.02:
            side=int(y<0)
            sx=x*(1-2*side)
            core=52+3*side
            if abs(y)<.52 and (sx>.09 or i in (19,21,22,23,24,25) or (sx>-.055 and abs(y)<.36)):
                material=(3 if not side else 2) if i in (13,17,22) else {19:5,20:4,23:6,24:5,25:1}.get(i,0)
                # The marker and peg rotate about P/Q, while their carriage
                # slides vertically on the copper rail of the fixed face.
                if abs(abs(y)-.283)<.095 and .87<z<1.065 and s[2]<.16:
                    if i in (20,23) and sx>.245 or i==18 and sx>.255 and z<1.0:
                        return 72+side,material
                    if i==24 or i==18 and .205<sx<=.255:
                        return 70+side,material
                return core,material
            if z>1.27 and abs(y)>.56 or (.7<abs(y)<.88 and z>.92):
                return core+1,1 if s.max()<.22 else 0
            if z>.85 and abs(y)<.68:
                return core+2,0 if s.max()>.25 else 1
        return 0,0 if i in (8,11,18) else 1
    if i<59:
        side=int(c[0]<0)
        j=i if side else i-16
        moving=1.27<c[2]<1.638 and s[2]<.42
        mat=(2 if side else 3) if j in (33,34,35,36) else (1 if j==29 else 0)
        return (44+side if moving else 0),mat
    if i<101:
        side=int(i>92)
        j=i-side*8
        p=c-[13.201*(1-2*side),6.553*(1-2*side),.528]
        r=np.linalg.norm(p[1:])
        # The source indexes 85/86 contain the rack, its support pegs, base
        # flanges and fasteners. Keep every one of those triangles fixed.
        # Only the removable energy unit itself comes from 90/91/92.
        if j in (90,91,92):
            slot=round((np.arctan2(p[1]*(1-2*side),p[2])-.025)*3/np.pi)%6
            return 58+side*6+slot,{90:1,91:0,92:5}.get(j,0)
        return 0,0 if j==85 else 1
    side=int(i==127)
    if abs(c[2]-.782)<.02 and s[2]>.5:
        k=0 if abs(c[1])<.05 else (1 if c[1]*(1-2*side)>0 else 2)
        return 46+side*3+k,1
    return 0,1

def main():
    sources=[*range(8,26),*range(29,43),*range(45,59),85,86,90,91,92,93,94,98,99,100,119,127]
    out=ROOT/'ue/RMUe/Content/RMTraining/field25.bin'
    batches=defaultdict(list)
    count=0
    arc=[[],[]]
    for i in sources:
        v,f=read(i)
        count+=len(f)
        for t,c,s in pieces(v,f):
            k,m=group(i,c,s)
            if i==20 and k in (52,55):
                side=(k-52)//3
                point=(c-ORIGINS[k])@FRAME
                # Sort physical segments from left to right along the fan.
                angle=np.arctan2(point[1]*(1-2*side),point[2])
                arc[side].append((angle,v[f[t]]))
                continue
            if i in (13,22) and k in (52,55):
                k=200+38*((k-52)//3)+36
            if i==23 and k in (72,73):
                k=200+38*(k-72)+37
            batches[k,m].append(v[f[t]])
    for side,segments in enumerate(arc):
        assert len(segments)==36,(side,len(segments))
        for index,(_,tri) in enumerate(sorted(segments,key=lambda item:item[0])):
            batches[200+side*38+index,4].append(tri)
    # Duplicate only the removable energy unit mesh for training. All twelve
    # original units and their supports continue to use their existing actors.
    for (k,m),sections in list(batches.items()):
        if k==58:
            batches[TRAIN_CELL,m]=sections.copy()
            count+=sum(len(s) for s in sections)
    assert set(ORIGINS)=={i for i,_ in batches if 0<i<200}
    with out.with_suffix('.tmp').open('wb') as fp:
        fp.write(struct.pack('<III',2502,len(sources),len(batches)))
        np.array(sources,'<i4').tofile(fp)
        for (k,m),parts in sorted(batches.items()):
            tri=np.concatenate(parts)
            count-=len(tri)
            origin=ORIGINS[58] if k==TRAIN_CELL else ORIGINS.get(k,0)
            if k>=200:
                side,segment=divmod(k-200,38)
                origin=ORIGINS[72+side if segment==37 else 52+3*side]
            local=tri.reshape(-1,3)-origin
            if 58<=k<=69 or k==TRAIN_CELL:
                # Widen only the socket's inner lip/bore; keep the external
                # flange profile, gripping waist and closed end unchanged.
                axis=NORMAL[k]
                axial=local@axis
                radial=local-axial[:,None]*axis
                radius=np.linalg.norm(radial,axis=1)
                mouth=(axial<-.025)&(radius>.014)&(radius<.026)
                local[mouth]=axial[mouth,None]*axis+radial[mouth]*(.026/radius[mouth,None])
            v=(local*[100,-100,100]).astype('<f4')
            verts,indices=indexed(v)
            fp.write(struct.pack('<IIII',k,m,len(verts),len(indices)))
            verts.tofile(fp)
            indices.tofile(fp)
        assert count==0
    for attempt in range(5):
        try:
            out.with_suffix('.tmp').replace(out)
            break
        except PermissionError:
            if attempt==4:
                raise
            time.sleep(.5)
    print(out,out.stat().st_size,len(batches))
if __name__=='__main__':
    main()
