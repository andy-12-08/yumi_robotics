"""List front-edge native carrier triangles with near-horizontal normals."""
import json
from pathlib import Path
import numpy as np
from pxr import Sdf, Usd, UsdGeom
from bimanual.configuration import load_config
from bimanual.runtime import active_stage
project=Path(__file__).resolve().parents[1];config=load_config(project/"config/bimanual_pick_place.json");stage=active_stage()
prim=stage.GetPrimAtPath(Sdf.Path(config.object_path+"/Body1/Mesh"));mesh=UsdGeom.Mesh(prim)
pts=np.asarray(mesh.GetPointsAttr().Get(),float);M=np.asarray(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()),float)
# USD row-vector convention.
world=np.c_[pts,np.ones(len(pts))]@M;world=world[:,:3]
counts=list(mesh.GetFaceVertexCountsAttr().Get());indices=list(mesh.GetFaceVertexIndicesAttr().Get());rows=[];cursor=0
for face,count in enumerate(counts):
 ids=indices[cursor:cursor+count];cursor+=count
 if count<3:continue
 poly=world[ids];n=np.cross(poly[1]-poly[0],poly[2]-poly[0]);ln=np.linalg.norm(n)
 if ln<1e-9:continue
 n=n/ln;c=poly.mean(axis=0)
 if c[0]<.170 and abs(n[2])>.65:
  rows.append({"face":face,"center_m":c.tolist(),"normal":n.tolist(),"x_range_m":[float(poly[:,0].min()),float(poly[:,0].max())],"y_range_m":[float(poly[:,1].min()),float(poly[:,1].max())],"z_range_m":[float(poly[:,2].min()),float(poly[:,2].max())]})
rows.sort(key=lambda r:(r["center_m"][2],r["center_m"][0],r["center_m"][1]));out=project/".runtime/native_carrier_front_faces.json";out.write_text(json.dumps(rows,indent=2));CONNECTOR_RESULT={"accepted":True,"count":len(rows),"output":str(out),"faces":rows}
