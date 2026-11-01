import sys,json,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tmp/nano-cad-kernel'))
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_Label
from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepTools import BRepTools
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopoDS import TopoDS
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
out=ROOT/'hardware/mechanical/JetsonNano紧凑外壳Demo-20261016'
doc=TDocStd_Document(TCollection_ExtendedString('Nano'));reader=STEPCAFControl_Reader()
print('READ_START',flush=True);status=reader.ReadFile(str(out/'参考模型/JetsonNano参考.STEP'));print('READ',status,flush=True)
print('TRANSFER',reader.Transfer(doc),flush=True)
tool=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main());roots=TDF_LabelSequence();tool.GetFreeShapes(roots)
print('ROOTS',roots.Length(),flush=True)
def name(l):
 a=TDataStd_Name()
 return a.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(),a) else 'unnamed'
def box(shape):
 b=Bnd_Box();BRepBndLib.AddOptimal_s(shape,b,False,False)
 lo,hi=b.CornerMin(),b.CornerMax()
 return [lo.X(),lo.Y(),lo.Z(),hi.X(),hi.Y(),hi.Z()]
rows=[]
def walk(label,parent,path):
 reference=TDF_Label();ref=label
 if tool.IsReference_s(label) and tool.GetReferredShape_s(label,reference):ref=reference
 shape=tool.GetShape_s(label).Moved(parent)
 row=dict(name=name(ref),instance=name(label),path=path,box=box(shape),assembly=tool.IsAssembly_s(ref));rows.append(row)
 if tool.IsAssembly_s(ref):
  children=TDF_LabelSequence();tool.GetComponents_s(ref,children,False)
  for i in range(1,children.Length()+1):walk(children.Value(i),parent.Multiplied(tool.GetLocation_s(label)),path+'/'+str(i))
for i in range(1,roots.Length()+1):
 label=roots.Value(i);shape=tool.GetShape_s(label)
 BRepTools.Write_s(shape,str(out/'参考模型/JetsonNano参考.brep'))
 walk(label,TopLoc_Location(),str(i))
 print('BOX',box(shape),flush=True)
 (out/'设计记录/参考装配测量.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf8')
 solids=[];explore=TopExp_Explorer(shape,TopAbs_SOLID);index=0
 while explore.More():
  solid=TopoDS.Solid(explore.Current());props=GProp_GProps();BRepGProp.VolumeProperties_s(solid,props)
  solids.append(dict(index=index,box=box(solid),volume=props.Mass()))
  index+=1;explore.Next()
 (out/'设计记录/参考实体包络.json').write_text(json.dumps(solids,indent=2),encoding='utf8')
 print('SOLIDS',len(solids),flush=True)
(out/'设计记录/参考装配测量.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2),encoding='utf8')
for r in rows:
 if r['assembly'] or 'HSK' in r['name'] or 'PCB' in r['name'] or '142-' in r['name']:print(r,flush=True)
print('DONE',flush=True)
