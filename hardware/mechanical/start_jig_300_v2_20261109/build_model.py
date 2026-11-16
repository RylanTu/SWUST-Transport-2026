"""加厚简洁版：4主体直接搭接，不使用额外连接板。尺寸单位mm。"""
from cad_support import *

PARAMETERS=dict(clear_length=300,wall_height=120,wall_thickness=12,
                foot_thickness=16,foot_width=40,lap_length=30,lap_skin=6,
                seam_end_clearance=.2,hole_diameter=3.2,nut_af=6,nut_depth=3,
                screw_count=9,print_count=4)

def side_cylinder(x,y,z,axis,r=1.6,length=14):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x,y,z),gp_Dir(*axis)),r,length).Shape()

def side_nut(center,normal):
    # 入口在内定位面外0.1mm，向外侧挖深3mm；普通M3螺母约2.4mm厚，
    # 装到底后埋入约0.6mm，不让金属凸出内平面。
    c=np.array(center,float);n=np.array(normal,float)
    u=np.array([1,0,0]) if normal[1] else np.array([0,1,0])
    v=np.array([0,0,1]);radius=6/math.sqrt(3)
    pts=[tuple(c+radius*(math.cos(i*math.pi/3)*u+math.sin(i*math.pi/3)*v)) for i in range(6)]
    return prism(pts,tuple(n*3.1))

def build():
    for folder in ('STL','STEP','preview'):(OUT/folder).mkdir(exist_ok=True)
    # 完整X/Y边的外侧厚底脚；内部0..300方形区域无底板，无凸筋。
    xwhole=fuse(box(-40,-40,0,340,40,16),box(-12,-12,0,312,12,120))
    ywhole=fuse(box(-40,0,0,40,300,16),box(-12,0,0,12,300,120))
    # 中缝为厚度方向6+6mm全高搭接。接头端面留0.2mm，夹紧面不留空隙。
    xa=fuse(box(-40,-40,0,175,34,120),box(-40,-6,0,205,6,120))
    xb=fuse(box(135.2,-40,0,164.8,34,120),box(165.2,-6,0,134.8,6,120))
    ya=fuse(box(-40,0,0,34,135,120),box(-6,0,0,6,165,120))
    yb=fuse(box(-40,135.2,0,34,164.8,120),box(-6,165.2,0,6,134.8,120))
    a=common(xwhole,xa);b=common(xwhole,xb)
    c=common(ywhole,ya);d=common(ywhole,yb)
    # 外角亦为主体搭接：A自带12mm长内层，C保留外层，横向M3锁紧。
    a=fuse(a,box(-6,0,0,6,12,120))
    c=cut(c,box(-6,-.1,-1,6.1,12.3,122))
    c=cut(c,box(-41,-.1,-1,42,.3,122))
    parts={'A_X_corner':a,'B_X_end':b,'C_Y_corner':c,'D_Y_end':d}
    hole_specs=[]
    # 两个直线接头与外角均为3颗螺钉，沿高度分布，避免仅底脚连接上部摆动。
    for joint,tangent in [('X',150),('Y',150),('Y',6)]:
        for z in (28,68,108):
            if joint=='X':
                start=(tangent,-13,z);direction=(0,1,0)
                recess=side_nut((tangent,.1,z),(0,-1,0))
            else:
                start=(-13,tangent,z);direction=(1,0,0)
                recess=side_nut((.1,tangent,z),(-1,0,0))
            bore=side_cylinder(*start,direction)
            hole_specs.append((start,direction))
            for key in parts:parts[key]=cut(cut(parts[key],bore),recess)
    report={}
    for name,s in parts.items():
        assert BRepCheck_Analyzer(s).IsValid(),name
        e=TopExp_Explorer(s,TopAbs_SOLID);count=0
        while e.More():count+=1;e.Next()
        assert count==1,(name,count)
        bb=bounds(s);size=bb[3:]-bb[:3]
        assert (size<=250).all()
        printable=move(s,*(-bb[:3]))
        export_step(printable,OUT/'STEP'/(name+'.step'))
        BRepMesh_IncrementalMesh(printable,.02,False,.15,True)
        w=StlAPI_Writer();w.ASCIIMode=False
        path=OUT/'STL'/(name+'.stl');assert w.Write(printable,str(path))
        check=mesh_check(path)
        assert abs(check['volume_mm3']/volume(s)-1)<.002
        report[name]=dict(quantity=1,size_mm=size.tolist(),solid_valid=True,**check)
        print(name,size,flush=True)
    assembly=TopoDS_Compound();builder=BRep_Builder();builder.MakeCompound(assembly)
    for s in parts.values():builder.Add(assembly,s)
    export_step(assembly,OUT/'STEP/ASSEMBLY_DO_NOT_PRINT.step')
    items=list(parts.items());interferences=[]
    for i,(name,s) in enumerate(items):
        for other,t in items[i+1:]:
            overlap=volume(common(s,t));assert overlap<1e-5,(name,other,overlap)
            interferences.append(dict(parts=[name,other],overlap_mm3=overlap))
    interior=box(0,0,0,300,300,120)
    assert all(volume(common(s,interior))<1e-5 for s in parts.values())
    for start,direction in hole_specs:
        test=side_cylinder(*start,direction,r=1.59)
        assert all(volume(common(s,test))<1e-5 for s in parts.values())
        # 每个孔必须实际穿过两块搭接件，不能变成空悬连接。
        probe=side_cylinder(*start,direction,r=2.2)
        assert sum(volume(common(s,probe))>1 for s in parts.values())==2
    bb=bounds(assembly)
    (OUT/'verification.json').write_text(json.dumps(dict(parameters=PARAMETERS,
        parts=report,assembled_size_mm=(bb[3:]-bb[:3]).tolist(),interior_clear=True,
        interference=interferences,holes_clear=True,each_hole_connects_two_parts=True,
        hardware='9x M3x12 screws, 9x M3 nuts, 9x approx 0.5 mm washers'),indent=2),encoding='utf8')
    return parts

if __name__=='__main__':build()
