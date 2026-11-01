using System;using System.IO;using System.Runtime.InteropServices;using SolidWorks.Interop.sldworks;
public static class ExportOriginalArcClaw {
public static void Run(string root){
ISldWorks app;try{app=(ISldWorks)Marshal.GetActiveObject("SldWorks.Application");}catch(COMException){app=(ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));app.Visible=true;}
string dir=Path.Combine(root,"SolidWorks");Directory.CreateDirectory(dir);string log="SW="+app.RevisionNumber()+"\r\n";
string[] names={"原弧保厚夹爪","物块包络_配合验证"};string[] inputs={@"E:\Research\SWUST-Transport-2026\tmp\original_arc_claw.igs",@"E:\Research\SWUST-Transport-2026\tmp\original_arc_block.igs"};
for(int i=0;i<2;i++){
 IModelDoc2 doc=app.NewDocument(@"C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_part.prtdot",0,0,0) as IModelDoc2;if(doc==null)throw new Exception("新建零件失败");int e=0,w=0;
 IFeature f=((IPartDoc)doc).InsertImportedFeature(inputs[i],out e) as IFeature;if(f==null)throw new Exception("导入失败 "+e);
 object[] bs=((IPartDoc)doc).GetBodies2(0,false) as object[];if(bs==null||bs.Length!=1||((IBody2)bs[0]).Check2()!=0)throw new Exception("实体检查失败");
 f.Name=i==0?"原夹持弧不变_7mm接触带_下部外扩加厚":"物块名义尺寸包络_不是实物精确模型";
 doc.MaterialPropertyValues=i==0?new double[]{.15,.47,.6,.3,.7,.3,.25,0,0}:new double[]{.95,.64,.2,.3,.7,.3,.25,0,0};
 doc.ShowNamedView2("*Isometric",7);doc.ViewZoomtofit2();
 if(!doc.Extension.SaveAs(Path.Combine(dir,names[i]+".SLDPRT"),0,1,null,ref e,ref w)||e!=0)throw new Exception("保存失败 "+e);
 log+=names[i]+" bodies=1 bodycheck=0 save="+e+","+w+"\r\n";
 if(i==0){if(!doc.Extension.SaveAs(Path.Combine(root,"SW回读验证.step"),0,1,null,ref e,ref w))throw new Exception("回读导出失败");}
}
IModelDoc2 asm=app.NewDocument(@"C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_assembly.asmdot",0,0,0) as IModelDoc2;
IAssemblyDoc assembly=(IAssemblyDoc)asm;IMathUtility math=(IMathUtility)app.GetMathUtility();
for(int i=0;i<3;i++){
 IComponent2 c=assembly.AddComponent5(Path.Combine(dir,names[i==2?1:0]+".SLDPRT"),0,"",false,"",0,0,0) as IComponent2;if(c==null)throw new Exception("装配插入失败");
 double[] t=i==1?new double[]{-1,0,0,0,-1,0,0,0,1,0,.004,0,1,0,0,0}:new double[]{1,0,0,0,1,0,0,0,1,0,0,0,1,0,0,0};
 c.Transform2=math.CreateTransform(t) as MathTransform;asm.ClearSelection2(true);c.Select4(false,null,false);assembly.FixComponent();
}
asm.ClearSelection2(true);asm.ForceRebuild3(false);asm.ShowNamedView2("*Isometric",7);asm.ViewZoomtofit2();int er=0,wr=0;
if(!asm.Extension.SaveAs(Path.Combine(dir,"同心几何检查_含原设计过盈.SLDASM"),0,1,null,ref er,ref wr)||er!=0)throw new Exception("保存装配失败 "+er);
log+="Assembly components=3 save="+er+","+wr+"\r\n";File.WriteAllText(Path.Combine(dir,"SW导出检查.txt"),log);Console.WriteLine(log);
}}


