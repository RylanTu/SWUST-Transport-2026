using System;using System.IO;using System.Globalization;using System.Runtime.InteropServices;using SolidWorks.Interop.sldworks;
public static class AuditClawFit {
static string F(double[] a){return a==null?"null":string.Join(",",Array.ConvertAll(a,v=>v.ToString("R",CultureInfo.InvariantCulture)));}
public static void Run(string assembly,string output){
ISldWorks app=(ISldWorks)Marshal.GetActiveObject("SldWorks.Application");int e=0,w=0;
IModelDoc2 d=app.GetOpenDocumentByName(assembly) as IModelDoc2;
if(d==null)d=app.OpenDoc6(assembly,2,3,"",ref e,ref w) as IModelDoc2;
if(d==null)throw new Exception("装配读取失败 "+e);
string log="SOURCE|"+assembly+"\r\nOPEN|"+e+","+w+"\r\n";
object[] cs=((IAssemblyDoc)d).GetComponents(false) as object[];
foreach(object ob in cs){IComponent2 c=(IComponent2)ob;string n=c.Name2;
if(n.Contains("四爪夹爪环形")||n.Contains("原弧保厚夹爪")||n.Contains("齿轮20x1.25")||n.Contains("手爪固定板")||n.Contains("摄像头")||n.Contains("相机镜头")){
log+="COMP|"+n+"|"+c.GetPathName()+"|"+F(c.Transform2==null?null:c.Transform2.ArrayData as double[])+"\r\n";
if(n.Contains("齿轮20x1.25")){
IModelDoc2 sub=c.GetModelDoc2() as IModelDoc2;if(sub==null)sub=app.OpenDoc6(c.GetPathName(),1,3,"",ref e,ref w) as IModelDoc2;if(sub!=null){object[] bs=((IPartDoc)sub).GetBodies2(0,false) as object[];if(bs!=null)foreach(object b in bs)foreach(object fo in (object[])((IBody2)b).GetFaces()){
IFace2 face=(IFace2)fo;ISurface surf=face.GetSurface() as ISurface;
if(surf.IsCylinder()){double[] p=surf.CylinderParams as double[];if(p!=null&&p[6]>.002)log+="CYL|"+n+"|"+F(p)+"\r\n";}
}}}
}}
File.WriteAllText(output,log);Console.WriteLine(log);
}}



