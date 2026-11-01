using System;using System.IO;using System.Collections.Generic;using System.Globalization;using System.Runtime.InteropServices;using SolidWorks.Interop.sldworks;
public static class SyncOriginalArcClaw {
static ISldWorks app;static string text="";static string logFile;
static void Log(string s){text+=s+"\r\n";File.WriteAllText(logFile,text);Console.WriteLine(s);}
static IComponent2[] Claws(IAssemblyDoc a,string path){var list=new List<IComponent2>();foreach(object o in (object[])a.GetComponents(false)){IComponent2 c=(IComponent2)o;if(string.Equals(c.GetPathName(),path,StringComparison.OrdinalIgnoreCase)&&c.GetSuppression()!=0)list.Add(c);}return list.ToArray();}
static double Difference(double[] a,double[] b){double d=0;for(int i=0;i<9;i++)d+=Math.Abs(a[i]-b[i]);for(int i=9;i<12;i++)d+=Math.Abs(a[i]-b[i])*1000;return d;}
static int MateErrors(IModelDoc2 d){int n=0;for(IFeature f=d.FirstFeature() as IFeature;f!=null;f=f.GetNextFeature() as IFeature)if(f.GetTypeName2()=="MateGroup")for(IFeature s=f.GetFirstSubFeature() as IFeature;s!=null;s=s.GetNextSubFeature() as IFeature)if(!s.IsSuppressed()&&s.GetErrorCode()!=0){n++;Log("MATE_ERROR|"+s.Name+"|"+s.GetErrorCode());}return n;}
static void Check(IAssemblyDoc a,string part,double[][] poses,string stage){
IComponent2[] cs=Claws(a,part);if(cs.Length!=2)throw new Exception("夹爪数量异常 "+cs.Length);
double[] a0=cs[0].Transform2.ArrayData as double[],a1=cs[1].Transform2.ArrayData as double[];
if(Difference(a0,poses[1])+Difference(a1,poses[0])<Difference(a0,poses[0])+Difference(a1,poses[1])){IComponent2 t=cs[0];cs[0]=cs[1];cs[1]=t;}
double mm=0,rot=0;for(int k=0;k<2;k++){double[] now=cs[k].Transform2.ArrayData as double[];double dist=0;for(int j=9;j<12;j++)dist+=(now[j]-poses[k][j])*(now[j]-poses[k][j]);mm=Math.Max(mm,Math.Sqrt(dist)*1000);for(int j=0;j<9;j++)rot=Math.Max(rot,Math.Abs(now[j]-poses[k][j]));Log(stage+"|"+cs[k].Name2+"|"+cs[k].GetPathName());}
Log(stage+"|max_position_mm="+mm.ToString("R",CultureInfo.InvariantCulture)+"|max_rotation_matrix="+rot.ToString("R",CultureInfo.InvariantCulture));if(mm>.01||rot>1e-5)throw new Exception("夹爪重建后发生漂移");}
public static void Run(string root,string backup){
root=Path.GetFullPath(root);Directory.CreateDirectory(backup);logFile=Path.Combine(backup,"同步检查.txt");
try{app=(ISldWorks)Marshal.GetActiveObject("SldWorks.Application");}catch(COMException){app=(ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));app.Visible=true;}
string old=Path.Combine(root,"整车","DEMO_四爪夹爪环形.SLDPRT"),part=Path.Combine(root,"整车","DEMO_原弧保厚夹爪.SLDPRT");
string source=@"E:\Research\SWUST-Transport-2026\hardware\mechanical\原弧保厚夹爪Demo-20261016\SolidWorks\原弧保厚夹爪.SLDPRT";
if(File.Exists(part))throw new Exception("新零件路径已存在，未覆盖 "+part);
File.Copy(source,part,false);Log("NEW_PART|"+part);
string[] entries={Path.Combine(root,"传感器安装Demo.SLDASM"),Path.Combine(root,"整车","DEMO_1A整车第三版装配A.SLDASM")};
for(int entry=0;entry<entries.Length;entry++){
 string path=entries[entry];int e=0,w=0;
 IModelDoc2 d=app.GetOpenDocumentByName(path) as IModelDoc2;
 if(d!=null&&d.GetSaveFlag())throw new Exception("目标装配存在未保存修改，未继续: "+path);
 if(d==null)d=app.OpenDoc6(path,2,1,"",ref e,ref w) as IModelDoc2;
 if(d==null)throw new Exception("打开装配失败 "+e);
 if(!string.Equals(d.GetPathName(),path,StringComparison.OrdinalIgnoreCase))throw new Exception("同名装配冲突，未修改");
 Log("ENTRY|"+path+"|open="+e+","+w);app.ActivateDoc3(d.GetTitle(),false,0,ref e);d.SetReadOnlyState(false);
 IAssemblyDoc assembly=(IAssemblyDoc)d;assembly.ResolveAllLightWeightComponents(false);
 IComponent2[] previous=Claws(assembly,old);
 // 一些复制工程仍引用原文件夹旧件，以实际组件名定位，但不修改旧件本身。
 if(previous.Length==0){var found=new List<IComponent2>();foreach(object ob in (object[])assembly.GetComponents(false)){IComponent2 c=(IComponent2)ob;if(c.Name2.Contains("四爪夹爪环形")&&c.GetSuppression()!=0)found.Add(c);}previous=found.ToArray();}
 if(previous.Length!=2)throw new Exception("预期两片原夹爪，实际 "+previous.Length);
 double[][] poses={previous[0].Transform2.ArrayData as double[],previous[1].Transform2.ArrayData as double[]};int beforeErrors=MateErrors(d);Log("BEFORE_MATE_ERRORS|"+beforeErrors);
 foreach(IComponent2 c in previous)Log("OLD_REF|"+c.Name2+"|"+c.GetPathName());
 d.ClearSelection2(true);if(!previous[0].Select4(false,null,false))throw new Exception("选择夹爪失败");
 if(!assembly.ReplaceComponents2(part,"",true,0,true))throw new Exception("替换组件失败");
 d.ClearSelection2(true);
 for(int k=0;k<3;k++){bool ok=d.ForceRebuild3(false);Log("REBUILD|"+k+"|"+ok);Check(assembly,part,poses,"REBUILD_"+k);}
 int afterErrors=MateErrors(d);Log("AFTER_MATE_ERRORS|"+afterErrors);if(afterErrors>beforeErrors)throw new Exception("替换新增配合错误，未保存");
 if(!d.Save3(1,ref e,ref w)||e!=0)throw new Exception("保存失败 "+e);Log("SAVE|"+e+","+w);
 app.CloseDoc(d.GetTitle());d=app.OpenDoc6(path,2,1,"",ref e,ref w) as IModelDoc2;if(d==null)throw new Exception("重开失败 "+e);Log("REOPEN|"+e+","+w);
 assembly=(IAssemblyDoc)d;assembly.ResolveAllLightWeightComponents(false);d.ForceRebuild3(false);Check(assembly,part,poses,"REOPEN_REBUILD");
 if(MateErrors(d)>beforeErrors)throw new Exception("重开后新增配合错误");
 // 仅保存当前指定入口，禁止保存所有子文档。
 if(!d.Save3(1,ref e,ref w)||e!=0)throw new Exception("重开后保存失败 "+e);
 if(entry==0){
  d.ClearSelection2(true);foreach(IComponent2 c in Claws(assembly,part))c.Select4(true,null,false);
  d.ShowNamedView2("*Isometric",7);d.ViewZoomToSelection();d.ClearSelection2(true);d.GraphicsRedraw2();
  d.Extension.SaveAs(Path.Combine(backup,"夹爪同步近景.png"),0,1,null,ref e,ref w);
 }
 app.CloseDoc(d.GetTitle());
}
Log("COMPLETE|两个入口各两片新夹爪，三次重建及重开检查通过");
}}

