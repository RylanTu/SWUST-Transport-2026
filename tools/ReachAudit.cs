using System;using System.IO;using System.Collections.Generic;using System.Runtime.InteropServices;using SolidWorks.Interop.sldworks;
public static class ReachAudit {
static string F(double[] a){return string.Join(",",Array.ConvertAll(a,x=>x.ToString("R",System.Globalization.CultureInfo.InvariantCulture)));}
public static void Run(string path,string output){
var app=(ISldWorks)Marshal.GetActiveObject("SldWorks.Application");int e=0,w=0;
var doc=app.GetOpenDocumentByName(path) as IModelDoc2;if(doc==null)doc=app.OpenDoc6(path,2,3,"",ref e,ref w) as IModelDoc2;
if(doc==null)throw new Exception("open "+e);Console.WriteLine("RESOLVE|"+((IAssemblyDoc)doc).ResolveAllLightWeightComponents(false));var lines=new List<string>();lines.Add("OPEN|"+e+"|"+w);
foreach(object ob in (object[])((IAssemblyDoc)doc).GetComponents(false)){
var c=(IComponent2)ob;string n=c.Name2;if(c.GetSuppression()==0)continue;
if(!(n.Contains("导轨")||n.Contains("标准块")||n.Contains("齿条")||n.Contains("手爪固定板")||n.Contains("手爪舵机固定架")||n.Contains("齿轮20x1.25")||n.Contains("原弧")||n.Contains("四爪夹爪环形")||n.Contains("底板3A")||n.Contains("固定基准")||n.Contains("置物盘")||n.Contains("旋转舵机")||n.Contains("升降台")||n.Contains("平推")||n.Contains("锁紧")))continue;
var sub=c.GetModelDoc2() as IModelDoc2;if(sub==null)sub=app.OpenDoc6(c.GetPathName(),1,3,"",ref e,ref w) as IModelDoc2;if(sub==null)continue;
var bs=((IPartDoc)sub).GetBodies2(0,false) as object[];if(bs==null)continue;
double[] pr={double.MaxValue,double.MinValue};double[] u={0.8400752843316752,0,0.5424698301795736};double[] box={double.MaxValue,double.MaxValue,double.MaxValue,double.MinValue,double.MinValue,double.MinValue};
foreach(object bo in bs){var b=(IBody2)((IBody2)bo).Copy();b.ApplyTransform(c.Transform2);double px,py,pz;b.GetExtremePoint(u[0],u[1],u[2],out px,out py,out pz);pr[1]=Math.Max(pr[1],1000*(px*u[0]+py*u[1]+pz*u[2]));b.GetExtremePoint(-u[0],-u[1],-u[2],out px,out py,out pz);pr[0]=Math.Min(pr[0],1000*(px*u[0]+py*u[1]+pz*u[2]));for(int i=0;i<3;i++){double x,y,z;double[] a={0,0,0};a[i]=1;b.GetExtremePoint(a[0],a[1],a[2],out x,out y,out z);double[] p={x,y,z};box[i+3]=Math.Max(box[i+3],p[i]*1000);a[i]=-1;b.GetExtremePoint(a[0],a[1],a[2],out x,out y,out z);p=new double[]{x,y,z};box[i]=Math.Min(box[i],p[i]*1000);}}
lines.Add("PROJ|"+n+"|"+F(pr));lines.Add("COMP|"+n+"|"+F(box)+"|"+F(c.Transform2.ArrayData as double[]));
}
int ee=0,ww=0;doc.Extension.SaveAs(Path.ChangeExtension(output,"png"),0,1,null,ref ee,ref ww);File.WriteAllLines(output,lines);Console.WriteLine(string.Join("\n",lines));
}}





