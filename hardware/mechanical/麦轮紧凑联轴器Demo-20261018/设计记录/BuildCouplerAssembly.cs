using System;using System.IO;using System.Globalization;using System.Collections.Generic;using System.Web.Script.Serialization;using SolidWorks.Interop.sldworks;
public static class BuildCouplerAssembly {
 public static string Run(string root){
  ISldWorks app=(ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));string log=root+"\\设计记录\\SolidWorks生成记录.txt";File.WriteAllText(log,"SW="+app.RevisionNumber()+"\r\n");int e=0,w=0;
  var native=new Dictionary<string,string>();
  foreach(string dir in new string[]{"生成件","参考件"})foreach(string step in Directory.GetFiles(root+"\\"+dir,"*.step")){
   string existing=Path.ChangeExtension(step,".SLDPRT");if(File.Exists(existing)){IModelDoc2 opened=app.GetOpenDocumentByName(existing) as IModelDoc2;if(opened==null)opened=app.OpenDoc6(existing,1,1,"",ref e,ref w);if(opened==null)throw new Exception("Cannot reopen "+existing);native.Add(dir+"/"+Path.GetFileNameWithoutExtension(step),existing);continue;}
   IModelDoc2 d=null;
   if(dir=="参考件"){
    string originalFolder="E:\\Research\\SWUST-Transport-2026\\hardware\\mechanical\\传感器安装Demo-20261015 - 副本\\整车\\";
    string token=Path.GetFileNameWithoutExtension(step);string sourcePath=null;
    if(token.Contains("底板"))sourcePath=originalFolder+"DEMO_底板3A 4mm.SLDPRT";
    else if(token.Contains("支架"))sourcePath=originalFolder+"DEMO_42步进电机支架.SLDPRT";
    else if(token.Contains("麦轮_右"))sourcePath=originalFolder+"DEMO_100mm麦克纳姆轮右.SLDPRT";
    else if(token.Contains("麦轮_左"))sourcePath=originalFolder+"DEMO_100mm麦克纳姆轮左.SLDPRT";
    IModelDoc2 source=null;
    if(sourcePath!=null)source=app.OpenDoc6(sourcePath,1,3,"",ref e,ref w);
    else {
     foreach(object open in (object[])app.GetDocuments()){
      IModelDoc2 doc=(IModelDoc2)open;if(!doc.GetPathName().EndsWith("传感器安装Demo.SLDASM"))continue;
      foreach(object component in (object[])((IAssemblyDoc)doc).GetComponents(false)){
       IComponent2 c=(IComponent2)component;if(c.Name2.StartsWith("DEMO_42步进电机40mm带驱动-6/")&&c.Name2.EndsWith("/42_STEPPER_MOTOR.STEP-1")){source=c.GetModelDoc2() as IModelDoc2;break;}
      }
      if(source!=null)break;
     }
    }
    if(source==null)throw new Exception("Reference source missing "+token);
    object[] bodies=((IPartDoc)source).GetBodies2(0,false) as object[];if(bodies==null||bodies.Length==0)throw new Exception("No reference solids "+token);
    d=app.NewDocument("C:\\ProgramData\\SOLIDWORKS\\SOLIDWORKS 2026\\templates\\gb_part.prtdot",0,0,0) as IModelDoc2;
    foreach(object body in bodies){IBody2 copy=((IBody2)body).Copy() as IBody2;IFeature f=((IPartDoc)d).CreateFeatureFromBody3(copy,false,3) as IFeature;if(f==null)throw new Exception("Reference body copy failed "+token);}
    File.AppendAllText(log,"REFERENCE COPY|"+token+"|solids="+bodies.Length+"\r\n");
   } else d=app.LoadFile4(step,"",null,ref e) as IModelDoc2;
   if(d==null)d=app.OpenDoc6(step,1,1,"",ref e,ref w);if(d==null)throw new Exception("STEP import failed "+step+" error="+e);
   int kind=d.GetType();File.AppendAllText(log,"IMPORT|"+Path.GetFileName(step)+"|kind="+kind+"|error="+e+"\r\n");if(kind!=1)throw new Exception("Expected multibody part, received "+kind);
   string path=Path.ChangeExtension(step,".SLDPRT");
   d.MaterialPropertyValues=new double[]{dir=="生成件"?.12:.5,dir=="生成件"?.50:.54,dir=="生成件"?.78:.58,.3,.7,.25,.25,0,0};
   d.Extension.CustomPropertyManager[""].Add3("说明",30,Path.GetFileNameWithoutExtension(step)+"；尺寸与加工说明见设计记录",1);
   bool ok=d.Extension.SaveAs(path,0,1,null,ref e,ref w);if(!ok)throw new Exception("Part save failed "+path+" "+e);
   native.Add(dir+"/"+Path.GetFileNameWithoutExtension(step),path);File.AppendAllText(log,"PART|"+path+"|"+e+","+w+"\r\n");
  }
  string template="C:\\ProgramData\\SOLIDWORKS\\SOLIDWORKS 2026\\templates\\gb_assembly.asmdot";IModelDoc2 assembly=app.NewDocument(template,0,0,0) as IModelDoc2;if(assembly==null)throw new Exception("Assembly template failed");IAssemblyDoc a=(IAssemblyDoc)assembly;IMathUtility math=app.GetMathUtility() as IMathUtility;
  object[] plan=(object[])new JavaScriptSerializer().DeserializeObject(File.ReadAllText(root+"\\设计记录\\assembly-plan.json"));
  foreach(object obj in plan){var row=(Dictionary<string,object>)obj;string part=native[(string)row["part"]];app.ActivateDoc3(assembly.GetTitle(),false,0,ref e);IComponent2 c=a.AddComponent5(part,0,"",false,"",0,0,0) as IComponent2;if(c==null)throw new Exception("Insert failed "+part);object[] values=(object[])row["tr"];double[] tr=Array.ConvertAll(values,x=>Convert.ToDouble(x,CultureInfo.InvariantCulture));c.Transform2=math.CreateTransform(tr) as MathTransform;assembly.ClearSelection2(true);c.Select4(false,null,false);a.FixComponent();assembly.ClearSelection2(true);}
  assembly.EditRebuild3();assembly.ShowNamedView2("*Isometric",7);assembly.ViewZoomtofit2();string dest=root+"\\轮组宽度验证.SLDASM";bool saved=assembly.Extension.SaveAs(dest,0,1,null,ref e,ref w);if(!saved)throw new Exception("Assembly save failed "+e);File.AppendAllText(log,"ASSEMBLY|"+dest+"|"+e+","+w+"|components="+plan.Length+"\r\n");app.Visible=true;return "DONE "+dest;
 }
}
