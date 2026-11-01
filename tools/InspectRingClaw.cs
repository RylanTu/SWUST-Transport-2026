using System;
using System.IO;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;
public static class InspectRingClaw {
    public static void Run(string root,string source) {
        Directory.CreateDirectory(root);
        ISldWorks app;
        try { app=(ISldWorks)Marshal.GetActiveObject("SldWorks.Application"); }
        catch(COMException) {app=(ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));app.Visible=true;}
        int e=0,w=0;
        source=Path.GetFullPath(source);
        IModelDoc2 d=app.GetOpenDocumentByName(source) as IModelDoc2;
        if(d==null)d=app.OpenDoc6(source,1,1,"",ref e,ref w) as IModelDoc2;
        if(d==null)throw new Exception("打开失败 "+e);
        object[] bs=((IPartDoc)d).GetBodies2(0,false) as object[];
        string text="SOURCE="+source+"\r\nBODIES="+bs.Length+"\r\n";
        foreach(object obj in bs) {
            IBody2 body=(IBody2)obj;double[] b=(double[])body.GetBodyBox();
            for(int k=0;k<6;k++){double x,y,z;double[] v=new double[3];v[k%3]=k<3?-1:1;body.GetExtremePoint(v[0],v[1],v[2],out x,out y,out z);b[k]=new double[]{x,y,z}[k%3];}
            text+="BOX_MM="+string.Join(",",Array.ConvertAll(b,v=>(v*1000).ToString("F6")))+" CHECK="+body.Check2()+"\r\n";
        }
        for(IFeature f=d.FirstFeature() as IFeature;f!=null;f=f.GetNextFeature() as IFeature)text+="FEATURE|"+f.Name+"|"+f.GetTypeName2()+"|"+f.GetErrorCode()+"\r\n";
        bool ok=d.Extension.SaveAs(Path.Combine(root,"原夹爪参考.step"),0,1,null,ref e,ref w);
        text+="STEP="+ok+","+e+","+w+"\r\n";
        File.WriteAllText(Path.Combine(root,"原模型检查.txt"),text);
        if(!ok)throw new Exception("导出失败 "+e);
        Console.WriteLine(text);
    }
}

