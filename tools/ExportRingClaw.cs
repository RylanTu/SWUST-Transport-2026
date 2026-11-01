using System;
using System.IO;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;
public static class ExportRingClaw {
    public static void Run(string root) {
        ISldWorks app;
        try {app=(ISldWorks)Marshal.GetActiveObject("SldWorks.Application");}
        catch(COMException){app=(ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));app.Visible=true;}
        IModelDoc2 doc=app.NewDocument(@"C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_part.prtdot",0,0,0) as IModelDoc2;
        if(doc==null)throw new Exception("新建零件失败");
        int e=0,w=0;
        object feature=((IPartDoc)doc).InsertImportedFeature(@"E:\Research\SWUST-Transport-2026\tmp\claw_optimized.igs",out e);
        if(feature==null)throw new Exception("导入失败 "+e);
        object[] bodies=((IPartDoc)doc).GetBodies2(0,false) as object[];
        if(bodies==null || bodies.Length!=1)throw new Exception("实体数异常");
        IBody2 body=(IBody2)bodies[0];if(body.Check2()!=0)throw new Exception("实体检查失败");
        ((IFeature)feature).Name="视野优化实体_安装孔及接触带保留";
        doc.MaterialPropertyValues=new double[]{.15,.45,.6,.3,.7,.3,.25,0,0};
        doc.ShowNamedView2("*Isometric",7);doc.ViewZoomtofit2();
        string target=Path.Combine(root,"四爪夹爪环形_视野优化.SLDPRT");
        if(!doc.Extension.SaveAs(target,0,1,null,ref e,ref w)||e!=0)throw new Exception("保存失败 "+e);
        // 将 SW 保存后的精确实体再导出，供独立 CAD 内核回读比较。
        string check=Path.Combine(root,"SW回读验证.step");
        if(!doc.Extension.SaveAs(check,0,1,null,ref e,ref w)||e!=0)throw new Exception("回读导出失败 "+e);
        File.WriteAllText(Path.Combine(root,"SW导出检查.txt"),"SolidWorks "+app.RevisionNumber()+"\r\nNative="+target+"\r\nBodies=1\r\nBodyCheck=0\r\nSaveErrors="+e+" Warnings="+w);
        Console.WriteLine(target+" CHECK=0 SAVE=0");
    }
}

