using System;
using System.IO;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;

// 使用 SolidWorks 官方接口导入实体并保存原生零件、装配，不修改已有文档。
public static class ExportNanoNative {
    public static void Run(string root) {
        ISldWorks app;
        try { app=(ISldWorks)Marshal.GetActiveObject("SldWorks.Application"); }
        catch(COMException) { app=(ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));app.Visible=true; }
        root=Path.GetFullPath(root);
        string folder=Path.Combine(root,"SolidWorks原生定稿");Directory.CreateDirectory(folder);
        // 重新导出本版时仅关闭已保存的本版文档，避免替换用户未保存的修改。
        foreach(string filename in new[]{"Nano紧凑外壳_底座包边定稿版.SLDASM","底座_底座包边定稿版.SLDPRT","上盖_底座包边定稿版.SLDPRT"}) {
            IModelDoc2 existing=app.GetOpenDocumentByName(Path.Combine(folder,filename)) as IModelDoc2;
            if(existing!=null) {
                if(existing.GetSaveFlag())throw new Exception("本版文档有未保存修改，未关闭: "+filename);
                app.CloseDoc(existing.GetTitle());
            }
        }
        string[] labels={"底座","上盖"};string log="SolidWorks "+app.RevisionNumber()+"\r\n";
        foreach(string name in labels) {
            string source=Path.Combine(root,"生成件",name+".step");int err=0,warn=0;
            string ascii=Path.Combine(Path.GetDirectoryName(Path.GetDirectoryName(Path.GetDirectoryName(root))),"tmp","nano_"+(name==labels[0]?"base":"lid")+".step");
            File.Copy(source,ascii,true);source=ascii;
            Console.WriteLine("Import "+source+" exists="+File.Exists(source));
            string iges=Path.ChangeExtension(ascii,"igs");
            IModelDoc2 doc=app.NewDocument(@"C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_part.prtdot",0,0,0) as IModelDoc2;
            if(doc!=null) {
                object imported=((IPartDoc)doc).InsertImportedFeature(iges,out err);
                if(imported==null)throw new Exception("导入特征失败 "+err+" "+iges);
            }
            if(doc==null)throw new Exception(name+" 导入失败: "+err);
            if(doc.GetType()!=1)throw new Exception("预期为零件: "+name);
            object[] bodies=((IPartDoc)doc).GetBodies2(0,false) as object[];
            if(bodies==null || bodies.Length!=1)throw new Exception(name+" 实体数量异常");
            string target=Path.Combine(folder,name+"_底座包边定稿版.SLDPRT");
            bool ok=doc.Extension.SaveAs(target,0,1,null,ref err,ref warn);
            log+=name+" save="+ok+" errors="+err+" warnings="+warn+" bodies="+bodies.Length+"\r\n";
            File.WriteAllText(Path.Combine(folder,"转换检查.txt"),log);
            if(!ok || err!=0)throw new Exception("保存失败: "+name+" "+err);
        }
        string template=@"C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_assembly.asmdot";
        IModelDoc2 assembly=app.NewDocument(template,0,0,0) as IModelDoc2;
        if(assembly==null)throw new Exception("无法新建装配");
        IAssemblyDoc a=(IAssemblyDoc)assembly;
        foreach(string name in labels) {
            string file=Path.Combine(folder,name+"_底座包边定稿版.SLDPRT");
            IComponent2 c=a.AddComponent5(file,0,"",false,"",0,0,0) as IComponent2;
            if(c==null)throw new Exception("插入零件失败: "+name);
            // 插入 API 默认按包围盒居中，显式单位矩阵保留 STEP 装配坐标。
            IMathUtility math=app.GetMathUtility() as IMathUtility;
            c.Transform2=math.CreateTransform(new double[]{1,0,0,0,1,0,0,0,1,0,0,0,1,0,0,0}) as MathTransform;
            assembly.ClearSelection2(true);c.Select4(false,null,false);a.FixComponent();
        }
        assembly.ClearSelection2(true);assembly.ForceRebuild3(false);
        assembly.ShowNamedView2("*Isometric",7);assembly.ViewZoomtofit2();
        int e=0,w=0;
        bool saved=assembly.Extension.SaveAs(Path.Combine(folder,"Nano紧凑外壳_底座包边定稿版.SLDASM"),0,1,null,ref e,ref w);
        log+="assembly save="+saved+" errors="+e+" warnings="+w+"\r\n";
        File.WriteAllText(Path.Combine(folder,"转换检查.txt"),log);
        if(!saved || e!=0)throw new Exception("装配保存失败 "+e);
        Console.WriteLine(log);
    }
}













