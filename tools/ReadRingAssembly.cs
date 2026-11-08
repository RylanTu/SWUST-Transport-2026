using System;
using System.IO;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;

// 只读提取当前非副本装配引用、变换及圆柱/锥面；不重建、不保存、不改配合。
public static class ReadRingAssembly {
    [DllImport("oleaut32.dll", PreserveSig=false)]
    static extern void GetActiveObject(ref Guid clsid, IntPtr reserved,
        [MarshalAs(UnmanagedType.IUnknown)] out object result);
    static string Values(double[] values) { return values==null?"":string.Join(",",values); }
    static void Faces(IModelDoc2 doc, TextWriter log) {
        object[] bodies=((IPartDoc)doc).GetBodies2(0,false) as object[];
        if(bodies==null)return;
        foreach(IBody2 body in bodies) {
            log.WriteLine("BOX|"+Values((double[])body.GetBodyBox()));
            foreach(IFace2 face in (object[])body.GetFaces()) {
                ISurface surface=(ISurface)face.GetSurface();
                if(surface.IsCylinder()) log.WriteLine("CYL|"+Values((double[])surface.CylinderParams)+"|"+Values((double[])face.GetBox()));
                if(surface.IsCone()) log.WriteLine("CONE|"+Values((double[])surface.ConeParams)+"|"+Values((double[])face.GetBox()));
            }
        }
    }
    public static void Run(string assembly, string material, string output) {
        object active; Guid id=Type.GetTypeFromProgID("SldWorks.Application").GUID;
        try { GetActiveObject(ref id,IntPtr.Zero,out active); }
        catch(COMException) { active=Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application")); }
        ISldWorks app=(ISldWorks)active;
        using(var log=new StreamWriter(output)) {
            int e=0,w=0;
            IModelDoc2 doc=app.GetOpenDocumentByName(assembly) as IModelDoc2;
            if(doc==null)doc=app.OpenDoc6(assembly,2,3,"",ref e,ref w) as IModelDoc2;
            log.WriteLine("ASSEMBLY|"+assembly+"|"+e+"|"+w);
            if(doc==null)throw new Exception("Assembly open failed "+e);
            foreach(IComponent2 c in (object[])((IAssemblyDoc)doc).GetComponents(false)) {
                if(!c.Name2.Contains("环形") && !c.Name2.Contains("手爪固定") && !c.Name2.Contains("齿轮20"))continue;
                log.WriteLine("COMP|"+c.Name2+"|"+c.GetPathName()+"|suppressed="+c.IsSuppressed());
                if(c.Transform2!=null)log.WriteLine("TRANSFORM|"+Values((double[])c.Transform2.ArrayData));
                if(c.Name2.Contains("环形")) {
                    IModelDoc2 part=c.GetModelDoc2() as IModelDoc2;
                    if(part==null)part=app.OpenDoc6(c.GetPathName(),1,3,"",ref e,ref w) as IModelDoc2;
                    if(part!=null)Faces(part,log);
                }
            }
            IModelDoc2 block=app.GetOpenDocumentByName(material) as IModelDoc2;
            if(block==null)block=app.OpenDoc6(material,1,3,"",ref e,ref w) as IModelDoc2;
            log.WriteLine("MATERIAL|"+material+"|"+e+"|"+w);
            if(block!=null)Faces(block,log);
        }
    }
}
