using System;
using System.IO;
using System.Runtime.InteropServices;
using SolidWorks.Interop.sldworks;
public static class VerifyNanoNative {
    public static void Run(string folder) {
        ISldWorks app=(ISldWorks)Marshal.GetActiveObject("SldWorks.Application");
        string log="";
        foreach(string name in new[]{"底座","上盖"}) {
            IModelDoc2 d=app.GetOpenDocumentByName(Path.Combine(folder,name+"_底座包边定稿版.SLDPRT")) as IModelDoc2;
            object[] bs=((IPartDoc)d).GetBodies2(0,false) as object[];
            IBody2 body=(IBody2)bs[0];double[] b=(double[])body.GetBodyBox();
            // GetBodyBox 只是近似包络，用六个方向的实际极值核对尺寸。
            for(int k=0;k<6;k++) {
                double x,y,z;double[] dir=new double[3];dir[k%3]=k<3?-1:1;
                if(!body.GetExtremePoint(dir[0],dir[1],dir[2],out x,out y,out z))throw new Exception("极值查询失败");
                b[k]=new double[]{x,y,z}[k%3];
            }
            string line=name+" mm="+string.Join(",",Array.ConvertAll(b,v=>(v*1000).ToString("F5")))+" check="+body.Check2();
            log+=line+"\r\n";
            if(Math.Abs((b[3]-b[0])*1000-105)>.05 || Math.Abs((b[4]-b[1])*1000-86)>.05)throw new Exception("尺寸不符 "+line);
        }
        IModelDoc2 asm=app.GetOpenDocumentByName(Path.Combine(folder,"Nano紧凑外壳_底座包边定稿版.SLDASM")) as IModelDoc2;
        object[] cs=((IAssemblyDoc)asm).GetComponents(false) as object[];
        if(cs.Length!=2)throw new Exception("装配组件数量异常");
        foreach(object obj in cs){
            IComponent2 c=(IComponent2)obj;double[] t=(double[])c.Transform2.ArrayData;
            log+=c.Name2+" path="+c.GetPathName()+" transform="+string.Join(",",t)+"\r\n";
            if(Math.Abs(t[9])+Math.Abs(t[10])+Math.Abs(t[11])>1e-8)throw new Exception("装配位置异常");
        }
        File.WriteAllText(Path.Combine(folder,"尺寸与装配检查.txt"),log);Console.WriteLine(log);
    }
}








