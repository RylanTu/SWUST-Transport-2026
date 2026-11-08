"""闭合后的条件性抬离验证：假设物块已抱住，检验运动/可见性，不证明夹持力。

夹住后目标随夹爪移动，不再把转盘上原位置当作独立追踪目标。
水平继承末段实测姿态速度后渐停，抬升同时进行；参数仅用于离线研究。
"""
import json
import numpy as np
from PIL import Image
import cv2
import dynamic_image_loop_sim as sim
from study_parallel_descent import anchored_config


def main():
    out=sim.ROOT/'output/post-close-follow-20261106'
    config=anchored_config(sim.simulation_config,77.30563049187968)
    geometry=sim.online.Geometry(config)
    results=[]
    for row in json.loads((out/'results.json').read_text()):
        if row['result']!='visual_reacquired_contact_unverified':continue
        trace=json.loads((out/row['case']/'trace.json').read_text())
        pose=np.array(trace[-1]['pose']);previous=np.array(trace[-2]['pose'])
        dt=trace[-1]['t']-trace[-2]['t']
        tool=geometry.tool(pose)[:3,3];old=geometry.tool(previous)[:3,3]
        velocity=(tool[:2]-old[:2])/dt
        start=tool.copy();initial_pose=pose.copy();frames=[];samples=[]
        scene=sim.Scene(config,6,-1)
        target_index={1:0,2:1,6:2}[row['color']]
        # 真值仅用于渲染已抱住物块；识别器只获得图像、姿态和已知几何高度。
        for i in range(11):
            t=i*.02
            blend=min(t,.10)
            tool[:2]=start[:2]+velocity*(blend-blend*blend/.20)
            tool[2]=start[2]+min(15.,100*t)
            q=geometry.inverse(tool[:2],tool[2],pose[2])
            step=q-pose
            feasible=geometry.corridor(pose,q) and (i==0 or np.all(np.abs(step)<=[5,2,8]))
            pose=q
            objects=sim.Scene.objects(scene)
            objects[target_index]=np.r_[tool[:2],90+(tool[2]-start[2])]
            scene.objects=lambda objects=objects:objects
            frame=scene.render(pose,1.)
            material=dict(config['materials'][str(row['color'])],color=str(row['color']))
            material['top_z_mm']=150+tool[2]-start[2]
            points=sim.online.detect(frame,geometry,pose,material)
            error=min((float(np.linalg.norm(p-tool[:2])) for p in points),default=None)
            samples.append(dict(t=t,pose=q.tolist(),clearance_mm=float(tool[2]-start[2]),
                                kinematic_step_feasible=bool(feasible),observed_error_mm=error))
            frames.append(Image.fromarray(cv2.cvtColor(cv2.resize(frame,(640,480)),cv2.COLOR_BGR2RGB)))
        frames[0].save(out/row['case']/'conditional-lift.gif',save_all=True,append_images=frames[1:],duration=100,loop=0)
        results.append(dict(case=row['case'],assumption='attached without slip; not a capture success assertion',
                            lift_mm=15,samples=samples))
    (out/'conditional-lift.json').write_text(json.dumps(results,indent=2),encoding='utf8')


if __name__=='__main__':main()
