"""Material-camera preview in the production 640x480 coordinate system; no UART."""
import argparse
import json
import cv2
from recognition import open_camera, working_frame, material_top_circles


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--frames', type=int, default=0)
    parser.add_argument('--center-u', type=float, default=341.5)
    parser.add_argument('--center-v', type=float, default=207)
    args = parser.parse_args()
    cap = open_camera('csi:0', group='material')
    count = 0
    try:
        while args.frames<=0 or count<args.frames:
            ok, native = cap.read()
            if not ok:
                raise RuntimeError('Camera read failed')
            frame = working_frame(native)
            rows=[]
            for candidate in material_top_circles(frame):
                u,v,r=candidate['u'],candidate['v'],candidate['r']
                rows.append(dict(u=u,v=v,r=r,color=candidate['color'],du=u-args.center_u,dv=v-args.center_v))
                cv2.circle(frame,(round(u),round(v)),round(r),(0,255,0),2)
                cv2.putText(frame,'u=%.1f v=%.1f du=%.1f dv=%.1f'%(u,v,u-args.center_u,v-args.center_v),(10,455),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,0),1)
            cv2.line(frame,(round(args.center_u),0),(round(args.center_u),479),(0,255,255),1)
            cv2.line(frame,(0,round(args.center_v)),(639,round(args.center_v)),(0,255,255),1)
            cv2.rectangle(frame,(0,0),(639,479),(255,0,0),1)
            if count%15==0:
                print(json.dumps(dict(frame=count,candidates=rows)),flush=True)
            count+=1
            if not args.headless:
                cv2.imshow('Raw grasp debug - Q exits',frame)
                if cv2.waitKey(1)&255 in (ord('q'),27):
                    break
    finally:
        cap.release()
        if not args.headless:
            cv2.destroyAllWindows()


if __name__=='__main__':
    main()
