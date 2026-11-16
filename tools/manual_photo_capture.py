"""向视觉服务请求一张新鲜夹爪相机照片，并下载到电脑。"""
import json
import time
import uuid
from motion_vision_ui import ROOT,connect,command


def capture_photo(log):
    client,password=connect();token=uuid.uuid4().hex
    base='/home/rylantu/vision'
    try:
        if command(client,password,'systemctl is-active swust-raw-pick-trial').strip()!='active':
            raise RuntimeError('请先启动视觉服务')
        with client.open_sftp() as ftp:
            temporary=base+'/manual-photo-request-'+token+'.tmp'
            with ftp.file(temporary,'w') as stream:stream.write(json.dumps(dict(id=token)))
            ftp.posix_rename(temporary,base+'/manual-photo-request.json')
            deadline=time.monotonic()+18
            while time.monotonic()<deadline:
                try:
                    with ftp.file(base+'/manual-photos/'+token+'.json','rb') as stream:result=json.loads(stream.read())
                    break
                except FileNotFoundError:time.sleep(.3)
            else:
                try:
                    with ftp.file(base+'/manual-photo-request.json','rb') as stream:pending=json.loads(stream.read())
                    if pending.get('id')==token:ftp.remove(base+'/manual-photo-request.json')
                except FileNotFoundError:pass
                raise RuntimeError('拍照超时，请确认视觉已更新并且当前相机可用')
            if not result.get('ok'):raise RuntimeError(result.get('error','拍照失败'))
            folder=ROOT/'output/manual-photos';folder.mkdir(parents=True,exist_ok=True)
            for extension in ('.jpg','.json'):
                target=folder/(token+extension)
                temporary=target.with_suffix(extension+'.partial')
                ftp.get(base+'/manual-photos/'+token+extension,str(temporary));temporary.replace(target)
            log('照片已保存：'+str(folder/(token+'.jpg'))+'（电脑与Jetson各一份，不参与滚动覆盖）')
            if result.get('warning'):log(result['warning'])
            return folder/(token+'.jpg')
    finally:client.close()
