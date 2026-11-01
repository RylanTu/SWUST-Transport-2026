"""仅用于Nano实机链路对照的隔离电脑服务，不访问机器人串口。"""
import argparse,sys
from pathlib import Path
R=Path(__file__).resolve().parents[1];sys.path[:0]=[str(R/'vision'),str(R/'demo/remote_vision'),str(R/'tools')]
from benchmark_partition_worker import BenchProcessor
from worker import WorkerServer
class ComparisonProcessor(BenchProcessor):
    def __init__(self):
        super().__init__()
        namespace={'__name__':'baseline_roi'}
        source=R/'output/vision-retest-20261017/roi-adoption/joint_roi_before.py.txt'
        exec(compile(source.read_text(encoding='utf-8-sig'),str(source),'exec'),namespace)
        self.baseline_roi=namespace['JointROI']()
    def process(self,meta,frames):
        task=meta['task'];params=meta.get('params',{})
        use_baseline=(task=='joint_prepare' and params.get('roi_baseline')) or (task=='joint_finish' and params.get('plan_id') in self.baseline_roi.plans)
        active=self.joint_roi
        if use_baseline:self.joint_roi=self.baseline_roi
        try:return super().process(meta,frames)
        finally:self.joint_roi=active
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--token-file',type=Path,required=True);p.add_argument('--port',type=int,default=18974);args=p.parse_args()
    proc=ComparisonProcessor();proc.warmup();server=WorkerServer(('0.0.0.0',args.port),proc,args.token_file.read_text(encoding='utf-8-sig').strip());server.previews=None
    print('NANO FULL COMPARISON WORKER READY',args.port,flush=True)
    try:server.serve_forever()
    finally:server.server_close()
