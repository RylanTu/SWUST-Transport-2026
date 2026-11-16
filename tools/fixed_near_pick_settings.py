"""上位机保存近车侧保底策略，构建和快速部署均读取同一份配置。"""
import json
from pathlib import Path


def save_pick_timeout(folder, seconds):
    seconds = float(seconds)
    if not 1 <= seconds <= 300 or not seconds.is_integer():
        raise ValueError('单块超时请输入 1～300 的整数秒。')
    folder = Path(folder)
    for name in ('indexed_search.rule-trial.json', 'dynamic_pick_calibration.trial.json'):
        path = folder/name
        data = json.loads(path.read_text(encoding='utf8'))
        target = data if name.startswith('indexed_search') else data['indexed_search']
        target['pick_timeout_seconds'] = int(seconds)
        if name.startswith('dynamic_pick'):
            data['limits']['timeout_seconds'] = seconds if target.get('timeout_skip_enabled',False) else 40.
        temporary = path.with_suffix(path.suffix+'.tmp')
        temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf8')
        temporary.replace(path)


def save_timeout_skip_enabled(folder, enabled):
    folder = Path(folder)
    for name in ('indexed_search.rule-trial.json', 'dynamic_pick_calibration.trial.json'):
        path = folder/name
        data = json.loads(path.read_text(encoding='utf8'))
        target = data if name.startswith('indexed_search') else data['indexed_search']
        target['timeout_skip_enabled'] = bool(enabled)
        if name.startswith('dynamic_pick'):
            data['limits']['timeout_seconds'] = target.get('pick_timeout_seconds',40) if enabled else 40.
        temporary = path.with_suffix(path.suffix+'.tmp')
        temporary.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf8')
        temporary.replace(path)


def save_fixed_near_pick(folder, enabled):
    folder=Path(folder)
    rule_path=folder/'indexed_search.rule-trial.json'
    runtime_path=folder/'dynamic_pick_calibration.trial.json'
    rule=json.loads(rule_path.read_text(encoding='utf8'))
    runtime=json.loads(runtime_path.read_text(encoding='utf8'))
    rule['fixed_near_pick']=bool(enabled)
    runtime['indexed_search']['fixed_near_pick']=bool(enabled)
    for path,data in ((rule_path,rule),(runtime_path,runtime)):
        temporary=path.with_suffix(path.suffix+'.tmp')
        temporary.write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf8')
        temporary.replace(path)


def save_skip_black_pick(folder, enabled):
    folder=Path(folder)
    for name in ('indexed_search.rule-trial.json','dynamic_pick_calibration.trial.json'):
        path=folder/name
        data=json.loads(path.read_text(encoding='utf8'))
        target=data if name.startswith('indexed_search') else data['indexed_search']
        target['skip_black_pick']=bool(enabled)
        temporary=path.with_suffix(path.suffix+'.tmp')
        temporary.write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf8')
        temporary.replace(path)
