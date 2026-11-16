"""同一发布文件集合用于上传、部署比较和进程启动版本；兼容Python 3.6。"""
import hashlib
import json
from pathlib import Path


def source_files(folder=None):
    return sorted(Path(folder or Path(__file__).parent).glob('*.py'))


def source_manifest(folder=None):
    return {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files(folder)}


def source_digest(folder=None):
    return hashlib.sha256(json.dumps(source_manifest(folder), sort_keys=True,
                                    separators=(',', ':')).encode('utf8')).hexdigest()
