"""留档保留1GiB空闲空间；暂停后定期复查，恢复空间后自动继续。"""
import errno
import shutil
import time
from pathlib import Path

RESERVE_BYTES = 1024 * 1024 * 1024


class ArchiveSpaceGuard:
    def __init__(self, root, reserve=RESERVE_BYTES):
        self.root = Path(root)
        self.reserve = reserve
        self.reason = None
        self.retry_at = 0.

    def pause(self, reason):
        if self.reason is None:
            self.reason = str(reason)
            print('ARCHIVE_PAUSED '+self.reason, flush=True)
        self.retry_at = time.monotonic()+5.
        return False

    def check(self, required=0, path=None):
        if self.reason is not None and time.monotonic()<self.retry_at:
            return False
        target = Path(path or self.root)
        try:
            while not target.exists() and target != target.parent:
                target = target.parent
            free = shutil.disk_usage(str(target)).free
            if free < self.reserve + required:
                return self.pause('存图已暂停：剩余空间不足，保留%dMiB；每5秒复查，空间恢复后自动继续。' % (self.reserve//(1024*1024)))
        except OSError as exc:
            return self.pause('无法检查存图空间：'+str(exc))
        if self.reason is not None:
            self.reason=None
            print('ARCHIVE_RESUMED space available',flush=True)
        return True

    def require(self, required=0):
        if not self.check(required):
            raise OSError(errno.ENOSPC, self.reason)

    def on_error(self, exc):
        if getattr(exc, 'errno', None) in (errno.ENOSPC, getattr(errno, 'EDQUOT', -1)):
            self.pause('存图已暂停：磁盘已满或配额耗尽；每5秒复查，空间恢复后自动继续。')
