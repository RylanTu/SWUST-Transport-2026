"""Read actual C units and extract complete functions for simulation harnesses."""
import re

def read_main(path):
    source=path.read_text(encoding='utf-8')
    return re.sub(r'^static [\w\s*]+\w+\([^;{}]*\);\s*', '', source, flags=re.M)

def c_function(source, name):
    match=re.search(r'^[\w *]+\b'+re.escape(name)+r'\([^;{}]*\)\s*\{',source,re.M)
    if match is None: raise ValueError('Missing function: '+name)
    depth=1; index=match.end()
    while depth:
        if source[index]=='{': depth+=1
        elif source[index]=='}': depth-=1
        index+=1
    return source[match.start():index]+'\n'


def read_inline(path, name):
    """读取main.c中的算法分区，供C模拟测试使用。"""
    source=path.read_text(encoding='utf-8')
    return source.split('/* INLINE_BEGIN '+name+' */',1)[1].split('/* INLINE_END '+name+' */',1)[0]


def prepare_test_headers():
    """从当前main.c生成模拟测试用的临时头，不保留重复算法源码。"""
    from pathlib import Path
    import os
    root=Path(__file__).resolve().parents[2]
    app=root/'firmware/app'
    source=(app/'main.c').read_text(encoding='utf-8')
    folder=root/'tmp/firmware-test-headers'
    folder.mkdir(parents=True,exist_ok=True)
    for name in re.findall(r'/\* INLINE_BEGIN ([^ ]+) \*/',source):
        (folder/name).write_text(read_inline(app/'main.c',name),encoding='utf-8')
    includes=[str(folder),str(app),str(root/'firmware/drivers/board')]
    previous=os.environ.get('C_INCLUDE_PATH','')
    if previous: includes.append(previous)
    os.environ['C_INCLUDE_PATH']=os.pathsep.join(includes)
    return folder
