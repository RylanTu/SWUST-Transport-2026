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
