"""Read actual C units and extract complete functions for simulation harnesses."""
import re

def read_main(path):
    app=path.parent
    definitions=(app/'robot_internal.h').read_text(encoding='utf-8').split('/* Shared match state;')[0]
    units=('robot_app.c','robot_io.c','robot_startup.c','robot_navigation.c','robot_arm.c','robot_placement.c')
    source=definitions+'\n'+'\n'.join((app/name).read_text(encoding='utf-8') for name in units)
    source=source.replace('#include "robot_internal.h"','')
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
