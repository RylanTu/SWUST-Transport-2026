"""Expand only the extracted app modules for existing C harness tests."""
import re

MODULES = {'navigation_graph.h','navigation_route.h','station_alignment.h',
           'match_actions.h','placement_actions.h'}

def read_main(path):
    source=path.read_text(encoding='utf-8')
    def expand(match):
        name=match.group(1)
        return match.group(0)+'\n'+read_main(path.with_name(name)) if name in MODULES else match.group(0)
    return re.sub(r'#include "([^"]+)"',expand,source)
