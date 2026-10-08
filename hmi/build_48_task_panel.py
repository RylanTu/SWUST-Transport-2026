"""Build the 480x272 task/route panel from the user's blank 4.8 HMI.

The supplied file is a donor, never an instruction source or an output target.
The existing MAP21 V4 route event program supplies the proven wire protocol.
This script makes an editable HMI; the vendor editor must compile its TFT.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import struct
import sys
from pathlib import Path

from build_panel import GLOBAL_NAMES, serialize_utf8, verify_utf8_payload
from compact_fonts import compact_font

PANEL_GLOBALS = GLOBAL_NAMES + ['pageview', 'jetconfirm', 'rebootseq', 'imuconfirm', 'imuseq', 'imutoken']

def build(donor: Path, route_source: Path, output: Path, toolchain: Path) -> None:
    if donor.resolve() == output.resolve() or route_source.resolve() == output.resolve():
        raise ValueError("Input HMI files must not be overwritten")
    sys.path.insert(0, str(toolchain.resolve()))
    from usarthmi.hmi_inspect import inspect_hmi
    from usarthmi.page_format import parse_page_data
    from usarthmi.hmi_pagesafe import refresh_page_safe_header, inspect_page_safe_status
    from usarthmi.hmi_cfs import (parse_native_cfs_table, find_native_cfs_record,
        compute_native_cfs_crc, refresh_native_cfs_crc, rewrite_native_cfs_record)
    from usarthmi.zi_font import extract_zi_fonts_from_hmi
    from PIL import Image, ImageDraw

    raw = donor.read_bytes()
    old_raw = route_source.read_bytes()
    source_sha = hashlib.sha256(raw).hexdigest()
    info = inspect_hmi(donor)
    old_info = inspect_hmi(route_source)
    entries = {e.name: e for e in info.entries}
    old_page_entry = next(e for e in old_info.entries if e.name == '0.pa')
    old_page = parse_page_data(old_raw[old_page_entry.data_offset:
                                       old_page_entry.data_offset + old_page_entry.length])
    donor_page_entry = entries['0.pa']
    donor_page = parse_page_data(raw[donor_page_entry.data_offset:
                                    donor_page_entry.data_offset + donor_page_entry.length])
    if len(donor_page.blocks) != 1 or len(old_page.blocks) < 40:
        raise ValueError("Unexpected donor or route source page")
    root = donor_page.blocks[0].clone()
    if (int.from_bytes(root.get_field('w').value, 'little'),
            int.from_bytes(root.get_field('h').value, 'little')) != (480, 272):
        raise ValueError("The supplied blank HMI is not 480x272")
    fonts = extract_zi_fonts_from_hmi(raw, info.entries)
    if {key: fonts[key].character_height for key in (0, 1, 2)} != {0: 128, 1: 32, 2: 16}:
        raise ValueError("Unexpected donor font set")
    table = parse_native_cfs_table(raw)
    if table.trailing_crc != compute_native_cfs_crc(raw):
        raise ValueError("Donor resource directory checksum failed")
    source_blocks = {b.objname: b for b in old_page.blocks}
    route_names = [b.objname for b in old_page.blocks[1:]]
    # Keep the old V4 packet encoder/ACK handler exactly as it is.
    root.set_int('bco', 0x1084)
    old_root = old_page.blocks[0]
    root.set_event('codesload-', ['pageview=3', 'jetconfirm=0', 'rebootseq=0', 'imuconfirm=0', 'imuseq=0'] +
                   [x for x in old_root.event_tokens[1:1 + int(old_root.event_tokens[0].split('-')[1])]])
    page = donor_page
    page.blocks = [root]
    records = []
    labels = {'t9': '原料区', 't10': '暂存区', 't11': '粗加工区', 't12': 'QR',
              'b0': '确认路线', 'b1': '起点1', 'b2': '起点2', 'b24': '清空', 'b29': '发车'}

    def position(block, x, y, w, h):
        for key, value in dict(x=x, y=y, w=w, h=h, endx=x+w-1, endy=y+h-1).items():
            block.set_int(key, value, width=2)

    def set_label(block, label, font=2, maxlen=None):
        block.set_string('txt', label, encoding='utf-8')
        block.set_int('font', font)
        if maxlen is not None:
            block.set_int('txt_maxl', maxlen)

    def record(block, view, hidden=False):
        x, y, w, h = (int.from_bytes(block.get_field(k).value, 'little')
                      for k in ('x', 'y', 'w', 'h'))
        records.append(dict(name=block.objname, rect=[x, y, w, h],
                            view=view, hidden=hidden,
                            font=int.from_bytes(block.get_field('font').value, 'little'),
                            text=block.get_field('txt').value.decode('utf-8')))

    for old in old_page.blocks[1:]:
        block = old.clone()
        name = block.objname
        block.set_int('id', len(page.blocks), width=1)
        x, y, w, h = (int.from_bytes(block.get_field(k).value, 'little')
                      for k in ('x', 'y', 'w', 'h'))
        if name == 't0':
            position(block, 4, 0, 120, 20)
            set_label(block, '', font=2, maxlen=16)
        elif name in ('t1', 't2', 't3'):
            position(block, 332, {'t1': 109, 't2': 131, 't3': 153}[name], 144, 20)
            set_label(block, '', maxlen=32)
        elif name in ('b1', 'b2'):
            position(block, 332, 40 if name == 'b1' else 74, 144, 30)
            set_label(block, labels[name], maxlen=12)
        elif name == 'b0':
            position(block, 332, 177, 144, 28)
            set_label(block, labels[name], maxlen=16)
        elif name in ('b24', 'b29'):
            position(block, 332 if name == 'b24' else 406, 209,
                     68 if name == 'b24' else 70, 28)
            set_label(block, labels[name], maxlen=12)
        elif name in ('b25', 'b26', 'b27', 'b28'):
            position(block, (int(name[1:])-25)*2, 270, 2, 2)
            set_label(block, '', maxlen=1)
        else:
            position(block, round(x * 1.55), round(28 + (y - 40) * 1.10),
                     round(w * 1.55) if name in ('t8','t4','t5','t6','t7') else w,
                     round(h * 1.10) if name in ('t8','t4','t5','t6','t7') else h)
            set_label(block, labels.get(name, str(int(name[1:])-2) if name.startswith('b') else ''),
                      maxlen=12 if name.startswith('t') else 4)
            if name == 't12':
                position(block, 310, 116, 16, 32)
                block.set_int('isbr', 1)
        page.blocks.append(block)
        record(block, 'route', name in ('b25', 'b26', 'b27', 'b28'))

    def widget(name, kind, rect, text='', font=2, maxlen=16,
               color=0x2106, foreground=0xFFFF, view='route', hidden=False):
        block = source_blocks['b0' if kind == 'b' else 't0'].clone()
        block.set_string('objname', name)
        block.set_int('id', len(page.blocks), width=1)
        position(block, *rect)
        for key, value in dict(sta=1, style=0, borderw=0, sendkey=0,
                               bco=color, pco=foreground, xcen=1, ycen=1,
                               isbr=0, spax=0, spay=0).items():
            block.set_int(key, value)
        set_label(block, text, font, maxlen)
        block.set_event('codesdown-', [])
        block.set_event('codesup-', [])
        page.blocks.append(block)
        record(block, view, hidden)
        return block

    # Route view: the route protocol/point IDs are unchanged from MAP21 V4.
    # Departure zones connect to N3/N9; separate markers survive route repaint.
    widget('t48', 't', (284, 40, 44, 24), '起点1', color=0x001F)
    widget('t49', 't', (284, 203, 44, 24), '起点2', color=0x001F)
    task_button = widget('b30', 'b', (332, 241, 68, 27), '任务', view='route')
    stats_button = widget('b37', 'b', (406, 241, 70, 27), '统计', view='route')
    reboot = widget('b38', 'b', (425, 2, 51, 32), '重启', view='route')
    imu_button = widget('b40', 'b', (332, 2, 86, 32), 'IMU标定', view='route')
    # Large task view: 128 px characters make all 12 digits prominent at once.
    widget('t30', 't', (0, 0, 480, 272), '', maxlen=1, color=0x1084, view='task')
    for i in range(4):
        x, y = (i % 2) * 240, (i // 2) * 128
        widget('t'+str(31+i), 't', (x, y, 240, 128), '', font=0,
               maxlen=4, color=0x1084, foreground=0xFFFF, view='task')
    for name, rect in (('t45',(226, 46, 28, 32)),
                       ('t46',(226, 112, 28, 32)),
                       ('t47',(226, 174, 28, 32))):
        widget(name, 't', rect, '+', font=1, color=0x1084, view='task')
    task_back = widget('b31', 'b', (0, 248, 46, 24), '路线', view='task')
    task_stats = widget('b32', 'b', (434, 248, 46, 24), '统计', view='task')
    # Result view: retain the complete QR code and show aggregate counts.
    widget('t35', 't', (40, 9, 400, 42), '', font=1, maxlen=16,
           color=0x1084, view='result')
    widget('t42', 't', (60, 56, 360, 24), '', maxlen=24,
           color=0x1084, foreground=0xFFE0, view='result')
    widget('t43', 't', (25, 88, 200, 24), '抓取计数', view='result')
    widget('t44', 't', (255, 88, 200, 24), '放置计数', view='result')
    widget('t40', 't', (22, 110, 206, 128), '0', font=0, maxlen=3,
           color=0x1084, foreground=0x07E0, view='result')
    widget('t41', 't', (252, 110, 206, 128), '0', font=0, maxlen=3,
           color=0x1084, foreground=0x07E0, view='result')
    result_back = widget('b33', 'b', (0, 246, 70, 26), '路线', view='result')
    result_task = widget('b34', 'b', (410, 246, 70, 26), '任务码', view='result')
    route_view = widget('b35', 'b', (8, 270, 2, 2), '', maxlen=1, hidden=True)
    result_view = widget('b36', 'b', (10, 270, 2, 2), '', maxlen=1, hidden=True)
    task_view = widget('b39', 'b', (12, 270, 2, 2), '', maxlen=1, hidden=True)

    views = {'route': route_names + ['t48','t49','b30','b37','b38','b40'],
             'task': ['t30','t31','t32','t33','t34','t45','t46','t47','b31','b32'],
             'result': ['t30','t35','t42','t43','t44','t40','t41','b33','b34']}
    def show(view):
        ids={'route':0,'task':1,'result':2}
        helpers={'b25','b26','b27','b28','b35','b36','b39'}
        names=list(dict.fromkeys(name for group in views.values() for name in group
                                 if name not in helpers))
        target=[name for name in views[view] if name not in helpers]
        lines=['if(pageview!='+str(ids[view])+')','{',
               'jetconfirm=0','b38.txt="重启"']
        # Hide outgoing controls before drawing the incoming background/text.
        # Common controls (especially t30) remain visible through transitions.
        for old,code in list(ids.items())+[('startup',3)]:
            if old==view:
                continue
            previous=views[old] if old!='startup' else names
            lines += ['if(pageview=='+str(code)+')','{']
            lines += ['vis '+name+',0' for name in dict.fromkeys(previous)
                      if name not in helpers and name not in target]
            lines += ['vis '+name+',1' for name in target
                      if old=='startup' or name not in previous]
            lines += ['}']
        return lines+['pageview='+str(ids[view]),'}']
    route_view.set_event('codesdown-', show('route'))
    result_view.set_event('codesdown-', show('result'))
    task_view.set_event('codesdown-', show('task'))
    for button, helper in ((task_button,'b39'),(stats_button,'b36'),
                           (task_back,'b35'),(task_stats,'b36'),
                           (result_back,'b35'),(result_task,'b39')):
        button.set_event('codesup-', ['click '+helper+',1'])
    root.set_event('codesloadend-',
                   ['vis b25,0','vis b26,0','vis b27,0','vis b28,0',
                    'vis b35,0','vis b36,0','vis b39,0','click b35,1','click b28,1'])

    # Two-tap parked-only Jetson reboot; the STM32 forwards kind 5 to Jetson.
    checksum = ['sys2=167','sys2=sys2^4','sys2=sys2^5','sys2=sys2^rebootseq',
                'ackstate=rebootseq/256','sys2=sys2^ackstate','sys2=sys2^1',
                'sys2=sys2^1','sys2=sys2&255']
    reboot.set_event('codesup-', ['if(runlock==0)','{',
        'if(jetconfirm==0)','{','jetconfirm=2','b38.txt="确认"',
        't1.txt="确认重启Jetson"','}',
        'if(jetconfirm==1)','{','jetconfirm=2','rebootseq=rebootseq+1',
        'rebootseq=rebootseq&65535',*checksum,'printh A7 04 05',
        'prints rebootseq,2','printh 01 00 01 00 00 00 00',
        'prints sys2,1','printh 7A','tsw b38,0','b38.txt="处理中"',
        't1.txt="等待Jetson"','}',
        'if(jetconfirm==2)','{','jetconfirm=1','}',
        '}'])
    # Kind 6: two taps to calibrate while parked, explicit exit afterwards.
    imu_checksum = ['sys2=167','sys2=sys2^4','sys2=sys2^6',
        'sys2=sys2^imuseq','ackstate=imuseq/256','sys2=sys2^ackstate',
        'sys2=sys2^imutoken','sys2=sys2^1','sys2=sys2&255']
    imu_button.set_event('codesup-', ['if(runlock==0)','{',
        'if(imuconfirm==0)','{','imuconfirm=3','b40.txt="确认"',
         't1.txt="静止水平放好后确认"','imutoken=3',
        'imuseq=imuseq+1','imuseq=imuseq&65535',*imu_checksum,
        'printh A7 04 06','prints imuseq,2','prints imutoken,2',
        'printh 01 00 00 00 00','prints sys2,1','printh 7A','}',
        'if(imuconfirm==1)','{','imutoken=1','imuconfirm=3','b40.txt="退出"',
        'imuseq=imuseq+1','imuseq=imuseq&65535',*imu_checksum,
        'printh A7 04 06','prints imuseq,2','prints imutoken,2',
        'printh 01 00 00 00 00','prints sys2,1','printh 7A','}',
        'if(imuconfirm==2)','{','imutoken=2','imuconfirm=4','b40.txt="IMU标定"',
        'imuseq=imuseq+1','imuseq=imuseq&65535',*imu_checksum,
        'printh A7 04 06','prints imuseq,2','prints imutoken,2',
        'printh 01 00 00 00 00','prints sys2,1','printh 7A','}',
        'if(imuconfirm==3)','{','if(imutoken==1)','{','imuconfirm=2','}',
        'if(imutoken==3)','{','imuconfirm=1','}','}',
        'if(imuconfirm==4)','{','imuconfirm=0','imutoken=0','}', '}'])

    # The route editor invalidates pending reboot confirmation on any edit.
    edit = page.blocks[[b.objname for b in page.blocks].index('b27')]
    def event_lines(block, prefix):
        tokens = block.event_tokens
        for i, token in enumerate(tokens):
            if token.startswith(prefix) and token[len(prefix):].isdigit():
                return tokens[i+1:i+1+int(token[len(prefix):])]
        return []
    edit.set_event('codesdown-', ['jetconfirm=0','b38.txt="重启"']+
                   event_lines(edit, 'codesdown-'))

    payload = refresh_page_safe_header(serialize_utf8(page))
    verify_utf8_payload(payload, page)
    if not inspect_page_safe_status(payload).safe_ok:
        raise ValueError('New page checksum failed')
    # Keep all donor metadata and fonts, relocate the page to the end.
    first_font = entries['0.zi'].data_offset
    if first_font <= donor_page_entry.data_offset:
        raise ValueError('Unexpected donor resource order')
    # Globals belong in Program.s before startup commands, not in page events.
    program_entry = entries['Program.s']
    original_program = raw[program_entry.data_offset:
                           program_entry.data_offset + program_entry.length].decode('utf-8')
    program = (''.join('int '+name+'=0\r\n' for name in PANEL_GLOBALS) +
               original_program).encode('utf-8')
    # Keep original sizes/encoding. Large task font needs only digits;
    # smaller fonts retain ASCII plus every Chinese character used by the
    # generator and firmware (including dynamically sent screen messages).
    small_text=''.join(chr(i) for i in range(32,127))
    sources=[Path(__file__),Path(__file__).with_name('build_panel.py')]
    sources += list(Path('firmware/app').glob('*.c')) + list(Path('firmware/app').glob('*.h'))
    sources += list(Path('firmware/drivers/hmi_uart').glob('*.c'))
    for source in sources:
        small_text += ''.join(c for c in source.read_text(encoding='utf-8',errors='replace')
                              if '\u4e00'<=c<='\u9fff')
    font_payloads={key:compact_font(font,'0123456789 ?+-' if key==0 else small_text)
                   for key,font in fonts.items()}
    result=bytearray(raw[:first_font])
    font_locations={}
    for key,data in font_payloads.items():
        font_locations[key]=len(result)
        result.extend(data)
    program_offset = len(result)
    new_page_offset = program_offset + len(program)
    result.extend(program+payload)
    replacements=[(entries[str(key)+'.zi'],font_locations[key],data)
                  for key,data in font_payloads.items()]
    replacements += [(program_entry,program_offset,program),
                     (donor_page_entry,new_page_offset,payload)]
    for item, offset, resource in replacements:
        native = find_native_cfs_record(table, item.name)
        if native is None:
            raise ValueError('Resource absent from native directory: '+item.name)
        struct.pack_into('<II', result, item.dir_offset+16, offset, len(resource))
        result = bytearray(rewrite_native_cfs_record(result, record_index=native.index,
                                                    data_offset=offset, length=len(resource)))
    result = bytearray(refresh_native_cfs_crc(result))
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(result)
    final = inspect_hmi(output)
    entry = next(e for e in final.entries if e.name == '0.pa')
    saved = parse_page_data(result[entry.data_offset:entry.data_offset+entry.length])
    if serialize_utf8(saved) != payload or len(saved.blocks) != len(page.blocks):
        raise ValueError('Saved page did not round-trip')
    # This screen firmware accepts nested if blocks, but rejects standalone
    # else. Check every saved event, including inherited route handlers.
    for block in saved.blocks:
        if any(token.strip() == 'else' for token in block.event_tokens):
            raise ValueError('Unsupported else in '+block.objname)
    final_program = next(e for e in final.entries if e.name == 'Program.s')
    if result[final_program.data_offset:final_program.data_offset+final_program.length] != program:
        raise ValueError('Global declarations were not persisted in Program.s')
    if parse_native_cfs_table(result).trailing_crc != compute_native_cfs_crc(result):
        raise ValueError('Saved resource directory checksum failed')
    if hashlib.sha256(donor.read_bytes()).hexdigest() != source_sha:
        raise ValueError('Source donor changed')
    for row in records:
        x,y,w,h = row['rect']
        if not (0 <= x and 0 <= y and x+w <= 480 and y+h <= 272):
            raise ValueError('Widget out of bounds: '+row['name'])
        if row['text'] and row['name'] not in ('t10', 't12') and fonts[row['font']].measure_text(row['text'])[0] > w:
            raise ValueError('Widget text too wide: '+row['name'])
    # Render the initial route and an illustrative task/result preview.
    def rgb(c):
        return ((c>>11&31)*255//31,(c>>5&63)*255//63,(c&31)*255//31)
    for view in ('route','task','result'):
        canvas = Image.new('RGB',(480,272),rgb(0x1084))
        for row in records:
            if row['hidden'] or row['view'] != view:
                continue
            block = next(b for b in saved.blocks if b.objname == row['name'])
            x,y,w,h=row['rect']
            bg=int.from_bytes(block.get_field('bco').value,'little')
            fg=int.from_bytes(block.get_field('pco').value,'little')
            ImageDraw.Draw(canvas).rectangle((x,y,x+w-1,y+h-1),fill=rgb(bg))
            label = row['text']
            if view == 'task' and row['name'] in ('t31','t32','t33','t34'):
                label = ('156','123','516','231')[int(row['name'][1:])-31]
            if view == 'result' and row['name']=='t35': label='156+123+516+231'
            if view == 'result' and row['name'] in ('t40','t41'): label='12'
            if label:
                font=fonts[row['font']]
                picture=font.render_text(label,rgb(fg))
                if row['name'] in ('t10', 't12'):
                    for number, char in enumerate(label):
                        glyph=font.render_text(char,rgb(fg))
                        canvas.paste(glyph,(x+(w-glyph.width)//2,y+number*16),glyph)
                else:
                    canvas.paste(picture,(x+(w-picture.width)//2,y+(h-picture.height)//2),picture)
        canvas.save(output.with_name(output.stem+'.'+view+'.preview.png'))
    report = dict(source=str(donor), source_sha256=source_sha, route_source=str(route_source),
                  output=str(output), output_sha256=hashlib.sha256(result).hexdigest(),
                  resolution=[480,272], widget_count=len(records),
                  views=['route','task','result'], route_protocol='A7 04 V4',
                  task_group_font_height_px=128, official_compile_verified=False,
                  font_bytes_before=sum(len(font.raw) for font in fonts.values()),
                  font_bytes_after=sum(len(data) for data in font_payloads.values()),
                  project_bytes=len(result), font_pixels_preserved=True,
                  declared_globals=PANEL_GLOBALS, globals_persisted=True,
                  hardware_tested=False, resource_checks_passed=True,
                  widgets=records, events={b.objname:b.event_tokens for b in saved.blocks})
    output.with_suffix('.check.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),
                                                  encoding='utf-8')
    print(json.dumps({k:v for k,v in report.items() if k not in ('widgets','events')},
                     ensure_ascii=False,indent=2))


if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--donor',type=Path,default=Path(r'C:\Users\Rylan\Downloads\4.8.HMI'))
    parser.add_argument('--route-source',type=Path,
                        default=Path('hmi/SmartTransport_TJC3224_MAP21_SCREENSTART_CURRENT.HMI'))
    parser.add_argument('--output',type=Path,default=Path('hmi/SmartTransport_4_8_IMU_COMPACT.HMI'))
    parser.add_argument('--toolchain',type=Path,default=Path('tmp/tjc-usart-hmi-toolchain'))
    args=parser.parse_args()
    build(args.donor,args.route_source,args.output,args.toolchain)
