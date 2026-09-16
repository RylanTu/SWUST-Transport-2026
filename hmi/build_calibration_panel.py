"""Add a color-calibration view to the existing MAP21 page, preserving its model."""
import argparse
import ast
import hashlib
import json
import re
from pathlib import Path
import struct
import sys

from build_panel import serialize_utf8, verify_utf8_payload, panel_simulator

CAL_GLOBALS = ('calview calpending calseq calack calaction calgroup calcolor calstate '
               'calerror calquality calcover calresult calh cals calv calreset').split()


def branch(condition, body):
    return ['if('+condition+')', '{', *body, '}']


def event_lines(block, prefix):
    for i, token in enumerate(block.event_tokens):
        if token.startswith(prefix) and token[len(prefix):].isdigit():
            return block.event_tokens[i+1:i+1+int(token[len(prefix):])]
    return []


def build(source, output, toolchain):
    if source.resolve() == output.resolve():
        raise ValueError('Source HMI must be preserved')
    sys.path.insert(0, str(toolchain.resolve()))
    from usarthmi.hmi_inspect import inspect_hmi
    from usarthmi.page_format import parse_page_data
    from usarthmi.hmi_pagesafe import inspect_page_safe_status, refresh_page_safe_header
    from usarthmi.hmi_cfs import (parse_native_cfs_table, find_native_cfs_record,
        compute_native_cfs_crc, refresh_native_cfs_crc, rewrite_native_cfs_record)
    from usarthmi.zi_font import extract_zi_fonts_from_hmi
    from PIL import Image, ImageDraw
    raw = source.read_bytes()
    inspection = inspect_hmi(source)
    entries = {e.name: e for e in inspection.entries}
    entry = entries['0.pa']
    original = raw[entry.data_offset:entry.data_offset+entry.length]
    page = parse_page_data(original)
    if serialize_utf8(page) != original or not inspect_page_safe_status(original).safe_ok:
        raise ValueError('Unsupported or invalid donor page')
    if entry.data_offset+entry.length != len(raw):
        raise ValueError('Expected the active page to be the last resource')
    table = parse_native_cfs_table(raw)
    if table.trailing_crc != compute_native_cfs_crc(raw):
        raise ValueError('Invalid donor directory checksum')
    font = extract_zi_fonts_from_hmi(raw, inspection.entries)[0]
    templates = {b.objname: b for b in page.blocks}
    if 'b30' in templates:
        raise ValueError('Donor already has calibration controls')
    root = templates['page0']
    normal = [b.objname for b in page.blocks[1:] if b.objname not in ('b25', 'b26', 'b27', 'b28')]
    # Reserve the upper right corner for entry; task code still fits on the left.
    templates['t0'].set_int('w', 196, width=2)
    templates['t0'].set_int('endx', 199, width=2)
    records = []
    bg, card, white, blue = 0x1084, 0x2106, 0xFFFF, 0x049F

    def widget(name, kind, rect, text, color=card, foreground=white, hidden=False):
        block = templates['b0' if kind == 'b' else 't0'].clone()
        block.set_string('objname', name)
        block.set_int('id', len(page.blocks), width=1)
        x, y, w, h = rect
        for key, value in dict(x=x, y=y, w=w, h=h, endx=x+w-1, endy=y+h-1).items():
            block.set_int(key, value, width=2)
        for key, value in dict(font=0, sta=1, style=0, borderw=0, sendkey=0,
                              bco=color, pco=foreground, xcen=1, ycen=1,
                              txt_maxl=96, isbr=0, spax=0, spay=0).items():
            block.set_int(key, value)
        if kind == 'b':
            block.set_int('bco2', blue)
            block.set_int('pco2', white)
        block.set_string('txt', text, encoding='utf-8')
        block.set_event('codesdown-', [])
        block.set_event('codesup-', [])
        page.blocks.append(block)
        records.append(dict(name=name, rect=rect, text=text, bco=color, pco=foreground, hidden=hidden))
        return block

    entry_button = widget('b30', 'b', (204, 0, 112, 20), '颜色标定', blue)
    normal.append('b30')
    widget('t13', 't', (4, 0, 312, 20), '颜色标定', bg)
    group_buttons = [widget('b31', 'b', (4, 24, 154, 24), '物料'),
                     widget('b32', 'b', (162, 24, 154, 24), '色环')]
    colors = ('红1', '黄2', '蓝3', '绿4', '黑5', '浅蓝6')
    color_buttons = [widget('b'+str(33+i), 'b', (4+(i % 3)*106, 54+(i//3)*30, 100, 26), label)
                     for i, label in enumerate(colors)]
    widget('t14', 't', (4, 114, 312, 18), '色面填满镜头中心20%区域', bg)
    widget('t15', 't', (4, 136, 312, 20), '准备中', bg, 0xFFE0)
    widget('t16', 't', (4, 158, 312, 18), '质量 / 覆盖率 / 识别结果', bg)
    actions = [widget('b'+str(39+i), 'b', (4+i*78, 180, 74, 24), label, blue)
               for i, label in enumerate(('采样', '试识别', '保存', '取消'))]
    tunes = [widget('b'+str(43+i), 'b', (4+i*78, 210, 74, 26), label)
             for i, label in enumerate(('H±3', 'S±15', 'V±20'))]
    reset = widget('b46', 'b', (238, 210, 78, 26), '恢复默认')
    helpers = {i: widget('b'+str(i), 'b', (0, 0, 2, 2), '', bg, hidden=True) for i in range(47, 52)}
    overlay = [r['name'] for r in records if r['name'] != 'b30' and not r['hidden']]
    controls = ['b'+str(i) for i in range(31, 47)]
    root.set_event('codesload-', event_lines(root, 'codesload-') +
                   [name+'=0' for name in CAL_GLOBALS]+['calgroup=1', 'calcolor=1'])
    root.set_event('codesloadend-', event_lines(root, 'codesloadend-')+
                   ['vis '+name+',0' for name in overlay]+['vis b'+str(i)+',0' for i in helpers])
    route_reply = event_lines(templates['b25'], 'codesdown-')
    templates['b25'].set_event('codesdown-', branch('calview==0', route_reply+
                    branch('runlock==1', ['tsw b30,0'])+branch('runlock==0', ['tsw b30,1'])))

    def operation(action):
        return branch('calpending==0', ['calaction='+str(action), 'click b48,1'])

    entry_button.set_event('codesup-', branch('runlock==0', branch('calview==0', [
        'calview=1', 'calgroup=1', 'calcolor=1', 'calh=0', 'cals=0', 'calv=0',
        'calpending=0', 'cfgok=0', 'cfgprobe=0', 'ackpath=0',
        *['vis '+name+',0' for name in normal], *['vis '+name+',1' for name in overlay],
        't15.txt="准备中"', 'b43.txt="H±3"', 'b44.txt="S±15"', 'b45.txt="V±20"',
        'calaction=1', 'click b49,1', 'click b48,1'])))
    for i, button in enumerate(group_buttons, 1):
        button.set_event('codesup-', branch('calpending==0', [
            'calgroup='+str(i), 'calreset=0', 'b46.txt="恢复默认"',
            't15.txt="请采样或试识别"', 'click b49,1']))
    for i, button in enumerate(color_buttons, 1):
        button.set_event('codesup-', branch('calpending==0', [
            'calcolor='+str(i), 'calreset=0', 'b46.txt="恢复默认"',
            't15.txt="请采样或试识别"', 'click b49,1']))
    for i, button in enumerate(actions, 2):
        button.set_event('codesup-', operation(i))
    actions[3].set_event('codesup-', branch('calpending==1', ['click b51,1'])+operation(5))
    for i, button in enumerate(tunes, 7):
        button.set_event('codesup-', operation(i))
    reset.set_event('codesup-', branch('calpending==0', [
        'sys2=calreset', *branch('sys2==0', ['calreset=1', 'b46.txt="再次点击"']),
        *branch('sys2==1', ['calaction=6', 'click b48,1'])]))
    # Kind 4 uses the same checked 14-byte envelope as route selection.
    transmit = ['calpending=1', 'calreset=0', 'b46.txt="恢复默认"',
                'calseq=calseq+1', 'calseq=calseq&65535',
                *['tsw '+name+',0' for name in controls], 'tsw b42,1', 'b42.txt="重发"',
                't15.txt="处理中"', 'click b51,1']
    resend = ['sys2=167', 'sys2=sys2^4', 'sys2=sys2^4', 'sys2=sys2^calseq',
                'calstate=calseq/256', 'sys2=sys2^calstate', 'sys2=sys2^calaction',
                'sys2=sys2^calgroup', 'sys2=sys2^calcolor', 'sys2=sys2&255',
                'printh A7 04 04', 'prints calseq,2', 'prints calaction,2',
                'prints calgroup,1', 'prints calcolor,4', 'prints sys2,1', 'printh 7A']
    helpers[48].set_event('codesdown-', transmit)
    helpers[51].set_event('codesdown-', resend)
    paint = ['b31.bco=8454', 'b32.bco=8454']
    paint += branch('calgroup==1', ['b31.bco=1183'])+branch('calgroup==2', ['b32.bco=1183'])
    for i in range(1, 7):
        paint += ['b'+str(i+32)+'.bco=8454']+branch('calcolor=='+str(i), ['b'+str(i+32)+'.bco=1183'])
    helpers[49].set_event('codesdown-', paint)
    exit_view = ['calview=0', 'runlock=0', 'calpending=0',
                 *['vis '+name+',0' for name in overlay], *['vis '+name+',1' for name in normal],
                 *['tsw b'+str(i)+',1' for i in range(25)], 'tsw b30,1',
                 'click b27,1', 'click b28,1']
    helpers[50].set_event('codesdown-', exit_view)
    acknowledge = ['calpending=0', 'b42.txt="取消"', *['tsw '+name+',1' for name in controls]]
    messages = {1: '请选择颜色并采样', 2: '采样完成，请试识别', 3: '试识别通过',
                6: '默认已载入，保存后生效', 11: '配置损坏，使用默认参数'}
    for state, text in messages.items():
        acknowledge += branch('calstate=='+str(state), ['t15.txt="'+text+'"'])
    for state, variable, label, values in ((7, 'calh', 'H', (3, 6, 10)),
                                           (8, 'cals', 'S', (15, 30, 45)),
                                           (9, 'calv', 'V', (20, 40, 60))):
        body = [variable+'='+variable+'+1']+branch(variable+'==3', [variable+'=0'])
        for i, value in enumerate(values):
            body += branch(variable+'=='+str(i), ['b'+str(state+36)+'.txt="'+label+'±'+str(value)+'"'])
        body += ['t15.txt="容差已改，请试识别"']
        acknowledge += branch('calstate=='+str(state), body)
    errors = {1: '摄像头或控制参数错误', 2: '采样不纯，请重新摆放', 3: '标定状态丢失，请取消',
              4: '请完成采样及试识别', 5: '保存失败，请重试', 6: '颜色混淆，调整后再试',
              8: '视觉忙，请取消后重进', 9: '标定参数错误', 10: '视觉无响应，重试或取消'}
    acknowledge += branch('calstate==10', sum((branch('calerror=='+str(code),
                         ['t15.txt="'+text+'"']) for code, text in errors.items()), []))
    acknowledge += branch('calstate==4', ['click b50,1', 't3.txt="标定已保存"'])
    acknowledge += branch('calstate==5', ['click b50,1', 't3.txt="已取消标定"'])
    helpers[47].set_event('codesdown-', branch('calview==1', branch('calpending==1',
                       branch('calack==calseq', acknowledge))))
    from grasp_view import add_grasp_view
    mech_globals=add_grasp_view(page,templates,records,widget,root,normal,overlay,controls,entry_button,helpers)
    # txt_maxl reserves runtime RAM even for invisible buttons. Size each new
    # buffer in UTF-8 bytes from initial and dynamic labels, not a blanket 96.
    new_blocks = {b.objname: b for b in page.blocks if b.objname in {r['name'] for r in records}}
    capacities = {name: len(b.get_field('txt').value) for name, b in new_blocks.items()}
    for block in page.blocks:
        for token in block.event_tokens:
            if '.txt="' in token and not token.startswith('if('):
                target, literal = token.split('=', 1)
                name = target.split('.')[0]
                if name in capacities:
                    capacities[name] = max(capacities[name], len(json.loads(literal).encode('utf-8')))
    # STM32 supplies t16 as "Q100% C100% COLOR6"; retain its longer initial label.
    capacities['t16'] = max(capacities['t16'], 48)
    capacities['t14']=max(capacities['t14'],40)
    capacities['t15']=max(capacities['t15'],24)
    # Match actual UTF-8 firmware labels to the device font, geometry and RAM.
    firmware=Path(__file__).resolve().parents[1]/'firmware/app'
    runtime_labels={}
    for name,file,array in (('t15','grasp_params.c','gp_names[GP_COUNT]'),('t14','main.c','status[]')):
        code=(firmware/file).read_text(encoding='utf-8')
        literals=code.split(array+'={',1)[1].split('};',1)[0]
        labels=[ast.literal_eval(literal).encode("latin1").decode("utf-8") for literal in re.findall(r'"[^"\\]*(?:\\.[^"\\]*)*"',literals)]
        runtime_labels[name]=labels
        capacities[name]=max(capacities[name],max(len(label.encode('utf-8')) for label in labels))
        for label in labels:
            assert font.measure_text(label)[0]<=308,label
            assert all(font._map_char_to_codepoint(c) in font.glyphs for c in label),label
    for name, capacity in capacities.items():
        new_blocks[name].set_int('txt_maxl', max(1, capacity+1))
    buffer_bytes = sum(max(1, capacity+1) for capacity in capacities.values())
    buffer_savings = 96*26-buffer_bytes
    # Relative estimate anchored to the user's official compiler report.
    estimated_total_ram = 124+3896-buffer_savings+4*64+4*len(mech_globals)
    assert estimated_total_ram <= 3584-256, 'Insufficient screen RAM headroom'
    patched = refresh_page_safe_header(serialize_utf8(page))
    verify_utf8_payload(patched, page)
    program_entry, font_entry = entries['Program.s'], entries['0.zi']
    if font_entry.data_offset+font_entry.length != entry.data_offset:
        raise ValueError('Unexpected font/page layout')
    program = raw[program_entry.data_offset:program_entry.data_offset+program_entry.length].decode('utf-8')
    program = (''.join('int '+name+'=0\r\n' for name in CAL_GLOBALS+mech_globals)+program).encode('utf-8')
    program_offset = font_entry.data_offset
    font_bytes = raw[font_entry.data_offset:font_entry.data_offset+font_entry.length]
    font_offset, page_offset = program_offset+len(program), program_offset+len(program)+len(font_bytes)
    result = bytearray(raw[:program_offset]+program+font_bytes+patched)
    for item, offset, length in ((program_entry, program_offset, len(program)),
                                 (font_entry, font_offset, len(font_bytes)), (entry, page_offset, len(patched))):
        native = find_native_cfs_record(table, item.name)
        if native is None or (native.data_offset, native.length) != (item.data_offset, item.length):
            raise ValueError('Resource directories disagree')
        struct.pack_into('<II', result, item.dir_offset+16, offset, length)
        result = bytearray(rewrite_native_cfs_record(result, record_index=native.index, data_offset=offset, length=length))
    result = refresh_native_cfs_crc(result)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(result)
    final = inspect_hmi(output)
    final_entry = next(e for e in final.entries if e.name == '0.pa')
    final_page = parse_page_data(result[final_entry.data_offset:final_entry.data_offset+final_entry.length])
    assert serialize_utf8(final_page) == patched
    assert inspect_page_safe_status(patched).safe_ok
    assert parse_native_cfs_table(result).trailing_crc == compute_native_cfs_crc(result)
    assert extract_zi_fonts_from_hmi(result, final.entries)[0].raw == font_bytes
    assert source.read_bytes() == raw
    for before, after in zip(inspection.entries, final.entries):
        if before.name not in ('Program.s', '0.zi', '0.pa'):
            assert before.to_dict() == after.to_dict()
            assert raw[before.data_offset:before.data_offset+before.length] == result[after.data_offset:after.data_offset+after.length]
    for i, record in enumerate(records):
        if record['hidden']:
            continue
        x, y, w, h = record['rect']
        assert 0 <= x < x+w <= 320 and 0 <= y < y+h <= 240
        assert font.measure_text(record['text'])[0] <= w-4
        for other in records[i+1:]:
            if other['hidden'] or record['name'] in ('b30','b52') or other['name'] in ('b30','b52'):
                continue  # entry belongs to the route view, the others to calibration.
            xx, yy, ww, hh = other['rect']
            assert not (x < xx+ww and xx < x+w and y < yy+hh and yy < y+h)
    for block in final_page.blocks:
        if block.objname not in [r['name'] for r in records]:
            continue
        record = next(r for r in records if r['name'] == block.objname)
        for token in block.event_tokens:
            if '.txt="' in token:
                target, text = token.split('=', 1)
                text = json.loads(text)
                target_record = next((r for r in records if r['name'] == target.split('.')[0]), None)
                if target_record:
                    assert font.measure_text(text)[0] <= target_record['rect'][2]-4, text
                assert all(font._map_char_to_codepoint(c) in font.glyphs for c in text)
    report = dict(source=str(source), output=str(output), sha256=hashlib.sha256(result).hexdigest(),
        resolution=[320, 240], views=['route', 'color calibration','mechanical tuning'], globals=CAL_GLOBALS+mech_globals,
        resource_and_utf8_checks_passed=True, official_compile_verified=False, hardware_tested=False,
        text_buffer_bytes=buffer_bytes, text_buffer_savings_bytes=buffer_savings,
        estimated_total_ram_bytes=estimated_total_ram, runtime_ram_limit_bytes=3584,
        ram_estimate_basis='Relative to reported official compile: global 124 + page 3896; recompile required',
        widgets=records, events={b.objname: b.event_tokens for b in final_page.blocks})
    output.with_suffix('.check.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    def rgb(c):
        return ((c >> 11 & 31)*255//31, (c >> 5 & 63)*255//63, (c & 31)*255//31)
    image = Image.new('RGB', (320, 240), rgb(bg))
    draw = ImageDraw.Draw(image)
    for record in records:
        if record['hidden'] or record['name'] in ('b30','b52'):
            continue
        x, y, w, h = record['rect']
        draw.rectangle((x, y, x+w-1, y+h-1), fill=rgb(record['bco']))
        label = font.render_text(record['text'], rgb(record['pco']))
        image.paste(label, (x+(w-label.width)//2, y+(h-label.height)//2), label)
    image.resize((960, 720), Image.Resampling.NEAREST).save(output.with_suffix('.preview.png'))
    from grasp_view import LABELS
    for record in records:
        name=record['name']
        if record['hidden'] or name in ('b30','b52'):continue
        text=LABELS.get(int(name[1:]),record['text']) if name.startswith('b') else {
            't13':'机械参数实验','t14':'先手动摆到零位再确认','t15':'准备角度','t16':'GP_D_HOME=549 / 54.9deg'}.get(name,record['text'])
        x,y,w,h=record['rect'];draw.rectangle((x,y,x+w-1,y+h-1),fill=rgb(record['bco']))
        label=font.render_text(text,rgb(record['pco']));image.paste(label,(x+(w-label.width)//2,y+(h-label.height)//2),label)
    image.resize((960,720),Image.Resampling.NEAREST).save(output.with_suffix('.grasp.preview.png'))
    print(json.dumps({k: v for k, v in report.items() if k not in ('widgets', 'events')}, ensure_ascii=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--source', type=Path, default=Path('hmi/SmartTransport_TJC3224_MAP21_SIZEFIX.HMI'))
    parser.add_argument('--output', type=Path, default=Path('hmi/SmartTransport_TJC3224_MAP21_GRASP_UNIVERSAL.HMI'))
    parser.add_argument('--toolchain', type=Path, default=Path('tmp/tjc-usart-hmi-toolchain'))
    args = parser.parse_args()
    build(args.source, args.output, args.toolchain)
