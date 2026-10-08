"""Split the compact panel into native pages while retaining UART route protocol."""
import copy
import argparse
import json
import struct
import sys
from pathlib import Path
sys.path.insert(0,str(Path('tmp/tjc-usart-hmi-toolchain').resolve()))
sys.path.insert(0,str(Path('hmi').resolve()))
from usarthmi.hmi_inspect import inspect_hmi
from usarthmi.page_format import parse_page_data
from usarthmi.hmi_cfs import parse_native_cfs_table,refresh_native_cfs_crc,compute_native_cfs_crc
from usarthmi.hmi_pagesafe import refresh_page_safe_header,inspect_page_safe_status
from build_panel import serialize_utf8,verify_utf8_payload

SOURCE=Path('hmi/SmartTransport_4_8_IMU.HMI')
FONT_SOURCE=Path('hmi/SmartTransport_4_8_IMU_COMPACT.HMI')
OUTPUT=Path('hmi/SmartTransport_4_8_THREE_PAGE_REPAIRED.HMI')
TEMPLATE=Path('hmi/SmartTransport_4_8_THREE_PAGE_TEMPLATE.HMI')

def declared_project_pages(manifest):
    """Read declarations without changing the official project safety stamp."""
    data = bytes(manifest)
    reference_offset, count = struct.unpack_from('<II', data, 0x18)
    if reference_offset != 96 or len(data) != reference_offset + count * 16:
        raise ValueError('Unsupported main.HMI resource manifest')
    references = [bytes(data[i:i+16])
                  for i in range(reference_offset, len(data), 16)]
    return [r[8:].rstrip(b'\0').decode('ascii')
            for r in references if r[:8].rstrip(b'\0') == b'pa']

def build(project_template=TEMPLATE, output=OUTPUT):
    if not project_template.is_file():
        raise ValueError('An official-editor-saved three-page template is required: '
                         + str(project_template))
    raw=SOURCE.read_bytes(); info=inspect_hmi(SOURCE)
    entries={e.name:e for e in info.entries if e.name}
    font_raw=FONT_SOURCE.read_bytes(); font_info=inspect_hmi(FONT_SOURCE)
    font_entries={e.name:e for e in font_info.entries if e.name}
    container=project_template.read_bytes(); template_info=inspect_hmi(project_template)
    template_entries={e.name:e for e in template_info.entries if e.name}
    manifest_entry=template_entries['main.HMI']
    manifest=container[manifest_entry.data_offset:manifest_entry.data_offset+manifest_entry.length]
    if declared_project_pages(manifest) != ['0.pa','1.pa','2.pa']:
        raise ValueError('Create page0, page1 and page2 in the official editor first')
    for name in ('0.zi','1.zi','2.zi'):
        donor=font_entries[name]; existing=template_entries[name]
        if font_raw[donor.data_offset:donor.data_offset+donor.length] != container[existing.data_offset:existing.data_offset+existing.length]:
            raise ValueError('Template must preserve the compact donor fonts: '+name)
    if manifest[8:24] != raw[entries['main.HMI'].data_offset+8:entries['main.HMI'].data_offset+24]:
        # Display direction is the only device header byte allowed to differ.
        donor_header=bytearray(raw[entries['main.HMI'].data_offset+8:entries['main.HMI'].data_offset+24])
        template_header=bytearray(manifest[8:24])
        donor_header[4]=template_header[4]
        if donor_header != template_header:
            raise ValueError('Template device/version/encoding does not match compact donor')
    e=entries['0.pa']; original=parse_page_data(raw[e.data_offset:e.data_offset+e.length])
    if not inspect_page_safe_status(raw[e.data_offset:e.data_offset+e.length]).safe_ok:
        raise ValueError('Layout donor page header or checksum is invalid')
    blocks={b.objname:b for b in original.blocks}
    # Older IMU donor used an unsupported standalone else. The preceding
    # branch checks token 1; the alternative token for this state is 3.
    imu=blocks['b40']
    event_start=next(i for i,t in enumerate(imu.event_tokens) if t.startswith('codesup-'))
    imu_lines=imu.event_tokens[event_start+1:]
    if 'else' in imu_lines:
        if imu_lines.count('else') != 1:
            raise ValueError('Unexpected IMU event layout')
        imu_lines[imu_lines.index('else')]='if(imutoken==3)'
        imu.set_event('codesup-',imu_lines)
    groups=[set(b.objname for b in original.blocks)-set(['page0','t30','t31','t32','t33','t34','t45','t46','t47','b31','b32','t35','t42','t43','t44','t40','t41','b33','b34','b35','b36','b39']),
            set('t31 t32 t33 t34 t45 t46 t47 b31 b32'.split()),
            set('t35 t42 t43 t44 t40 t41 b33 b34'.split())]
    persistent=set('b40 t0 t1 t2 t3 t31 t32 t33 t34 t35 t40 t41 t42'.split())
    buttons={'b30':1,'b37':2,'b31':0,'b32':2,'b33':0,'b34':1}
    resources={}; pages=[]
    for index,names in enumerate(groups):
        page=copy.deepcopy(original);page.page_name='page'+str(index)
        root=blocks['page0'].clone();root.set_string('objname',page.page_name,encoding='ascii')
        root.set_event('codesload-',['pageview='+str(index)]+(['jetconfirm=0'] if index==0 else []))
        root.set_event('codesloadend-',[])
        root.set_int('bco',0x1084)
        page.blocks=[root]+[b.clone() for b in original.blocks[1:] if b.objname in names]
        for number,block in enumerate(page.blocks):
            block.set_int('id',number,width=1)
            if block.objname in persistent:block.set_int('vscope',1)
            if block.objname in buttons:
                block.set_event('codesup-',['page '+str(buttons[block.objname])])
        if index==0:
            route={b.objname:b for b in page.blocks}
            enabled=[name for name in route if name.startswith('b') and name not in ('b25','b26','b27','b28')]
            root.set_event('codesloadend-',['b38.txt="重启"','vis b25,0','vis b26,0','vis b27,0','vis b28,0',
                'click b28,1','if(runlock==1)','{']+['tsw '+name+',0' for name in enabled if name not in ('b30','b37')]+['}',
                'if(cfgok==1)','{','b0.txt="重新计算"','b29.bco=1024','}',
                'if(runlock==1)','{','b29.txt="运行中"','}'])
            # Paint the final colour only when it changes. Never clear a
            # selected button to grey before restoring its colour.
            def branch(condition,body): return ['if('+condition+')','{',*body,'}']
            def colour(name,value):
                return branch(name+'.bco!='+str(value),[name+'.bco='+str(value)])
            paint=[]
            for zone in (1,2):
                paint+=branch('sys0=='+str(zone),colour('b'+str(zone),1183))
                paint+=branch('sys0!='+str(zone),colour('b'+str(zone),8454))
            for i in range(21):
                name,bit='b'+str(i+3),1<<i
                paint+=['sys2=sys1&'+str(bit)]
                paint+=branch('sys2=='+str(bit),colour(name,51590))
                paint+=branch('sys2!='+str(bit),
                    ['sys2=ackpath&'+str(bit)]+
                    branch('sys2=='+str(bit),colour(name,9227))+
                    branch('sys2!='+str(bit),colour(name,33808)))
            route['b28'].set_event('codesdown-',paint)
            # The edit helper only accesses widgets retained on page0.
        payload=refresh_page_safe_header(serialize_utf8(page))
        verify_utf8_payload(payload,page)
        assert inspect_page_safe_status(payload).safe_ok
        resources[str(index)+'.pa']=payload;pages.append(page)
    program=raw[entries['Program.s'].data_offset:entries['Program.s'].data_offset+entries['Program.s'].length].decode('utf-8')
    program=program.replace('page 0', 'sys0=1\r\npage 0',1)
    resources['Program.s']=program.encode('utf-8')
    # Preserve the official-editor-saved main.HMI verbatim. Editing its resource
    # count without its safety checksum makes the entire project unreadable.
    data=bytearray(container); locations={}
    # Reuse the large page0 allocation. Do not append beyond the vendor CFS's
    # allocated area: later editor saves can overwrite appended resources.
    allocation=template_entries['0.pa']
    required=sum(len(payload) for payload in resources.values())
    if required > allocation.length:
        raise ValueError('Template page0 allocation is too small for all three pages')
    cursor=allocation.data_offset
    for name,payload in resources.items():
        locations[name]=(cursor,len(payload))
        data[cursor:cursor+len(payload)]=payload
        cursor += len(payload)
    # HMI's two resource directories reside in reserved space. Match the
    # toolchain's native multi-page container approach; keep model metadata.
    records=[]
    for e in template_info.entries:
        off,length=locations.get(e.name,(e.data_offset,e.length))
        records.append(bytes.fromhex(e.name_hex)+struct.pack('<III',off,length,e.field3))
    tables=[0,0x80000]
    assert parse_native_cfs_table(container).count==len(template_info.entries)
    for base in tables:
        end=base+4+len(records)*28+4
        assert end< (0x80000 if base==0 else 0x380000)
        # Existing directory headers and records agree in this source.
        struct.pack_into('<I',data,base,len(records))
        data[base+4:base+4+len(records)*28]=b''.join(records)
    for base in tables:
        data=bytearray(refresh_native_cfs_crc(data,offset=base))
    output.write_bytes(data)
    saved=inspect_hmi(output)
    saved_manifest=next(e for e in saved.entries if e.name=='main.HMI')
    assert bytes(data[saved_manifest.data_offset:saved_manifest.data_offset+saved_manifest.length]) == manifest
    assert parse_native_cfs_table(data).trailing_crc==compute_native_cfs_crc(data)
    for index,page in enumerate(pages):
        e=next(e for e in saved.entries if e.name==str(index)+'.pa')
        payload=bytes(data[e.data_offset:e.data_offset+e.length])
        assert serialize_utf8(parse_page_data(payload))==payload
    report={'pages':{p.page_name:[b.objname for b in p.blocks] for p in pages},
            'official_compile_verified':False,'hardware_tested':False,'source':str(SOURCE),
            'output':str(output),'bytes':len(data),'page_checksums_verified':True}
    report['project_pages_registered']=['0.pa','1.pa','2.pa']
    report['official_project_header_preserved']=True
    report['project_template']=str(project_template)
    output.with_suffix('.check.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(report,ensure_ascii=False,indent=2))
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--project-template',type=Path,default=TEMPLATE)
    parser.add_argument('--output',type=Path,default=OUTPUT)
    args=parser.parse_args()
    build(args.project_template,args.output)
