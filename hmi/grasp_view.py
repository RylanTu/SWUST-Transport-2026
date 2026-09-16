"""Reuse the color overlay for experimental mechanical tuning."""
from build_calibration_panel import branch, event_lines

MECH_GLOBALS = 'mseq mack mstate maction mparam mstep mpos mbusy mpending mzero mreset mmode'.split()
LABELS = {31:'上个参数',32:'下个参数',33:'细调',34:'粗调',35:'POS 1',36:'减小',37:'增大',38:'确认零位',
          39:'试动作',40:'一次抓取',41:'保存',42:'取消',43:'回准备',44:'张开',45:'夹紧',46:'恢复默认'}

def add_grasp_view(page,templates,records,widget,root,normal,overlay,controls,entry_button,helpers):
    blocks={b.objname:b for b in page.blocks}
    for key,value in dict(w=54,endx=257).items():entry_button.set_int(key,value,width=2)
    entry_button.set_string('txt','色标',encoding='utf-8')
    next(r for r in records if r['name']=='b30').update(rect=(204,0,54,20),text='色标')
    entry=widget('b52','b',(262,0,54,20),'机械',0x049F)
    normal.append('b52')
    callbacks={i:widget('b'+str(i),'b',(0,0,2,2),'',hidden=True) for i in (53,54,55)}
    root.set_event('codesload-',event_lines(root,'codesload-')+[n+'=0' for n in MECH_GLOBALS]+['mstep=1','mpos=1'])
    root.set_event('codesloadend-',event_lines(root,'codesloadend-')+['vis b'+str(i)+',0' for i in callbacks])
    # Both entries follow the existing route freeze acknowledgement.
    templates['b25'].set_event('codesdown-',event_lines(templates['b25'],'codesdown-')+
        branch('calview==0',branch('runlock==1',['tsw b52,0'])+branch('runlock==0',['tsw b52,1'])))
    # Switching views restores every reused label and background.
    color_labels=[r['name']+'.txt="'+r['text']+'"' for r in records if r['name'] in overlay]
    old=event_lines(entry_button,'codesup-')
    # Hide the new entry when color calibration opens, including after mechanical mode.
    entry_button.set_event('codesup-',branch('runlock==0',branch('calview==0',
        color_labels+['vis b52,0']+['b'+str(i)+'.bco=8454' for i in range(31,39)]+old)))
    helpers[50].set_event('codesdown-',event_lines(helpers[50],'codesdown-')+['vis b52,1','tsw b52,1'])
    entry.set_event('codesup-',branch('runlock==0',branch('calview==0',[
        'calview=2','mpos=1','mstep=1','mpending=0','mbusy=0','mzero=0','mreset=0',
        'cfgok=0','cfgprobe=0','ackpath=0',*['vis '+n+',0' for n in normal],
        *['vis '+n+',1' for n in overlay], 't13.txt="机械参数实验"',
        't14.txt="请手动摆到机械零位再确认"','t15.txt="读取参数中"','t16.txt=""',
        *['b'+str(i)+'.txt="'+label+'"' for i,label in LABELS.items()],
        *['b'+str(i)+'.bco=8454' for i in range(31,39)],'maction=1','click b53,1'])))

    def operation(action):return branch('mpending==0',branch('mbusy==0',['maction='+str(action),'click b53,1']))
    events={31:operation(2),32:operation(3),36:operation(4),37:operation(5),39:operation(6),40:operation(11),
            41:operation(7),43:operation(10),44:operation(12),45:operation(13)}
    events[33]=branch('mpending==0',branch('mbusy==0',['mstep=1','mzero=0','mreset=0','b33.bco=1183','b34.bco=8454']))
    events[34]=branch('mpending==0',branch('mbusy==0',['mstep=10','mzero=0','mreset=0','b33.bco=8454','b34.bco=1183']))
    events[35]=branch('mpending==0',branch('mbusy==0',['mpos=mpos+1']+branch('mpos==4',['mpos=1'])+
        sum((branch('mpos=='+str(i),['b35.txt="POS '+str(i)+'"']) for i in (1,2,3)),[])+['mzero=0','mreset=0']))
    events[38]=branch('mpending==0',branch('mbusy==0',['sys2=mzero']+
        branch('sys2==0',['mzero=1','b38.txt="再次确认"'])+branch('sys2==1',['maction=9','click b53,1'])))
    events[46]=branch('mpending==0',branch('mbusy==0',['sys2=mreset']+
        branch('sys2==0',['mreset=1','b46.txt="再次点击"'])+branch('sys2==1',['maction=14','click b53,1'])))
    # A stop uses a fresh sequence even while waiting for an acknowledgement.
    events[42]=branch('mbusy==1',['maction=15','click b53,1'])+branch('mbusy==0',
        branch('mpending==1',['click b55,1'])+branch('mpending==0',['maction=8','click b53,1']))
    for i,event in events.items():
        b=blocks['b'+str(i)]
        b.set_event('codesup-',branch('calview==1',event_lines(b,'codesup-'))+branch('calview==2',event))
    tx=['mpending=1','mzero=0','mreset=0','b38.txt="确认零位"','b46.txt="恢复默认"',
        'mseq=mseq+1','mseq=mseq&65535',*['tsw '+n+',0' for n in controls],'tsw b42,1',
        'b42.txt="重发"']+branch('maction==6',['mbusy=1','b42.txt="停止"'])
    for action in (10,11,12,13):tx+=branch('maction=='+str(action),['mbusy=1','b42.txt="停止"'])
    tx+=['click b55,1']
    callbacks[53].set_event('codesdown-',tx)
    callbacks[55].set_event('codesdown-',['sys2=167','sys2=sys2^4','sys2=sys2^5','sys2=sys2^mseq',
        'mstate=mseq/256','sys2=sys2^mstate','sys2=sys2^maction','sys2=sys2^mpos','sys2=sys2^mstep','sys2=sys2&255',
        'printh A7 04 05','prints mseq,2','prints maction,2','prints mpos,1','prints mstep,4','prints sys2,1','printh 7A'])
    ack=['mpending=0','mzero=0','mreset=0','b38.txt="确认零位"','b46.txt="恢复默认"',
        *['tsw '+n+',1' for n in controls],'b42.txt="取消"']
    ack+=branch('mbusy==1',[*['tsw '+n+',0' for n in controls],'tsw b42,1','b42.txt="停止"'])
    ack+=branch('mmode==0',[*['tsw b'+str(i)+',0' for i in range(33,47)],
        'tsw b31,1','tsw b32,1','tsw b42,1','t14.txt="正式版只读，参数来自代码"'])
    ack+=branch('mstate==5',['click b50,1','t3.txt="请确认路线"'])
    callbacks[54].set_event('codesdown-',branch('calview==2',branch('mack==mseq',ack)))
    return MECH_GLOBALS
