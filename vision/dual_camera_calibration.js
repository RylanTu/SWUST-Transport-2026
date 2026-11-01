const $ = id => document.getElementById(id);
// selected 始终使用 1920×1080 原图像素；画布缩放只影响显示，不能改变标定坐标。
// paintedId 标识已经绘制的冻结帧，防止轮询时把点击点套到另一张图上。
let camera = 'station', state = null, selected = null, frozen = false, paintedId = null,
    zoom = false, previewBusy = false, lastBusy = false;
const context = $('view').getContext('2d');
context.fillStyle = '#263b48';
context.fillRect(0, 0, 1920, 1080);
context.fillStyle = '#d3e4ec';
context.font = '42px sans-serif';
context.fillText('等待Jetson相机；离线时可查看标定流程', 180, 520);
function showError(e)
{
    $('status').textContent = String(e.message || e);
    $('status').classList.add('error');
}
function payload()
{
    return {
        camera,
        target_height : Number($('targetHeight').value),
        height : Number($('height').value),
        region : $('region').value,
        color : $('color').value,
        anchor : selected ? [ selected.u, selected.v ] : null
    };
}
async function action(name, extra = {})
{
    // 每次点击只提交一次。网络错误后由用户确认状态，不能自动重发运动动作。
    try
    {
        const r = await fetch('/api/action', {
            method : 'POST',
            headers : {
                'Content-Type' : 'application/json',
                'X-Calibration-Token' : window.CALIBRATION_TOKEN
            },
            body : JSON.stringify({action : name, ...payload(), ...extra})
        });
        const j = await r.json();
        if (!r.ok)
            throw new Error(j.error || r.statusText);
        $('status').textContent = '已提交，等待完成…';
        $('status').classList.remove('error');
        await poll();
    }
    catch (e)
    {
        showError(e);
    }
}
function picture(url)
{
    return new Promise((resolve, reject) => {
        const im = new Image();
        im.onload = () => {
            context.drawImage(im, 0, 0, 1920, 1080);
            if (selected)
            {
                context.strokeStyle = '#ff4646';
                context.lineWidth = 3;
                context.beginPath();
                context.moveTo(selected.u - 16, selected.v);
                context.lineTo(selected.u + 16, selected.v);
                context.moveTo(selected.u, selected.v - 16);
                context.lineTo(selected.u, selected.v + 16);
                context.stroke();
            }
            resolve();
        };
        im.onerror = reject;
        im.src = url;
    });
}
async function preview()
{
    if (frozen || previewBusy || state?.busy)
        return;
    previewBusy = true;
    try
    {
        await picture('/preview.jpg?camera=' + camera + '&t=' + Date.now());
    }
    catch (e)
    {
    }
    finally
    {
        previewBusy = false;
    }
}
function role(newRole)
{
    camera = newRole;
    selected = null;
    frozen = false;
    paintedId = null;
    $('camStation').classList.toggle('active', camera === 'station');
    $('camGripper').classList.toggle('active', camera === 'gripper');
    $('height').value = camera === 'station' ? 0 : (state?.pose?.lift_mm ?? 0);
    render();
    preview();
}
function render()
{
    if (!state)
        return;
    const p = state.calibration.profiles[camera];
    document.querySelectorAll('[data-motion]').forEach(b => {
        const m = b.dataset.motion;
        b.hidden = camera === 'station'
                       ? [ 'push', 'arm_yaw', 'lift', 'open', 'close', 'prepare' ].includes(m)
                       : [ 'forward', 'lateral', 'chassis_yaw' ].includes(m);
    });
    for (const [id, key] of [[ 'square', 'square_mm' ], [ 'spacing', 'spacing_mm' ]])
        if (document.activeElement !== $(id))
            $(id).value = p[key];
    $('space').textContent =
        frozen ? (state.frozen[camera]?.space === 'undistorted_native' ? '冻结 · 去畸变原像素'
                                                                       : '冻结 · 原始像素')
               : '实时原始预览';
    $('lens').textContent = '样本 ' + p.sample_count + ' 张' +
                            (p.lens ? '；RMS ' + p.lens.rms.toFixed(3) + ' px' +
                                          (p.lens.rms <= .5 ? '（建议指标通过）' : '（建议补拍）')
                                    : '；尚未拟合');
    const pointId = $('point').value;
    $('point').innerHTML = '';
    for (const q of p.paper_points)
    {
        const op =
            new Option(q.id + ' (' + q.x + ',' + q.y + ')' + (p.points[q.id] ? ' ✓' : ''), q.id);
        $('point').add(op);
    }
    if ([...$('point').options ].some(x => x.value === pointId))
        $('point').value = pointId;
    $('points').textContent =
        '已录 ' + Object.keys(p.points).length + '/15：' + Object.keys(p.points).join('、');
    $('plane').textContent =
        p.plane
            ? ('T点最大误差 ' + p.plane.train_max_mm.toFixed(2) + ' mm；V点 ' +
               p.plane.validation.length + '/6；' +
               (p.plane.validated ? '独立验收通过' : '独立验收未通过') + '\n' +
               p.plane.validation.map(x => x.id + ': ' + x.error_mm.toFixed(2) + 'mm').join(' / '))
            : '未拟合，V点不参与拟合';
    $('referenceHelp').textContent =
        camera === 'station'
            ? '把车摆在正确停车姿态，记录实际三圆；只标定两平移轴，车头由陀螺仪维持路线目标航向，圆环倾角不控制转向。'
            : '先确认夹爪中心，再只升降退回固定观察高度。圆环须垫到物块识别面等高并固定，选黑色、点击圆环中心；真实物块选对应颜色。升降高度、目标高度或安装位置变化后重新标定。';
    $('referenceState').textContent =
        p.reference
            ? JSON.stringify(p.reference.feature) + '\n观察升降 ' + p.reference.height_mm + ' mm'
            : '未记录';
    const axes = camera === 'station'
                     ? [ [ 'forward', '底盘轴1 / mm' ], [ 'lateral', '底盘轴2 / mm' ] ]
                     : [ [ 'push', '夹爪前推 / mm' ], [ 'yaw', '机械臂旋转 / °' ] ];
    const axis = $('axis').value;
    $('axis').innerHTML = '';
    axes.forEach(([ v, t ]) => $('axis').add(new Option(t, v)));
    if (axes.some(x => x[0] === axis))
        $('axis').value = axis;
    const g = p.gains[$('region').value] || {};
    $('gainState').textContent = '动作前基准：' + (p.base ? '已采集' : '未采集') +
                                 '；本区域已测：' + Object.keys(g).join('、');
    $('trials').textContent =
        '实测 ' + p.validations.length + ' 次；成功 ' +
        p.validations.filter(x => x.success).length + ' 次；最差残差 ' +
        (p.validations.length ? Math.max(...p.validations.map(x => x.error_mm)).toFixed(2) : '—') +
        ' mm';
    $('pose').textContent =
        state.pose ? JSON.stringify(state.pose, null, 1) : '尚未查询；需要DUAL CAM V1标定固件';
    $('firmware').textContent = state.pose?.version || '尚未确认固件';
    document.querySelectorAll('[data-motion]')
        .forEach(b => b.disabled = state.busy || state.pose?.version !== 'DUAL CAM V1');
    $('status').textContent =
        state.busy ? state.progress
                   : (state.error || (state.agent_online === false
                                          ? 'Jetson未连接或端点未启动；当前为本地界面'
                                          : '就绪；标定数据保存在电脑，未触发的动作不会执行'));
    $('status').classList.toggle('error', !!state.error && !state.busy);
    $('result').textContent =
        state.result ? JSON.stringify(state.result, null, 2) : (state.error || '');
}
async function poll()
{
    try
    {
        const r = await fetch('/api/state');
        state = await r.json();
        render();
        const f = state.frozen[camera];
        if (!state.busy && f && f.id !== paintedId)
        {
            frozen = true;
            selected = null;
            paintedId = f.id;
            await picture('/frozen.png?camera=' + camera + '&id=' + f.id);
            render();
        }
        if (!state.busy && !f && paintedId)
        {
            paintedId = null;
            frozen = false;
        }
        lastBusy = state.busy;
    }
    catch (e)
    {
        showError(e);
    }
}
$('view').onclick = e => {
    if (!frozen)
    {
        showError('先冻结原图，再点击');
        return;
    }
    const r = $('view').getBoundingClientRect();
    selected = {
        u : (e.clientX - r.left) * 1920 / r.width,
        v : (e.clientY - r.top) * 1080 / r.height
    };
    $('click').textContent = 'U ' + selected.u.toFixed(2) + ' / V ' + selected.v.toFixed(2);
    picture('/frozen.png?camera=' + camera + '&id=' + paintedId);
};
$('camStation').onclick = () => role('station');
$('camGripper').onclick = () => role('gripper');
$('live').onclick = () => {
    frozen = false;
    selected = null;
    preview();
    render();
};
$('freeze').onclick = () => action('freeze');
$('zoom').onclick = () => {
    zoom = !zoom;
    $('view').style.width = zoom ? '1920px' : '100%';
};
$('paper').onclick = () =>
    action('paper', {square : Number($('square').value), spacing : Number($('spacing').value)});
$('chess').onclick = () => action('chess');
$('fitLens').onclick = () => action('lens_fit');
$('resetLens').onclick = () => action('reset', {kind : 'lens'});
$('resetPlane').onclick = () => action('reset', {kind : 'plane'});
$('savePoint').onclick = () => {
    if (!frozen || !selected)
    {
        showError('先冻结并点击黑点中心');
        return;
    }
    action('point', {
        point : $('point').value,
        u : selected.u,
        v : selected.v,
        frame_id : paintedId,
        plane_height : Number($('planeHeight').value)
    });
};
$('fitPlane').onclick = () => action('plane_fit');
$('reference').onclick = () => action('reference');
$('base').onclick = () => action('base');
$('gain').onclick = () =>
    action('gain', {axis : $('axis').value, actual : Number($('actual').value)});
$('query').onclick = () => action('motion', {motion : 'query', value : 0, confirmed : false});
$('recover').onclick = () => action('motion', {motion : 'recover', value : 0, confirmed : true});
document.querySelectorAll('[data-motion]').forEach(b => b.onclick = () => {
    const m = b.dataset.motion;
    if (m === 'prepare' && !$('baselineConfirm').checked)
    {
        showError('建立准备位前，先核对机械基准和空间并勾选');
        return;
    }
    let v = Number(b.dataset.value || 0);
    if (m === 'push')
        v = Number($('pushStep').value) * Number(b.dataset.sign);
    if (m === 'arm_yaw')
        v = Number($('yawStep').value) * Number(b.dataset.sign);
    if (m === 'lift')
        v = Number($('liftValue').value);
    action('motion', {motion : m, value : v, confirmed : true});
});
$('trial').onclick = () => action('trial', {
    point_id : Number($('trialPoint').value),
    repeat : Number($('trialRepeat').value),
    kind : $('trialKind').value,
    error_mm : Number($('trialError').value),
    success : $('trialSuccess').checked,
    note : $('trialNote').value
});
$('export').onclick = () => action('export');
$('region').onchange = render;
poll();
setInterval(poll, 700);
setInterval(preview, 1200);

$('suggest').onclick = () => action('suggest');

function calibrationMode(setup)
{
    $('setupPanel').hidden = !setup;
    $('dailyPanel').hidden = setup;
    $('setupMode').classList.toggle('primary', setup);
    $('dailyMode').classList.toggle('primary', !setup);
}
$('setupMode').onclick = () => calibrationMode(true);
$('dailyMode').onclick = () => calibrationMode(false);
