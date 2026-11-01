const $ = id => document.getElementById(id);
let liveState = null, loaded = false, working = false;
const labels = {
    rough_flat : '粗加工平放',
    rough_pickup : '粗加工取料',
    temp_flat : '暂存平放',
    temp_stack : '暂存码垛',
    tray : '车上转盘'
};
function toast(text)
{
    $('toast').textContent = text;
    $('toast').style.display = 'block';
    clearTimeout(toast.timer);
    toast.timer = setTimeout(() => $('toast').style.display = 'none', 4800)
}
async function post(path, data)
{
    const r = await fetch(path, {
        method : 'POST',
        headers : {'Content-Type' : 'application/json', 'X-Calibration-Token' : TOKEN},
        body : JSON.stringify(data)
    });
    const body = await r.json();
    if (!r.ok)
        throw Error(body.error || '请求失败');
    return body
}
function val(id, label, min, max, integer = false)
{
    const field = $(id), n = Number(field.value);
    if (!field.value.trim() || !Number.isFinite(n) || n < min || n > max ||
        (integer && !Number.isInteger(n)))
        throw Error(`${label}须为${min}～${max}${integer ? '的整数' : ''}`);
    return n
}
function selectedPose(config)
{
    const group = $('group').value, slot = Number($('slot').value);
    return group === 'tray' ? config.tray : config[group]?.[slot - 1]
}
function loadSelected()
{
    if (!liveState?.placement)
        return;
    const pose = selectedPose(liveState.placement);
    if (!pose)
        return;
    $('push').value = Number(pose.push_mm).toFixed(1);
    $('lift').value = pose.lift_mm ?? pose.pickup_lift_mm;
    $('yaw').value = Number(pose.yaw_actual_deg).toFixed(1);
    $('confirmed').checked = Boolean(pose.confirmed);
    $('trayFields').style.display = $('group').value === 'tray' ? 'grid' : 'none';
    $('slot').disabled = $('group').value === 'tray';
    if ($('group').value === 'tray')
        $('dropLift').value = liveState.placement.tray.dropoff_lift_mm;
    $('liftTarget').value = $('lift').value
}
function render()
{
    if (!liveState)
        return;
    const s = liveState;
    $('badge').textContent = s.busy ? '动作进行中' : s.uncertain ? '姿态不确定' : '网页已连接';
    $('job').textContent = s.busy ? '执行 ' + s.job : '空闲';
    $('version').textContent = s.version || '未查询固件';
    $('pPush').textContent = s.push_mm == null ? '?' : Number(s.push_mm).toFixed(1);
    $('pLift').textContent = s.lift_mm ?? '?';
    $('pYaw').textContent = s.yaw_deg == null ? '?' : Number(s.yaw_deg).toFixed(1);
    $('pClaw').textContent = s.claw || '?';
    $('source').textContent = s.pose_source || '未确认';
    $('error').textContent = s.error || '';
    const rows = s.events || [];
    $('events').textContent = rows.slice().reverse().map(e => `${e.time} ${e.text}`).join('\n');
    if (s.placement)
    {
        $('saved').textContent =
            [ 'tray', ...Object.keys(labels).filter(k => k !== 'tray') ]
                .map(group => {
                    const poses = group === 'tray' ? [ s.placement.tray ] : s.placement[group];
                    return `${labels[group]}：` +
                           poses
                               .map((p, i) => `${group === 'tray' ? '' : i + 1 + '号'}${
                                        p.push_mm.toFixed(1)}/${p.lift_mm ?? p.pickup_lift_mm}/${
                                        p.yaw_actual_deg.toFixed(
                                            1)}°${p.confirmed ? ' ✓' : ' 未确认'}`)
                               .join('；')
                })
                .join('\n')
    }
}
async function refresh()
{
    const r = await fetch('/api/state', {cache : 'no-store'});
    liveState = await r.json();
    render();
    disable(working);
    if (!loaded && liveState.placement)
    {
        loaded = true;
        loadSelected()
    }
}
async function runAction(action, value)
{
    await post('/api/action', {action, ...(value === undefined ? {} : {value})});
    await refresh();
    const until = Date.now() + 120000;
    while (Date.now() < until)
    {
        if (!liveState.busy)
        {
            if (liveState.error)
                throw Error(liveState.error);
            if ([
                    'push_to', 'lift_to', 'yaw_to', 'placement_push_to', 'placement_lift_to',
                    'placement_yaw_to', 'open', 'close'
                ].includes(action))
                $('confirmed').checked = false;
            return
        }
        await new Promise(resolve => setTimeout(resolve, 250));
        await refresh()
    }
    throw Error('等待主控动作超时；请先查询姿态，不要重复发送')
}
async function task(fn)
{
    if (working)
        return;
    working = true;
    disable(true);
    try
    {
        await fn();
        await refresh()
    }
    catch (e)
    {
        toast(e.message);
        await refresh().catch(() => {})
    }
    finally
    {
        working = false;
        disable(false)
    }
}
function disable(busy)
{
    document.querySelectorAll('button,input,select')
        .forEach(b => {b.disabled = b.id === 'cancel'
                                        ? !(busy || liveState?.busy)
                                        : busy || liveState?.busy ||
                                              liveState?.uncertain && b.id !== 'query'})
}
async function alignToSaved()
{
    await runAction('query');
    if (!liveState.pose_ready || liveState.pose_source !== '主控回报')
        throw Error('主控实际姿态未知，不能规划安全对位');
    const target = selectedPose(liveState.placement);
    if (!target)
        throw Error('该工位没有已保存姿态');
    const push = val('push', '目标推出', 1, 190),
          lift = $('group').value === 'tray' ? val('dropLift', '转盘放置升降', 0, 135, true)
                                             : val('lift', '目标升降', 0, 135, true),
          yaw = val('yaw', '目标机械臂角度', 0, 360);
    // Carry the block without opening the gripper: raise, fold the slide,
    // rotate while folded, extend, then lower into the calibrated placement.
    await runAction('placement_lift_to', 0);
    const folded = Math.max(1, Math.min(Number(liveState.push_mm), 10));
    if (Math.abs(Number(liveState.push_mm) - folded) > .05)
        await runAction('placement_push_to', folded);
    await runAction('placement_yaw_to', yaw);
    await runAction('placement_push_to', push);
    await runAction('placement_lift_to', lift);
    $('hint').textContent =
        `已对位到${labels[$('group').value]} ${$('slot').value}号：推出${push.toFixed(1)} mm、升降${
            lift} mm、实际角${yaw.toFixed(1)}°。夹爪保持原状态，可继续小步微调后试放。`;
}
async function savePose()
{
    await runAction('query');
    const body = {
        operation : 'save_pose',
        group : $('group').value,
        slot : Number($('slot').value),
        confirmed : $('confirmed').checked
    };
    if (body.group === 'tray')
        body.dropoff_lift_mm = val('dropLift', '转盘放置升降', 0, 135, true);
    liveState.placement = await post('/api/placement', body);
    render();
    loadSelected();
    $('hint').textContent =
        '已将刚查询的主控实际姿态保存到所选工位。下载 placement_config.h 后替换固件头文件并用 Keil 编译。'
}
$('group').onchange = loadSelected;
$('slot').onchange = loadSelected;
$('query').onclick = () => task(() => runAction('query'));
$('stationAlign').onclick = () => task(async () => {
    const group = $('group').value;
    if (group === 'tray')
        throw Error('车上转盘不使用三圆对正；请选择粗加工或暂存工位');
    await runAction('query');
    await runAction('station_align', 0); // Read-only capability check before moving.
    if (!liveState.pose_ready)
        throw Error('请先点击建立机械臂准备位');
    await runAction('placement_lift_to', 0);
    if (Number(liveState.push_mm) > 10)
        await runAction('placement_push_to', 10);
    await runAction('placement_yaw_to', 182);
    await post('/api/vision-mode', {mode : 'ring'});
    await post('/api/camera', {start : true});
    $('ringView').src = '/stream?t=' + Date.now();
    $('hint').textContent =
        '正在对正三个地面圆：校正车身连线角度 → 粗定位 → 细定位。沿用正式对正速度。';
    await runAction('station_align', group.startsWith('rough') ? 1 : 2);
    $('hint').textContent =
        '三圆已对正，底盘保持当前位置。现在可点击“转盘取料后自动对位”，微调并保存放置值。';
});
$('align').onclick = () => task(alignToSaved);
$('pickAlign').onclick = () => task(async () => {
    await runAction('query');
    if (!liveState.pose_ready || liveState.pose_source !== '主控回报')
        throw Error('先查询并确认机械臂实际姿态');
    const tray = liveState.placement.tray;
    if (!tray.confirmed)
        throw Error('先实测并确认车上转盘取料位');
    const source = val('traySlot', '转盘取料槽位', 1, 3, true);
    await runAction('placement_lift_to', 0);
    const folded = Math.max(1, Math.min(Number(liveState.push_mm), 10));
    if (Math.abs(Number(liveState.push_mm) - folded) > .05)
        await runAction('placement_push_to', folded);
    await runAction('placement_yaw_to', Number(tray.yaw_actual_deg));
    await runAction('tray_index', source);
    await runAction('placement_push_to', Number(tray.push_mm));
    await runAction('placement_lift_to', Number(tray.pickup_lift_mm));
    await runAction('close');
    $('hint').textContent = `已从转盘${source}号位夹取。现在自动对位到所选${
        labels[$('group').value]} ${$('slot').value}号；机械臂会保持闭爪。`;
    await alignToSaved();
});
$('place').onclick = () => task(async () => {
    if (!confirm('确认物块已在放置位，执行开爪并收臂？'))
        return;
    await runAction('open');
    await runAction('placement_lift_to', 0);
    const retract = Math.max(1, Math.min(Number(liveState.push_mm), 10));
    if (Math.abs(Number(liveState.push_mm) - retract) > .05)
        await runAction('placement_push_to', retract);
    $('hint').textContent = '试放完成，夹爪已打开，升降回0并收回到安全推出位。'
})
$('save').onclick = () => task(savePose);
$('pushMinus').onclick = () => task(async () => {
    if (liveState?.push_mm == null)
        await runAction('query');
    const step = val('pushStep', '推出单步', .1, 5);
    await runAction('push_to', Math.max(1, Number(liveState.push_mm) - step))
});
$('pushPlus').onclick = () => task(async () => {
    if (liveState?.push_mm == null)
        await runAction('query');
    const step = val('pushStep', '推出单步', .1, 5);
    await runAction('push_to', Math.min(190, Number(liveState.push_mm) + step))
});
async function jogYaw(direction)
{
    if (liveState?.yaw_deg == null)
        await runAction('query');
    const step = val('yawStep', '旋转单步', .1, 5);
    await runAction(
        'yaw_to',
        Math.max(
            0, Math.min(360, Math.round((Number(liveState.yaw_deg) + direction * step) * 10) / 10)))
}
$('yawMinus').onclick = () => task(() => jogYaw(-1));
$('yawPlus').onclick = () => task(() => jogYaw(1));
$('liftTo').onclick = () =>
    task(() => runAction('lift_to', val('liftTarget', '升降目标', 0, 135, true)));
$('open').onclick = () => task(() => runAction('open'));
$('close').onclick = () => task(() => runAction('close'));
refresh().catch(e => toast(e.message));
setInterval(() => {
    if (!working)
        refresh().catch(() => {})
}, 1000);

$('prepare').onclick = () => task(() => runAction('prepare'));

$('cancel').onclick = async () => {
    try
    {
        await post('/api/cancel', {});
        toast('已取消后续动作；当前已发出的动作会完成，请查询实际姿态。')
    }
    catch (e)
    {
        toast(e.message)
    }
};
// 放置标定旧界面：显示与交互逻辑保留兼容，不与双相机标定界面混用参数。
