"""Capture a localhost run or independently re-check its MCAP and pump summary."""
import json
from pathlib import Path
import re
import sys
import time


def capture(folder):
    import rclpy
    from controller_manager_msgs.srv import SetHardwareComponentState, SwitchController
    from host_closed_loop import Checks
    from std_srvs.srv import Trigger

    rclpy.init()
    node = rclpy.create_node('timing_baseline')
    try:
        check = Checks(node)
        host = check.host('arm_controller')
        check.track(host, [f'joint{i}' for i in range(1, 7)], [.14]*6, .003)
        time.sleep(4.5)
        dump = node.create_client(Trigger, '/arm_controller/dump_flight_recorder')
        reply = host.call(dump, Trigger.Request())
        if not reply.success:
            raise RuntimeError(reply.message)
        check.wait(lambda: any(folder.glob('*_manual_*.mcap')), 'MCAP complete')
        switch = node.create_client(SwitchController, '/controller_manager/switch_controller')
        req = SwitchController.Request(deactivate_controllers=['arm_controller'], strictness=2)
        if not host.call(switch, req).ok:
            raise RuntimeError('deactivation failed')
        stop = node.create_client(SetHardwareComponentState, '/controller_manager/set_hardware_component_state')
        req = SetHardwareComponentState.Request(name='loopback')
        req.target_state.label = 'inactive'
        if not host.call(stop, req).ok:
            raise RuntimeError('missing hardware deactivation')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def report(folder):
    from mcap.reader import make_reader

    path, = folder.glob('*_manual_*.mcap')
    with path.open('rb') as stream:
        frames = [json.loads(msg.data) for _, _, msg in
                  make_reader(stream, validate_crcs=True).iter_messages(log_time_order=False)]
    metrics = {k: [] for k in ('L1', 'L2', 'L_ret', 'L_ctrl')}
    last = None
    for i, frame in enumerate(frames):
        if i and frame['seq'] != frames[i-1]['seq'] + 1:
            raise ValueError('non-contiguous capture')
        chain = tuple(frame[k] for k in ('t1_obs_ns', 't2_step_start_ns', 't3_step_end_ns',
                                         't3_cm_ns', 'used_snapshot_id', 'ref_seq'))
        a, b, c, d, sid, _ = chain
        if not (0 < a <= b <= c <= d and sid > 0) or frame['protection_latched']:
            raise ValueError((i, chain))
        if chain == last:
            continue  # held output, no new write
        if last and (d <= last[3] or sid < last[4] or a < last[0]):
            raise ValueError((last, chain))
        last = chain
        for key, ns in zip(metrics, (b-a, c-b, d-c, d-a)):
            metrics[key].append(ns / 1000)
    n = len(metrics['L1'])
    duration = (frames[-1]['t_ns'] - frames[0]['t_ns']) / 1e9
    if n < 1500 or duration < 3:
        raise ValueError((n, duration))
    log = (folder/'controller.log').read_text()
    line, = [line for line in log.splitlines() if 'bus_timing bus=' in line]
    bus = dict(re.findall(r'(\w+)=([0-9.]+)', line))
    if int(bus['period_target_ns']) != 2000000 or int(bus['cmd_wait_count']) < 1500:
        raise ValueError(line)
    print(f'\n## {folder.name}\n\n{duration:.3f} s，{len(frames)} 帧，采纳 {n}，'
          f'沿用 {len(frames)-n}，时间倒挂 0。\n')
    print('| µs | Mean | P99 | Max |\n|---|---:|---:|---:|')
    for key, values in metrics.items():
        print(f'| {key} | {sum(values)/n:.3f} | {sorted(values)[n-1-n//100]:.3f} | {max(values):.3f} |')
    print('| L3 | {cmd_wait_mean_us} | {cmd_wait_p99_us} | {cmd_wait_max_us} |'.format(**bus))
    print('\nJ_bus={jitter_max_us} µs，period_p99={period_p99_us} µs，tx_cycles={tx_cycles}，'
          'cmd_wait_count={cmd_wait_count}，repeated_cmd_cycles={repeated_cmd_cycles}，'
          'skipped_cycles={skipped_cycles}。'.format(**bus))


if __name__ == '__main__':
    action, root = sys.argv[1:]
    if action == 'capture':
        capture(Path(root))
    elif action == 'report':
        print('# 500 Hz CM / step / UDP 本机环回\n')
        print('控制侧按新采纳输出取最近秩 P99。总线统计覆盖启动至停用，P99 为对数桶上界与最大值的较小者。')
        for mode in ('async_worker', 'inline_rt'):
            report(Path(root)/mode)
    else:
        raise SystemExit('expected capture or report')
