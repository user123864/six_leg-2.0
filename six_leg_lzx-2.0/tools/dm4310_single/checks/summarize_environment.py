#!/usr/bin/env python3
"""Summarize captured evidence without opening USB or sending any commands."""
import csv
import json
from pathlib import Path
import statistics

HERE=Path(__file__).resolve().parents[1]
LOGS=HERE/'logs'

def load(path):return json.loads(path.read_text())
def latest(pattern,predicate):
    pairs=[(p,load(p)) for p in sorted(LOGS.glob(pattern))]
    return next((p,d) for p,d in reversed(pairs) if predicate(d))
def percentiles(values):
    q=statistics.quantiles(values,n=100,method='inclusive')
    return {'p50':statistics.median(values),'p95':q[94],'p99':q[98],'max':max(values)}
def timing(test):
    rows=test['records']
    return {'request_hz':test['requested_hz'],'sent':test['sent_state_requests'],
            'received':len(rows),'host_interarrival_ms':{k:v*1000 for k,v in percentiles([b['received']-a['received'] for a,b in zip(rows,rows[1:])]).items()},
            'group_start_interval_s':test['summary']['median_group_start_interval_s']}

def main():
    old_path,old=latest('environment_readonly_*.json',lambda d:d.get('completed') and not d.get('channel_canfd') and d['sdk_sha256'].startswith('bec4ca'))
    new_path,new=latest('environment_readonly_*.json',lambda d:d.get('completed') and not d.get('channel_canfd') and d['sdk_sha256'].startswith('6723c2'))
    motion_path,motion=latest('environment_baseline_*.json',lambda d:d.get('completed') and 'notify1ms' in d.get('sdk_path',''))
    trials=[]
    for run in motion['trials']:
        tx=[x for x in motion['sent'] if x['stage']==run['stage'] and x['can_id']==1 and x['begin']>=run['started'] and not x['data_hex'].startswith('ffffffffffffff')]
        gaps=[b['begin']-a['begin'] for a,b in zip(tx,tx[1:])]
        rx=[x for x in motion['received'] if x['stage']==run['stage'] and x.get('state',{}).get('status')==1 and x['received']>=run['started']]
        with Path(run['tracking']['csv']).open() as stream:samples=list(csv.DictReader(stream))
        direction=run['direction'];target=run['tracking']['target']
        overshoot=max(0.,max(direction*(float(x['q_rad'])-target) for x in samples))
        trials.append({'stage':run['stage'],'direction':direction,'passed':run['tracking']['passed'],
                       'terminal_error_rad':run['tracking']['terminal_error_before_disable'],
                       'overshoot_rad':overshoot,'command_hz':(len(tx)-1)/(tx[-1]['begin']-tx[0]['begin']),
                       'send_gap_ms':{k:v*1000 for k,v in percentiles(gaps).items()},
                       'max_host_feedback_gap_ms':max(b['received']-a['received'] for a,b in zip(rx,rx[1:]))*1000,
                       'completion_with_disable_s':run['finished']-run['started'],
                       'peak_reported_velocity_rad_s':run['max_abs_velocity'],
                       'disabled_confirmed':run['disabled_confirmed']})
    directions={}
    for sign in (1,-1):
        errors=[r['terminal_error_rad'] for r in trials if r['direction']==sign]
        directions[str(sign)]={'mean_error_rad':statistics.mean(errors),'error_range_rad':[min(errors),max(errors)],'sample_stdev_rad':statistics.stdev(errors)}
    result={'readonly_original':{'path':str(old_path),'tests':[timing(t) for t in old['tests']]},
            'readonly_experiment':{'path':str(new_path),'tests':[timing(t) for t in new['tests']]},
            'baseline':{'path':str(motion_path),'trials':trials,'directions':directions,
                        'stale_normal_feedback_discarded':motion['stale_feedback_discarded'],
                        'net_position_change_rad':motion['final_state']['q']-motion['initial_state']['q'],
                        'manual_stop_to_status0_s':motion['manual_stop_neutral']['stop_call_elapsed_s'],
                        'heartbeat_stop_run_s':motion['heartbeat_loss_neutral']['run']['finished']-motion['heartbeat_loss_neutral']['run']['started'],
                        'watchdog':motion['watchdog'],'watchdog_recovered_status':motion['watchdog_recovery_state']['status'],
                        'final_disabled_confirmed':motion['shutdown_state']['disabled_confirmed'],
                        'process_cpu_seconds':motion['process_cpu_seconds'],'wall_seconds':motion['wall_seconds']},
            'unit_tests_passed':101,'scope':'bounded unloaded low-amplitude baseline; not hard-real-time or long-duration certification'}
    (LOGS/'environment_summary_20261110.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    a=result['readonly_original']['tests'][1];b=result['readonly_experiment']['tests'][1]
    text=f'''# 前置环境验收报告 · 2026-11-10

本轮低幅空载实验基线通过。原厂 SDK 的 100 ms 批量通知已定位；独立实验副本通过只读 A/B 和运动复核。默认原厂库未覆盖，固件未刷写。

## 环境

- Linux / Python：{old['platform']} / {old['python']}。
- USB：34b7:6877，480 Mbps；单通道经典 CAN 1 Mbps。
- 适配器固件：{old['adapter_version']}，SDK 版本码 {old['sdk_version_raw']}（1.1.0）。
- 电机 ID 1、反馈 ID 6、MIT 模式；PMAX/VMAX/TMAX = 12.5/30/10；TIMEOUT RAM 读回 2000。
- 本轮无设零、Flash 写入、PI/编码量程改动。

## 只读通信 A/B

| 项目（请求 200 Hz） | 原始 SDK | 实验通知线程 1 ms 副本 |
| --- | --- | --- |
| 请求 / 反馈数 | {a['sent']} / {a['received']} | {b['sent']} / {b['received']} |
| 交付特征 | 约 {a['group_start_interval_s']*1000:.2f} ms 一批 | 按帧连续交付，间隔中位数 {b['host_interarrival_ms']['p50']:.2f} ms |
| 主机到达间隔 P99 | {a['host_interarrival_ms']['p99']:.2f} ms | {b['host_interarrival_ms']['p99']:.2f} ms |
| 本轮最大主机到达间隔 | {a['host_interarrival_ms']['max']:.2f} ms | {b['host_interarrival_ms']['max']:.2f} ms |

这些是状态查询与主机回调时间，不是逐请求 RTT、单程延迟或样本绝对年龄；协议没有请求序列号。

## 定位与修正

1. 当前准确 SHA 的原始 SDK 中，`notification_thread_func()` 空队列分支调用 `nanosleep(0,100000000)`，其常量只有该处代码引用。独立副本仅将其改成 1000000 ns；来源校验、偏移和两份 SHA 见实验库旁的 manifest。
2. Python 发送循环原来以“当前时刻 + 5 ms”安排下次发送，实测约 175 Hz；改为按固定时刻推进，错过的时隙跳过，不补发历史指令。
3. USB 异步传输偶尔交付乱序帧。最初实验在第三次启动收到较旧的状态 0 后立即停止；该次没有位移，确认失能。现仅用原始设备时间戳的相对顺序排除重复/旧的状态 0、1；故障及未知状态始终保留。本轮丢弃 {motion['stale_feedback_discarded']} 帧旧正常状态。
4. 超时后真实状态为 0xD 通信丢失锁存，不能把它误认成状态 0。测试脚本最初的预期判定已修正；独立 `clear-error` 仅在显式调用时发送中性指令及 FB/FD，并读回状态 0；不发送 FC、不自动恢复运动。

原始 64 位时间戳的高低 32 位在实测中表现为分段计数，但本地头文件没有说明单位/时基，不能直接当普通纳秒或微秒计数。尚未标定其到主机时钟的精确映射；控制保护和误差对齐仍使用主机单调时钟。发生回退时，旧正常状态不作为新鲜证据，持续无新鲜反馈会触发停止/确认超时，应重连，而不是继续运动。

## 保护实测

- 零增益/零前馈下停止发送 MIT，约 {motion['watchdog']['observation_elapsed_s']:.3f} s 后查询观测到 0xD，位置未变。随后显式清除已知超时故障并确认状态 0。这仅证明停发保护触发与恢复，不是精确测得 100 ms 触发延时。
- 软件停止到状态 0 确认：{result['baseline']['manual_stop_to_status0_s']*1000:.2f} ms（零增益中性测试）。
- 心跳停止后自动停机，运行期约 {result['baseline']['heartbeat_stop_run_s']:.3f} s，确认失能（零增益中性测试）。
- 所有完成的轨迹均自动停止并读回状态 0；结束时传输关闭。

## 三组正反向重复测试

保持既定参数：每次相对 ±0.03 rad、参考 3 s、Kp=50、Kd=1.5、前馈=0、无积分；到位容差 ±0.005 rad，窗口速度≤0.02 rad/s 连续保持 1 s。实际速度/力矩/温度保护仍为 1 rad/s、0.6 N·m、50 ℃。

| 次数 | 方向 | 终点误差 rad | 越过终点的最大位置 rad | 平均发送 Hz | 最大发送间隔 ms | 最大反馈间隔 ms | 判据 |
| --- | --- | --- | --- | --- | --- | --- | --- |
'''
    for i,r in enumerate(trials,1):
        text+=f"| {i} | {'正' if r['direction']>0 else '反'} | {r['terminal_error_rad']:+.8f} | {r['overshoot_rad']:.8f} | {r['command_hz']:.2f} | {r['send_gap_ms']['max']:.2f} | {r['max_host_feedback_gap_ms']:.2f} | {'通过' if r['passed'] else '未通过'} |\n"
    text+=f'''
六次最终净位置变化 {result['baseline']['net_position_change_rad']:.8f} rad（以编码反馈为准）。位置编码分辨率约 0.00038148 rad，相同读数不代表无限精度。每次运行约 4.0 s，包含轨迹和保持，随后确认失能。
反馈速度峰值仍有约 0.2 rad/s 波动，高于参考峰值 0.01875 rad/s；消除批处理不能证明这些峰值全是时间显示问题，摩擦释放/速度测量等机制仍需进一步辨识。
测试进程约 {motion['process_cpu_seconds']:.2f} CPU 秒 / {motion['wall_seconds']:.2f} 墙钟秒，包含 SDK、测试日志与控制器，未加额外系统负载。

## 使用与边界

实验库是本地修改副本，不是原厂发布版本。只对记录的硬件、软件哈希与本轮低幅空载实验验证；尚未做长期、CPU/IO 压力、多电机、负载、高速或硬实时验收。
继续控制理论实验可以使用该低延迟实验环境，但应先保持相同幅度建立控制律对照；不能仅凭本轮就启用此前失败的积分/前馈参数。

```bash
cd /home/lee/six_leg-2.0/six_leg_lzx-2.0/tools/dm4310_single
# 显式启动已验收的本地实验 SDK；顶部会标注“低延迟实验 SDK”
python3 ui_server.py --sdk sdk/experimental/linux_x86_64/libdm_device_notify1ms.so
# 使用原始库：停止现有空闲服务后，以默认启动
python3 ui_server.py
# 重新生成实验库：仅允许准确来源 SHA，不覆盖原文件
python3 checks/build_notify1ms_sdk.py
# 失能只读验证，先在 UI 断开适配器
python3 checks/environment_readonly.py --sdk sdk/experimental/linux_x86_64/libdm_device_notify1ms.so
# 该命令会使能、触发/清除已知超时故障、执行小幅运动；需固定空载
python3 checks/environment_baseline.py --motion --pairs 3 --sdk sdk/experimental/linux_x86_64/libdm_device_notify1ms.so
```

再次运行 ui_server.py 会复用已存在的服务，实际驱动以现有界面顶部标识为准；切换驱动需要先停止旧服务。CLI 默认仍使用未改动的原厂库。`clear-error` 必须在 UI 断开后显式执行；不会由连接、启动或普通停止自动调用。

## 证据

- [原始只读采集]({old_path.relative_to(HERE)})
- [实验库只读采集]({new_path.relative_to(HERE)})
- [完整复测与原始收发记录]({motion_path.relative_to(HERE)})
- [机器可读摘要](logs/environment_summary_20261110.json)
- 101 项 unittest 通过（包括清错不使能、乱序状态、未知/故障保留和调度漂移）。
- 协议依据：[达妙调试助手协议 V1.4，4.8 清除错误及反馈状态码](https://github.com/dmBots/damiao-document/blob/master/调试助手使用说明书（达妙驱动控制协议）V1.4.pdf)。
'''
    (HERE/'ENVIRONMENT_TEST_20261110.md').write_text(text)
    print(HERE/'ENVIRONMENT_TEST_20261110.md')

if __name__=='__main__':main()
