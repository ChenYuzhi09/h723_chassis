import csv,json,math,statistics,gzip,hashlib
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
out=Path('build/board_static_5min_20261030')
summary=json.loads((out/'summary.json').read_text())
rows=list(csv.DictReader((out/'live.csv').open(newline='',encoding='utf-8')))
assert len(rows)==1501 and summary['samples']==len(rows)
t=[float(r['elapsed_s']) for r in rows]
assert t[-1]>=300 and all(b>a for a,b in zip(t,t[1:]))
summary['sample_interval_observed_s']={'min':min(b-a for a,b in zip(t,t[1:])),'max':max(b-a for a,b in zip(t,t[1:]))}
summary['gyro_rad_s']={axis:{'mean':statistics.mean(float(r['gyro_'+axis+'_rad_s']) for r in rows),'std':statistics.pstdev(float(r['gyro_'+axis+'_rad_s']) for r in rows)} for axis in ('x','y','z')}
summary['vqf_bias_rad_s']={axis:{'start':float(rows[0]['vqf_bias_'+axis+'_rad_s']),'end':float(rows[-1]['vqf_bias_'+axis+'_rad_s'])} for axis in ('x','y','z')}
assert all(math.isfinite(float(r[k])) for r in rows for k in ('yaw_total_deg','pitch_deg','roll_deg','temperature_c'))
fig,axs=plt.subplots(4,1,figsize=(10,9),sharex=True,layout='constrained')
colors=['#2563eb','#d97706','#0d9488','#9333ea']
for ax,key,label,color in zip(axs,('yaw_total_deg','pitch_deg','roll_deg','temperature_c'),('Yaw change (deg)','Pitch change (deg)','Roll change (deg)','Temperature (C)'),colors):
 vals=[float(r[key]) for r in rows]
 plotted=vals if key=='temperature_c' else [v-vals[0] for v in vals]
 ax.plot([x/60 for x in t],plotted,color=color,lw=1,label='5 Hz observations')
 ax.set_ylabel(label);ax.grid(True,alpha=.22)
 if key!='temperature_c':
  subset=[(x,y) for x,y in zip(t,plotted) if x>=60];xs,ys=zip(*subset)
  slope=summary['after_first_60s'][key]['linear_slope_per_min']/60
  xm,ym=statistics.mean(xs),statistics.mean(ys)
  ax.plot([x/60 for x in xs],[ym+slope*(x-xm) for x in xs],color='#475569',ls='--',lw=1.2,label='Linear fit after first 60 s')
axs[0].legend(loc='best',fontsize=8)
axs[-1].set_xlabel('Time since capture start (min)')
fig.suptitle('Single-board stationary observation: 5 minutes\nFirmware ELF SHA256 '+summary['elf_sha256'][:16]+' | asynchronous read-only SWD',fontsize=12)
fig.savefig(out/'static_observation.png',dpi=160)
plt.close(fig)
(out/'analysis_summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
with (out/'live.csv').open('rb') as src,(out/'live.csv.gz').open('wb') as target:
 with gzip.GzipFile(filename='live.csv',fileobj=target,mode='wb',mtime=0) as dst:dst.write(src.read())
assert gzip.decompress((out/'live.csv.gz').read_bytes())==(out/'live.csv').read_bytes()
print(json.dumps({'samples':summary['samples'],'duration_s':summary['duration_s'],'all_pose_valid':summary['all_pose_valid'],'any_fault':summary['any_fault'],'rest_detected_fraction':summary['rest_detected_fraction'],'sample_interval_observed_s':summary['sample_interval_observed_s'],'angles':{k:summary[k] for k in ('yaw_total_deg','pitch_deg','roll_deg','temperature_c')}},indent=2))
report=f'''# 单板五分钟静止观测（2026-10-30）

在用户同意记录后，要求固定主板、保持供电与无线 DAP 连接且不触碰线缆。采集开始时间：`{summary['capture_started_local']}`。没有外部角度基准，也没有独立机械位移测量；本记录用于短时定板姿态变化观察，不作为绝对角度精度或长期漂移验收。

## 镜像与方法

板内应用加载段 151500 字节与 `build/keil/mc02_h723_framework.axf` 逐字节相符。ELF SHA256：`{summary['elf_sha256']}`。本轮未重新构建固件，当前 Git 提交不能直接代表该镜像的构建来源。

通过 CMSIS-DAP HID / SWD 500 kHz、quirk、小块只读访问，连续采集 {summary['duration_s']:.3f} s，共 {summary['samples']} 组，目标采样间隔 0.2 s。实测相邻读取间隔 {summary['sample_interval_observed_s']['min']:.4f}～{summary['sample_interval_observed_s']['max']:.4f} s。所有字段为分块异步读取，非原子快照；不能由 5 Hz 观测推断全部任务循环的状态。

未暂停、复位、烧录、写入标定参数或发起标定。退出前 CPU 为 `{summary['target_state']}`，随后关闭调试服务器。采集与分析脚本保存于证据目录，地址只适用于本次匹配的 ELF。

## 结果

- 姿态与 VQF ready 全程观测有效：`{summary['all_pose_valid']}`；观察到传感器或 VQF 故障：`{summary['any_fault']}`。
- 保存值全程已加载：`{summary['all_calibration_loaded']}`；三轴基础零偏观测不变：`{summary['all_offsets_unchanged']}`；标定状态：`{summary['calibration_states']}`（1=等待请求）。
- 温度范围 {summary['temperature_c']['min']:.3f}～{summary['temperature_c']['max']:.3f}℃。
- VQF 静止判定占样本 {summary['rest_detected_fraction']*100:.2f}%；算法静止标志不作为板子物理静止的独立证据。
- `data_valid=false` 共 {summary['data_valid_false_samples']} 组。驱动在采样开始时清除、完成时恢复该标志，异步读取可能命中中间态；这里单独记录，不据此将姿态或设备状态正常的样本判成 SPI 故障。

| 角度 | 起止变化 ° | 观测峰峰 ° | 全程线性趋势 °/min | 去掉首分钟后的趋势 °/min |
| --- | ---: | ---: | ---: | ---: |
'''
for key,label in [('yaw_total_deg','yaw（累计）'),('pitch_deg','pitch'),('roll_deg','roll')]:
 st=summary[key];late=summary['after_first_60s'][key]
 report+=f"| {label} | {st['change']:+.6f} | {st['peak_to_peak']:.6f} | {st['linear_slope_per_min']:+.6f} | {late['linear_slope_per_min']:+.6f} |\n"
report+='''
线性趋势为最小二乘斜率，不能按五分钟结果线性外推整场比赛漂移。去掉首分钟用于观察初段之后的趋势，不代表已证明预热结束。起止差受端点噪声影响，摘要同时保存了首尾 30 s 均值差、标准差和相邻样本最大变化。

![三轴相对起点变化与温度](validation/static_20261030/static_observation.png)

曲线为相对采集首点的角度变化；虚线只拟合第 60 s 之后的数据。三轴分别使用各自纵轴，温度单独显示。

## 证据与范围

[原始 CSV（gzip）](validation/static_20261030/live.csv.gz)、[统计摘要](validation/static_20261030/analysis_summary.json)、[采集脚本](validation/static_20261030/capture_static.py)、[分析与绘图脚本](validation/static_20261030/analyze_static.py)。解压原始 CSV 后共有 1501 条样本，未删除暂态 `data_valid=false` 或静止判定为 false 的样本。

本次增加一份固定静止条件下的短时观测记录，不修改既有零偏、温控、VQF 门限或 PID。未事先约定本车漂移验收阈值，因此只报告实测结果，不据此标为整项精度通过。冷上电重复性、三轴物理方向、动态响应、慢速恒转与整车负载仍按 [验收清单](hardware_acceptance.md) 分项验证。
'''
(out/'report.md').write_text(report,encoding='utf-8')