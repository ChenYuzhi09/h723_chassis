import csv,json,statistics,math,gzip
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
out=Path('build/board_dynamic_20261031/yaw_02')
rows=list(csv.DictReader((out/'live.csv').open(newline='',encoding='utf-8')))
s=json.loads((out/'summary.json').read_text())
t=[float(r['elapsed_s']) for r in rows]
first=[r for r in rows if float(r['elapsed_s'])<=5]
last=[r for r in rows if float(r['elapsed_s'])>=t[-1]-5]
s['rest_window_s']=5
s['rest_window_means']={}
for key in ('yaw_total_deg','pitch_deg','roll_deg'):
 a=statistics.mean(float(r[key]) for r in first);b=statistics.mean(float(r[key]) for r in last)
 s['rest_window_means'][key]={'before':a,'after':b,'difference':b-a}
g=[float(r['gyro_z_rad_s'])*180/math.pi for r in rows]
y=[float(r['yaw_total_deg']) for r in rows]
der=[(b-a)/(tb-ta) for a,b,ta,tb in zip(y,y[1:],t,t[1:])]
gmid=[(a+b)/2 for a,b in zip(g,g[1:])]
moving=[(a,b) for a,b in zip(der,gmid) if abs(b)>5]
s['yaw_derivative_vs_gyro_z_sign_agreement']=sum(a*b>0 for a,b in moving)/len(moving) if moving else None
s['moving_intervals_over_5deg_s']=len(moving)
s['instruction']='Flat board; viewed from above, counterclockwise out, hold, clockwise back; user replied completed.'
s['excluded_segment']='yaw_01 preserved locally, excluded at user restart request'
s['all_calibration_loaded']=all(r['saved']=='True' and r['offsets_init']=='True' for r in rows)
s['all_offsets_unchanged']=all(r[k]==rows[0][k] for r in rows for k in ('offset_x','offset_y','offset_z'))
s['temperature_c']={'min':min(float(r['temperature_c']) for r in rows),'max':max(float(r['temperature_c']) for r in rows)}
fig,axs=plt.subplots(4,1,figsize=(10,9),sharex=True,layout='constrained')
for ax,key,label,color in zip(axs[:3],('yaw_total_deg','pitch_deg','roll_deg'),('Yaw change (deg)','Pitch change (deg)','Roll change (deg)'),('#2563eb','#d97706','#0d9488')):
 base=s['rest_window_means'][key]['before']
 ax.plot(t,[float(r[key])-base for r in rows],color=color,lw=1.2)
 ax.set_ylabel(label);ax.grid(True,alpha=.25)
 ax.axhline(0,color='#64748b',lw=.7,ls='--')
for key,label,color in [('gyro_x_rad_s','X','#d97706'),('gyro_y_rad_s','Y','#0d9488'),('gyro_z_rad_s','Z','#2563eb')]:
 axs[3].plot(t,[float(r[key])*180/math.pi for r in rows],label=label,color=color,lw=1)
axs[3].legend(loc='best',ncol=3);axs[3].set_ylabel('Sensor gyro (deg/s)');axs[3].grid(True,alpha=.25)
axs[3].set_xlabel('Time since capture start (s)')
fig.suptitle('Hand rotation 1: flat-board horizontal out-and-back\nAngles relative to first 5 s mean; axes have independent scales',fontsize=12)
fig.savefig(out/'horizontal_rotation.png',dpi=160);plt.close(fig)
(out/'analysis_summary.json').write_text(json.dumps(s,indent=2),encoding='utf-8')
with (out/'live.csv.gz').open('wb') as f:
 with gzip.GzipFile(filename='live.csv',fileobj=f,mode='wb',mtime=0) as dst:dst.write((out/'live.csv').read_bytes())
assert gzip.decompress((out/'live.csv.gz').read_bytes())==(out/'live.csv').read_bytes()
report=f'''# 单板手动水平转动（2026-10-31）

本次有效段为 `yaw_02`。用户要求重新开始后，旧 `yaw_01` 仅保留在本地，不用于本记录结论。操作提示为：板子平放，静置约 5 s，从上方看逆时针转约 30～60°，保持约 5 s，再顺时针转回原朝向并放稳；用户回复完成后再采集约 5 s。

## 方法

无线 CMSIS-DAP / SWD 500 kHz、HID、quirk，小块读取；匹配 Keil ELF 的应用段 151500 字节再次逐字节校验通过。ELF SHA256：`{s['elf_sha256']}`。连续读取 {s['duration_s']:.3f} s、{s['samples']} 组，目标采样间隔 0.1 s；字段分块异步读取，非原子快照。无暂停、复位、烧录或重新标定，结束时 CPU 为 `{s['target_state']}`。

## 结果

- 姿态与 VQF ready 观测全程有效：`{s['all_pose_valid']}`；观察到设备或 VQF 故障：`{s['any_fault']}`。
- 已保存零偏全程加载且未变：`{s['all_calibration_loaded'] and s['all_offsets_unchanged']}`；标定状态 `{s['calibration_states']}`。
- yaw 总变化幅度 {s['yaw_total_deg']['range']:.3f}°，明显大于 pitch/roll，符合水平转动的主要轴响应。
- 按提示的动作顺序，离开起点阶段 yaw 增大，返回阶段 yaw 减小。对传感器 Z 轴角速度绝对值超过 5°/s 的 {len(moving)} 个相邻观测区间，yaw 差分与 Z 轴角速度同号比例为 {s['yaw_derivative_vs_gyro_z_sign_agreement']*100:.1f}%。只检查基本方向一致性，不作为精确延迟测量。
- 温度 {s['temperature_c']['min']:.3f}～{s['temperature_c']['max']:.3f}℃，为本段读数；温控长期或环境适应性未在本段验收。

| 角度 | 全段幅度 ° | 首 5 s 均值 ° | 末 5 s 均值 ° | 均值差 ° |
| --- | ---: | ---: | ---: | ---: |
'''
for key,label in [('yaw_total_deg','yaw（累计）'),('pitch_deg','pitch'),('roll_deg','roll')]:
 st=s['rest_window_means'][key]
 report+=f"| {label} | {s[key]['range']:.4f} | {st['before']:.4f} | {st['after']:.4f} | {st['difference']:+.4f} |\n"
report+='''
首末均值差是手动回位之后的观测差，不是算法回位误差；没有外部角度基准、固定旋转夹具或精确回位标记。pitch/roll 的小幅变化也不能直接归因为算法串轴，手转可能带入倾斜。此次只支持“当前摆放和操作下，水平转动以 yaw 响应为主、角速度方向一致、姿态未失效”。

![水平转动与角速度](validation/dynamic_20261031/yaw_02/horizontal_rotation.png)

三幅角度图分别以首 5 s 均值为零点、独立纵轴。底图为真实传感器轴角速度，非数值求导。

[原始 CSV（gzip）](validation/dynamic_20261031/yaw_02/live.csv.gz)、[摘要](validation/dynamic_20261031/yaw_02/analysis_summary.json)、[分析脚本](validation/dynamic_20261031/yaw_02/analyze_dynamic.py)、[采集脚本](validation/dynamic_20261031/yaw_02/capture_dynamic.py)。脚本地址仅适用于上述 ELF，本地运行目录为 `build/board_dynamic_20261031/yaw_02/`。

另外两条物理转轴的倾斜动作尚未执行，完整三轴方向与精度尚未验收。按 [验收清单](hardware_acceptance.md) 继续分段记录。
'''
(out/'report.md').write_text(report,encoding='utf-8')
print(json.dumps({'rest_window_means':s['rest_window_means'],'sign_agreement':s['yaw_derivative_vs_gyro_z_sign_agreement'],'moving_intervals':len(moving),'temperature_c':s['temperature_c']},indent=2))