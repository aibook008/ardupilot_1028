#!/usr/bin/env python3
"""Zero-origin / observed-maximum fits, after df200_throttle_calibration.py."""
import csv
import os
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR', '/tmp/df200-calibration-mpl')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from df200_throttle_calibration import isotonic, write_csv

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/'docs/df200_throttle_calibration'


def main():
    samples = list(csv.DictReader((OUT/'samples.csv').open()))
    report = ['# DF-200 零起点、实测最大油门拟合与 SITL 复现方案', '',
              '更新：2026-11-03。采用用户指定假设：台架与飞控PWM定义一致，油门零点为0，上限取各组原始记录的最大油门。', '',
              '## 口径', '',
              '- 沿用 samples.csv 的原始行序、up/down标签和联合有效性筛选；只用up拟合。原始文件哈希、筛选条件见 [第一版报告](df200_throttle_calibration.md)。',
              '- 两组各自使用原始记录最大油门，不再用88%作为上限。每份文件按2个百分点分箱取中位数，并补回该文件最大有效上扫油门处的实测中位数，保留最高点。',
              '- 在2个百分点网格以及最大油门处，先逐文件插值（不外推），再跨文件等权取中位数，最后对RPM/推力/功率作单调回归。拟合使用其中油门≥20%的全部网格点，包括仅1份文件支持的高端。',
              '- 零点按用户假设锚定RPM、推力、动力电功率为0；零点到最低有效网格点线性连接仅用于复现，不是实测低端规律。这里动力电功率不含电调待机损耗。',
              '- 定义u=s/s_max，f=F/F_max，拟合f=(1−e)u+eu²，e∈[0,1]。误差分母为F_max，指标为样本内误差，不是独立验证。', '',
              '## 拟合结果', '', '| 组 | 最大油门 % | 上限支持文件数 | 参考推力 kgf | EXPO | RMSE % | 最大误差 % | 纯平方RMSE % |', '|---|---:|---:|---:|---:|---:|---:|---:|']
    coefficients = []
    details = []
    for group in ('135M10', '165M20'):
        all_rows = [r for r in samples if r['group']==group]
        high = max(float(r['throttle_pct']) for r in all_rows)
        runs = []
        for name in sorted(set(r['file'] for r in all_rows)):
            v = np.array([[float(r[k]) for k in ('throttle_pct','rpm','thrust_kgf','input_power_W')] for r in all_rows if r['file']==name and r['direction']=='up' and r['valid']=='1'])
            keys = np.floor(v[:,0]/2).astype(int)
            bins = np.array([np.median(v[keys==k],axis=0) for k in sorted(set(keys))])
            endpoint = np.median(v[v[:,0]==v[:,0].max()],axis=0)
            bins = np.vstack([bins[bins[:,0]<endpoint[0]], endpoint])
            runs.append(bins)
        result = []
        for q in sorted(set(list(np.arange(2,high,2))+[high])):
            vv = np.array([[np.interp(q,b[:,0],b[:,j]) for j in (1,2,3)] for b in runs if b[0,0]<=q<=b[-1,0]])
            if len(vv):
                result.append([q,len(vv),*np.median(vv,axis=0),vv[:,1].min(),vv[:,1].max()])
        a = np.array(result)
        assert a[-1,0] == high, 'Observed maximum lacks valid upward measurements'
        for j in (2,3,4):
            a[:,j]=isotonic(a[:,j])
        a=np.vstack([[0,0,0,0,0,0,0],a])
        write_csv(OUT/f'{group}_zero_max.csv',['throttle_pct','support_runs','rpm','thrust_kgf','input_power_W','thrust_run_min_kgf','thrust_run_max_kgf'],a)
        fit=a[a[:,0]>=20]
        u=fit[:,0]/high
        f=fit[:,3]/a[-1,3]
        d=u*u-u
        e=float(np.clip(np.dot(d,f-u)/np.dot(d,d),0,1))
        pred=(1-e)*u+e*u*u
        rmse=np.sqrt(np.mean((pred-f)**2))*100
        mx=np.max(abs(pred-f))*100
        sq=np.sqrt(np.mean((u*u-f)**2))*100
        coefficients.append([group,0,high,a[-1,3],e,rmse,mx,sq,int(a[-1,1]),len(fit)])
        report.append(f'| {group} | {high:.1f} | {int(a[-1,1])} | {a[-1,3]:.3f} | {e:.4f} | {rmse:.2f} | {mx:.2f} | {sq:.2f} |')
        fig,ax=plt.subplots(figsize=(8,5))
        ax.plot(a[:,0],a[:,3],label='Upward sweep lookup')
        x=np.linspace(0,high,300);z=x/high
        ax.plot(x,a[-1,3]*((1-e)*z+e*z*z),label=f'EXPO={e:.4f}')
        ax.plot(x,a[-1,3]*z*z,'--',label='Pure square')
        ax.fill_between(a[:,0],a[:,5],a[:,6],alpha=.15,label='Across-run range')
        ax.set(xlabel='Bench throttle (%)',ylabel='Thrust (kgf)',title=group+' zero-origin / observed-maximum fit')
        ax.grid(alpha=.3);ax.legend();fig.tight_layout();fig.savefig(OUT/f'{group}_zero_max.png',dpi=160);plt.close(fig)
        r68=a[a[:,0]==68][0]
        details += ['',f'### {group}', '',f'![{group}](df200_throttle_calibration/{group}_zero_max.png)', '',
                    f'F(s) ≈ {a[-1,3]:.4f} × [{1-e:.6f} × (s/{high:g}) + {e:.6f} × (s/{high:g})²] kgf，s为台架油门百分数。牛顿值乘9.80665。', '',
                    f'68%对应u={68/high:.4f}；查表推力{r68[3]:.2f} kgf，拟合推力{a[-1,3]*((1-e)*(68/high)+e*(68/high)**2):.2f} kgf。', '',
                    f'实际最大记录为{high:g}%，端点只有{int(a[-1,1])}份文件支持。参考推力是上扫单调合并曲线在最大油门处的值，不是所有记录中的峰值拉力。']
    write_csv(OUT/'zero_max_expo_fits.csv',['group','low_pct','high_pct','reference_thrust_kgf','expo','rmse_pct','max_error_pct','square_rmse_pct','endpoint_runs','fit_points'],coefficients)
    report += ['', '单一EXPO的RMSE约7%、最大误差约11%，精度有限。高油门推力接近平台，零起点的单参数曲线不能同时描述低端和高端；建议物理复现优先用分段查表，EXPO仅作简化对照。两组最高油门端点均仅有1份测试支持。单调回归会合并高端推力回落，因此F_max可能与最高油门那一行的原始拉力不同。']
    mean_e = float(np.mean([r[4] for r in coefficients]))
    report += ['', '## 共用平均EXPO的增量误差', '',
               f'算术平均EXPO={mean_e:.6f}。以下仍保留各组自身的s_max与F_max，只比较共用e的影响，不等于已实现共同PWM端点的参数方案。', '',
               '| 组 | 独立e RMSE % | 共用e RMSE % | 共用e最大误差 % | 仅平均化新增偏差上界 kgf/桨 |',
               '|---|---:|---:|---:|---:|']
    for row in coefficients:
        group, _, high, force_max, individual_e, rmse, *_ = row
        a = np.genfromtxt(OUT/f'{group}_zero_max.csv', delimiter=',', skip_header=1)
        a = a[a[:, 0] >= 20]
        u = a[:, 0]/high
        residual = (1-mean_e)*u+mean_e*u*u-a[:, 3]/force_max
        bound = abs(mean_e-individual_e)*force_max/4
        report.append(f'| {group} | {rmse:.2f} | {np.sqrt(np.mean(residual**2))*100:.2f} | {np.max(abs(residual))*100:.2f} | {bound:.3f} |')
    report += ['', '两条拟合曲线的差为Δf=(e_individual−e_mean)u(1−u)，因此最大绝对差为0.007838，即各组参考满推力的0.784%。这是相对独立EXPO拟合的新增误差，不能替代对实测数据的总误差。',
               '若按共用e反解目标推力t=0.68，u=0.738127：独立拟合曲线交付内桨0.673940、外桨0.686060，偏差为目标的−0.891%、+0.891%。此处0.68是目标推力比例，不是台架68%油门。',
               '以上还未包括内外桨95%/100%端点差异、SPIN映射、电压补偿和混控能力差异。4内4外的标量推力偏差不能推导成姿态力矩；需结合几何、倾转角与各电机输出计算。']
    report += details
    report += ['', '## 仿真复现方案（待实施）', '',
               '### 1. 先复现电调物理响应', '',
               '在DF-200专用SITL分支读取原始PWM，按s=100×(PWM−PWM_min)/(PWM_max−PWM_min)还原台架油门（假定同一PWM定义，例如1000–2000 μs）。物理模型不得先扣除飞控SPIN_MIN再把结果当成台架油门。', '',
               '按对应组将s钳位在[0,s_max]，从*_zero_max.csv分别插值得到RPM、静态推力和电功率。上限之外钳位，不外推；内桨95%以上的真实响应未测到，外桨90%以上只由1份测试支持。', '',
               '第一阶段采用直接静态三曲线复现：推力乘9.80665及ρ/1.225，功率保持表值；明确只验证静态台架，无来流、无姿态运动，不用于直接声称前飞有效。零油门关闭动力，不注入待机功率。扭矩仍需由同批台架另行整理，本次未提供新的扭矩标定。', '',
               '当前模型是cmd×3050/3150→RPM→表。只替换成实测油门→RPM再查旧推力表，未必精确复现台架推力，因为内桨仍是另一张风洞表。要保留前飞能力，可后续标定零来流推力/RPM基线，并以已有风洞表相对零来流的变化构造来流修正，避免直接以静态表覆盖整个飞行包线。', '',
               '### 2. 再验证飞控反向补偿', '',
               '若目标推力比例为t，理想反解：u=[−(1−e)+sqrt((1−e)²+4et)]/(2e)，台架油门s=s_max×u，PWM=PWM_min+(PWM_max−PWM_min)×s/100。e=0时u=t。', '',
               '这一步必须在混控后按电机组处理：内外桨e及s_max不同，当前Matrix共用一套thr_lin，单改Q_M_THST_EXPO不能同时精确实现两组补偿。优先增加DF-200可开关的分组映射，并处理现有SPIN映射、电压补偿、反向换算和输出变化率限制，避免新反函数与原EXPO串联重复补偿。', '',
               '共同PWM定义不等于SPIN_MIN=0。上面u以原始PWM零点为起点，标准飞控EXPO的命令位于SPIN_MIN/MAX之间；若保持非零SPIN_MIN，不能把这里的e直接填入参数。采用分组查表/拟合逆映射时，需显式决定最低运转PWM及其对应推力；先做静态输出测试，再接入解锁/spool路径。', '',
               '两组曲线各自归一化并不表示单桨最大牛顿数相同。混控差动增益及throttle_factor需按各组实际能力核对，不能仅因两组同t就称为相同牛顿输出。HOVER也应在新映射下重新计算，并用稳态悬停核对。', '',
               '### 3. 验证顺序与验收记录', '',
               '1. 静态PWM扫描：按原始PWM定义回放上扫网格和68%点，记录逐桨PWM、台架油门、RPM、推力N、电功率W。直接查表模式在网格节点应复现CSV（仅允许浮点舍入）；拟合模式按本报告RMSE和最大误差核对，不混用两套验收标准。',
               '2. 指令推力扫描：t取0、0.1…1，检查分组反解后的实际F/F_max与t之差、单调性及端点钳位；原始RPM线性模型与新模型做同输入A/B。',
               '3. 接入飞控：检查解锁、怠速、spool、饱和、停机、转换及内外桨差动，随后才做SITL悬停和垂起。单独记录高度/速度、最终加速度目标、各桨推力和原始未平滑总功率。',
               '4. 90/110 kW目标需另行核验峰值与超限时长；静态曲线拟合不构成功率上界，也尚未辨识电机动态时间常数。', '',
               '## 产物与状态', '',
               '本次完成零起点拟合、分组查表CSV和绘图；未修改SITL源码或飞控参数，未编译或运行飞行仿真。', '',
               '```bash', 'python3 docs/scripts/df200_throttle_calibration.py', 'python3 docs/scripts/df200_throttle_zero_fit.py', '```', '']
    (ROOT/'docs/df200_throttle_zero_fit.md').write_text('\n'.join(report))
    print('\n'.join(report[:22]))


if __name__=='__main__':
    main()
