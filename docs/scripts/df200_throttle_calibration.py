#!/usr/bin/env python3
"""Reproduce DF-200 bench throttle calibration without modifying raw files."""
import csv
import hashlib
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/df200-calibration-mpl')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'docs/df200_throttle_calibration'


def write_csv(path, header, rows):
    with path.open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows(rows)


def isotonic(y):
    """Equal-weight pool-adjacent-violators projection."""
    pools = []
    for v in y:
        pools.append([float(v), 1])
        while len(pools) > 1 and pools[-2][0] > pools[-1][0]:
            b, a = pools.pop(), pools.pop()
            n = a[1] + b[1]
            pools.append([(a[0]*a[1] + b[0]*b[1])/n, n])
    return np.array([v for v, n in pools for _ in range(n)])


def main():
    OUT.mkdir(exist_ok=True)
    report = ['# DF-200 实测油门曲线标定', '',
              '生成日期：2026-11-03。依据当前目录下8份原始台架文件；本报告不采用旧模型的峰值。', '',
              '## 方法与适用范围', '',
              '- 保留文件行序，不按存在重置的时间戳全局排序。每份文件以最大油门首次出现的位置划分上扫/下扫；峰顶保持可能归入下扫，方向仅为扫描阶段标签。',
              '- 有效点要求油门>0、200≤RPM≤3500、拉力>0.2 kgf、电调侧电流>0.3 A，所用字段均为有限数。保留原始电压，不做未经验证的电压归一化。',
              '- 每份文件、每个方向按2个百分点分箱，使用油门/RPM/拉力/功率/电压的中位数。跨文件在20–88%每2个百分点及90%网格插值，禁止越过各文件有效分箱端点外推；文件等权，避免长平台占更大权重。',
              '- 合并曲线取各文件结果中位数；RPM、拉力、功率采用等权单调回归。跨次最小/最大值反映重复性，不是置信区间。曲线来自扫描，不能声称已消除电机动态滞后。',
              '- 上扫为第一版主标定，下扫仅作比较。90%端点若无足够文件支持会明确显示数量；不推断100%油门性能。',
              '- EXPO仅在20–88%、至少3份文件支持的区间拟合：u=(油门−下限)/(88−下限)，f=F/F(88)。下限分别假设0%、10%、15%，不把假设称为实测起转点；拟合f=(1−e)u+eu²，e限制在[0,1]。误差以F(88)百分比计。',
              '- 稳定平台另行提取：连续至少5行油门极差≤0.2个百分点、行间时间差0–400 ms；丢弃前3行后要求RPM变异系数≤2%、拉力变异系数≤3%。短平台只作证据，不替代扫描主曲线。', '',
              '## 原始数据清单', '', '| 文件 | SHA256 | 总行数 | 有效行数 | 有效点电压范围 V |', '|---|---|---:|---:|---:|']
    groups = {}
    raw_rows, platform_rows = [], []
    for group in ('135M10', '165M20'):
        runs = []
        for p in sorted((ROOT / 'docs/df_original_documents' / (group+'峰值拉力测试数据')).glob('*.xls')):
            rows = []
            for line_no, line in enumerate(p.read_text(encoding='gbk').splitlines()[2:], 3):
                try:
                    r = [float(x) for x in line.split('\t')]
                except ValueError:
                    continue
                if len(r) == 16:
                    rows.append((line_no, r))
            a = np.array([r for _, r in rows])
            peak = int(np.argmax(a[:, 2]))
            valid = np.isfinite(a[:, [2, 3, 4, 5, 6, 9]]).all(axis=1)
            valid &= (a[:, 2] > 0) & (a[:, 5] >= 200) & (a[:, 5] <= 3500) & (a[:, 6] > .2) & (a[:, 4] > .3)
            directions = np.where(np.arange(len(a)) <= peak, 'up', 'down')
            # Columns: throttle %, RPM, kgf, electrical input W, bus V.
            values = a[:, [2, 5, 6, 9, 3]]
            for i, (line_no, r) in enumerate(rows):
                raw_rows.append([group, p.name, line_no, r[0], directions[i], int(valid[i]), *values[i]])
            bins = {}
            for direction in ('up', 'down'):
                v = values[valid & (directions == direction)]
                keys = np.floor(v[:, 0]/2).astype(int)
                bins[direction] = np.array([np.median(v[keys == k], axis=0) for k in sorted(set(keys))])
            runs.append((p.name, bins))
            voltage = a[valid, 3]
            report.append(f'| {p.name} | `{hashlib.sha256(p.read_bytes()).hexdigest()}` | {len(a)} | {valid.sum()} | {voltage.min():.1f}–{voltage.max():.1f} |')
            start = 0
            while start < len(a):
                end = start+1
                while end < len(a) and np.ptp(a[start:end+1, 2]) <= .2 and 0 < a[end, 0]-a[end-1, 0] <= 400:
                    end += 1
                if end-start >= 5:
                    ids = np.arange(start+3, end)
                    ids = ids[valid[ids]]
                    if len(ids) >= 2:
                        tail = values[ids]
                        rpm_cv = np.std(tail[:, 1])/np.mean(tail[:, 1])
                        force_cv = np.std(tail[:, 2])/np.mean(tail[:, 2])
                        if rpm_cv <= .02 and force_cv <= .03:
                            platform_rows.append([group, p.name, rows[start][0], rows[end-1][0], len(ids), *np.median(tail, axis=0), rpm_cv, force_cv])
                start = end
        groups[group] = runs
    write_csv(OUT/'samples.csv', ['group', 'file', 'source_line', 'time_ms', 'direction', 'valid', 'throttle_pct', 'rpm', 'thrust_kgf', 'input_power_W', 'voltage_V'], raw_rows)
    write_csv(OUT/'platforms.csv', ['group', 'file', 'start_line', 'end_line', 'tail_n', 'throttle_pct', 'rpm', 'thrust_kgf', 'input_power_W', 'voltage_V', 'rpm_cv', 'force_cv'], platform_rows)
    fit_rows = []
    for group, runs in groups.items():
        fig, axes = plt.subplots(2, 2, figsize=(11, 8))
        summaries = {}
        for direction in ('up', 'down'):
            results = []
            for q in list(range(20, 90, 2))+[90]:
                vv = []
                for _, bins in runs:
                    b = bins[direction]
                    if len(b) >= 2 and b[0, 0] <= q <= b[-1, 0]:
                        vv.append([np.interp(q, b[:, 0], b[:, j]) for j in range(1, 5)])
                if vv:
                    v = np.array(vv)
                    results.append([q, len(v), *np.median(v, axis=0), v[:, 1].min(), v[:, 1].max()])
            s = np.array(results)
            for j in (2, 3, 4):
                s[:, j] = isotonic(s[:, j])
            summaries[direction] = s
            write_csv(OUT/f'{group}_{direction}.csv', ['throttle_pct', 'run_count', 'rpm_monotonic', 'thrust_kgf_monotonic', 'input_power_W_monotonic', 'voltage_V', 'thrust_run_min_kgf', 'thrust_run_max_kgf'], s)
            for ax, j, label in zip(axes.flat, (2, 3, 4, 5), ('RPM', 'Thrust (kgf)', 'Electrical input (W)', 'Bus voltage (V)')):
                ax.plot(s[:, 0], s[:, j], label=direction)
                for name, bins in runs:
                    b = bins[direction]
                    if len(b):
                        ax.scatter(b[:, 0], b[:, j-1], s=5, alpha=.15)
                ax.set(xlabel='Bench throttle (%)', ylabel=label)
                ax.grid(alpha=.3)
                ax.legend()
            axes.flat[1].fill_between(s[:, 0], s[:, 6], s[:, 7], alpha=.12)
        fig.suptitle(group+' bench throttle curves (sweep data)')
        fig.tight_layout()
        fig.savefig(OUT/f'{group}.png', dpi=160)
        plt.close(fig)
        s = summaries['up']
        report += ['', f'## {group} 结果', '', f'![{group}](df200_throttle_calibration/{group}.png)', '',
                   '主表为上扫、跨文件等权结果；90%不是100%端点。', '',
                   '| 台架油门 % | 支持文件数 | RPM | 单桨推力 kgf | 跨次推力范围 kgf | 输入功率 kW |', '|---:|---:|---:|---:|---:|---:|']
        for q in (20, 30, 40, 50, 60, 68, 70, 80, 88, 90):
            row = s[s[:, 0] == q]
            if len(row):
                r = row[0]
                report.append(f'| {q} | {int(r[1])} | {r[2]:.0f} | {r[3]:.2f} | {r[6]:.2f}–{r[7]:.2f} | {r[4]/1000:.2f} |')
        report += ['', '### EXPO 敏感性', '', '| 假设有效下限 % | 拟合 EXPO | RMSE % | 最大绝对误差 % | 纯平方 RMSE % |', '|---:|---:|---:|---:|---:|']
        fit = s[(s[:, 0] <= 88) & (s[:, 1] >= 3)]
        endpoint = np.interp(88, s[:, 0], s[:, 3])
        for low in (0, 10, 15):
            u = (fit[:, 0]-low)/(88-low)
            f = fit[:, 3]/endpoint
            d = u*u-u
            e = float(np.clip(np.dot(d, f-u)/np.dot(d, d), 0, 1))
            residual = (1-e)*u+e*u*u-f
            rmse, maxerr, square = np.sqrt(np.mean(residual**2))*100, np.max(abs(residual))*100, np.sqrt(np.mean((u*u-f)**2))*100
            fit_rows.append([group, low, 88, len(fit), e, rmse, maxerr, square])
            report.append(f'| {low} | {e:.3f} | {rmse:.2f} | {maxerr:.2f} | {square:.2f} |')
        down = summaries['down']
        common = [q for q in s[:, 0] if q in down[:, 0] and s[s[:, 0]==q, 1][0] == 4 and down[down[:, 0]==q, 1][0] >= 2]
        if common:
            diff = [float(down[down[:, 0]==q, 3][0]-s[s[:, 0]==q, 3][0]) for q in common]
            report += ['', f'上扫4份、下扫至少2份共同支持区间：{min(common):.0f}–{max(common):.0f}%；下扫−上扫推力差范围 {min(diff):.2f} 至 {max(diff):.2f} kgf。不可将差异单独归因于电调迟滞，扫描速度、动态、温度、电压均可能影响。']
    write_csv(OUT/'expo_fits.csv', ['group', 'assumed_low_pct', 'reference_high_pct', 'fit_points', 'expo', 'rmse_pct', 'max_error_pct', 'square_rmse_pct'], fit_rows)
    report += ['', '## 使用结论', '',
               '- 165M20第2次测试高油门段RPM大量记录为6，按联合有效性条件排除；这不证明同一行拉力必然失效，但它不能用于完整的油门→RPM→推力映射。外桨高油门曲线由其余3份文件支持。',
               '- 135M10第3次测试有效行电压最低100.8 V，低电压在上扫与下扫均存在；不将它视为约399 V稳态数据，比较图展示电压变化。',
               '- 本次生成的是原始油门百分比域的扫描标定，可直接在实测范围内插值得到RPM、推力、电功率。平台明细见 platforms.csv；原始逐行筛选和方向标签见 samples.csv。',
               f'- 共提取 {len(platform_rows)} 个符合上述条件的短平台。未作电机惯量辨识，也未以短平台证明全曲线稳态。',
               '- EXPO随端点定义改变，表内数值不能直接写入Q_M_THST_EXPO。应先明确台架百分比与PWM端点关系，以及飞控spin范围，再在同一有效命令域重拟合。',
               '- 下一步SITL可增加台架油门→RPM插值，但必须显式定义cmd与台架百分比的映射；不能直接以台架68%替换当前cmd=0.68。',
               '- 本次未修改控制代码、SITL模型或默认参数；未编译、未进行飞行验证。', '',
               '复算命令：', '', '```bash', 'python3 docs/scripts/df200_throttle_calibration.py', '```', '']
    (ROOT/'docs/df200_throttle_calibration.md').write_text('\n'.join(report))
    print('\n'.join(report))


if __name__ == '__main__':
    main()
