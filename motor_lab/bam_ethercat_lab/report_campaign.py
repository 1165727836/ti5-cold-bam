"""Generate the Chinese campaign report from frozen per-motor fits."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.font_manager import fontManager, FontProperties
import numpy as np

from motor_lab.bam_sim_lab.model import Parameters
from .fit_campaign import KEYS, MomentReplay, aggregate, save_csv
from .review import load_segments


BLUE = '#15516a'
ORANGE = '#b75124'
INK = '#162c38'
MODELS = ['ri100_120_51','ri80_97_51','ri70_80_51','ri60_70_51','ri50_60_51','ri40_52_51']


def short(model):
    return 'RI' + '-'.join(model[2:].split('_')[:2])


def page(title, caption):
    fig = plt.figure(figsize=(11.69,8.27), facecolor='white')
    fig.text(.065,.90,title,size=23,color=INK)
    fig.text(.065,.85,caption,size=11,color=BLUE)
    fig.text(.065,.04,'RI 系列 51∶1   /   冷态 BAM   /   输出轴侧',size=9,color=BLUE)
    return fig


def table(fig, box, headers, body):
    ax = fig.add_axes(box)
    ax.axis('off')
    t=ax.table(cellText=body,colLabels=headers,cellLoc='center',loc='center',bbox=(0,0,1,1))
    t.auto_set_font_size(False)
    t.set_fontsize(10)
    for (r,c),cell in t.get_celld().items():
        cell.set_linewidth(.5)
        cell.set_edgecolor('white')
        cell.set_facecolor(BLUE if r==0 else ('#e7eff1' if r%2 else '#f4f7f7'))
        cell.get_text().set_color('white' if r==0 else INK)
    return t


def add(pdf, fig):
    pdf.savefig(fig)
    plt.close(fig)


def report(clean, dest):
    font='/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf'
    fontManager.addfont(font)
    plt.rcParams.update({'font.family':['DejaVu Sans',FontProperties(fname=font).get_name()],'pdf.fonttype':42,
                         'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False})
    result={m:json.loads((dest/m/'result.json').read_text()) for m in MODELS}
    geometry=json.loads((dest/'plate_geometry.json').read_text())
    by_load=[]; overview=[]; parameters=[]; release_metrics=[]; high_detail=[]
    for m in MODELS:
        with (dest/m/'segments.csv').open(encoding='utf-8-sig') as f:
            records=list(csv.DictReader(f))
        for r in records:
            for k in ('payload_kg','trial_weight','rmse_deg','mae_deg','velocity_rmse_rad_s','max_deg'):
                r[k]=float(r[k])
        for split, fit in result[m]['splits'].items():
            for stage in ('linear','refined'):
                p=fit[stage]
                parameters.append(dict(model=m,split=split,stage=stage,**p,delta_deg=np.degrees(p['delta_rad'])))
                for group in ('train','held'):
                    score=fit['scores'][stage][group]
                    overview.append(dict(model=m,split=split,stage=stage,partition=group,**score))
                    subset=[r for r in records if (r['split'],r['stage'],r['partition'])==(split,stage,group)]
                    for mass in sorted({r['payload_kg'] for r in subset}):
                        for phase in ('all','excitation','release'):
                            matching=[r for r in subset if r['payload_kg']==mass and (phase=='all' or r['phase']==phase)]
                            by_load.append(dict(model=m,split=split,stage=stage,partition=group,payload_kg=mass,phase=phase,**aggregate(matching)))
                    rr=[r for r in subset if r['phase']=='release']
                    tail=np.mean([abs(float(r['real_final_deg'])-float(r['sim_final_deg'])) for r in rr])
                    peak=np.mean([abs(float(r['real_peak_speed'])-float(r['sim_peak_speed'])) for r in rr])
                    release_metrics.append(dict(model=m,split=split,stage=stage,partition=group,
                                                final_angle_mae_deg=tail,peak_speed_mae_rad_s=peak,**aggregate(rr)))
                    if (split,stage,group)==('high_load','refined','held'):
                        high_detail.extend(dict(model=m,phase=r['phase'],trial_id=int(r['trial_id']),
                                                trajectory=r['trajectory'],rmse_deg=r['rmse_deg']) for r in subset)
    for name,rows in [('scores',overview),('parameters',parameters),('scores_by_load_phase',by_load),
                      ('release_scores',release_metrics)]:
        save_csv(dest/(name+'.csv'), rows)

    with PdfPages(dest/'六台关节模组_冷态BAM辨识报告.pdf') as pdf:
        for split,title,caption in [
            ('repeat','三档联合拟合与第二轮验证','每台三档各取第一轮 8 条更新参数，第二轮共 24 条仅做前向回放。'),
            ('high_load','最高配重整档外推','每台用低、中两档第一轮 16 条重新辨识；最高档两轮共 16 条均不参与参数更新。')]:
            fig=page(title,caption+'    配重片几何：'+geometry['status'])
            headers=['模组','配重 / kg' if split=='repeat' else '留出 / kg','训练初值 / °','训练精调 / °',
                     '留出初值 / °','留出精调 / °','留出改善']
            body=[]
            for m in MODELS:
                loads=result[m]['loads_kg']; s=result[m]['splits'][split]['scores']
                a,b=s['linear']['held']['rmse_deg'],s['refined']['held']['rmse_deg']
                label=' / '.join(f'{x:g}' for x in loads) if split=='repeat' else f'{loads[-1]:g}'
                body.append([short(m),label,f"{s['linear']['train']['rmse_deg']:.2f}",
                             f"{s['refined']['train']['rmse_deg']:.2f}",f'{a:.2f}',f'{b:.2f}',f'{100*(a-b)/a:+.1f}%'])
            table(fig,[.065,.39,.87,.40],headers,body)
            fig.text(.065,.31,'表内为整段角度 RMSE。初值与精调使用相同实测初始状态、反馈电流、回放窗口和 1 ms 积分步长。',size=11)
            fig.text(.065,.25,'主动段输入实测电流，撤力段输入零力矩。角度每 20 ms 评价，各条试次等权；有释放的试次两段各占一半。',size=10)
            note=('“留出改善”按（初值误差 − 精调误差）/ 初值误差计算。两轮覆盖相同配重与轨迹。'
                  if split=='repeat' else '最高档只提供配重几何、段初始状态及主动段实测电流。结果衡量本次质量跨度内的电流驱动运动预测。')
            fig.text(.065,.18,note,size=10)
            drift=[short(m) for m in MODELS if result[m]['splits'][split]['scores']['linear']['held']['max_deg']>360]
            if drift:
                fig.text(.065,.12,'初值回放单点偏差超过一圈：'+ '、'.join(drift)+'。误差按连续输出角计算；实测摆臂没有做整圈运动。',size=10,color=ORANGE)
            final_drift=[short(m) for m in MODELS if result[m]['splits'][split]['scores']['refined']['held']['max_deg']>360]
            if final_drift:
                fig.text(.065,.077,'精调后留出回放仍出现超过一圈的偏差：'+'、'.join(final_drift)+'。这些模型在该验证条件下出现明显预测失准。',size=10,color=ORANGE)
            add(pdf,fig)

        fig=page('每台模组的六个辨识参数','以下采用三档联合拟合的精调结果。外推检验另用一套低、中档参数，完整数值见 parameters.csv。')
        body=[]
        for m in MODELS:
            p=result[m]['splits']['repeat']['refined']
            body.append([short(m)]+[f'{p[k]:.4f}' for k in KEYS[:-1]]+[f"{np.degrees(p['delta_rad']):+.3f}"])
        table(fig,[.065,.40,.87,.39],['模组','J₀ / kg·m²','H / kg·m','Fc / N·m','b / N·m·s/rad','Keff / N·m/A','δ / °'],body)
        fig.text(.065,.32,'J₀ 是模组与裸臂共同的输出轴等效惯量。H 是裸臂一阶质量矩。Fc、b 表示关节输出端等效库仑与黏性摩擦。',size=10)
        fig.text(.065,.25,'重力项采用 g (H + mR) sin(q + δ)，m 为额外配重。惯量采用 J₀ + mR² + I片中心。',size=11)
        fig.text(.065,.18,'每台的三档 XML 使用等效刚体复现 H 和 J₀。XML 内用于数值实现的质量和质心不作为独立测量值。',size=10)
        add(pdf,fig)

        fig=page('最高配重的主动段与撤力段','使用低、中档训练得到的精调参数。主动段共 16 条，释放段共 4 条；末角取最后一秒角度的中位数。')
        body=[]
        for m in MODELS:
            r=next(r for r in release_metrics if (r['model'],r['split'],r['stage'],r['partition'])==(m,'high_load','refined','held'))
            active=next(r for r in by_load if (r['model'],r['split'],r['stage'],r['partition'],r['phase'])==(m,'high_load','refined','held','excitation'))
            body.append([short(m),f"{result[m]['loads_kg'][-1]:g}",f"{active['rmse_deg']:.2f}",f"{r['rmse_deg']:.2f}",
                         f"{r['peak_speed_mae_rad_s']:.3f}",f"{r['final_angle_mae_deg']:.2f}"])
        table(fig,[.065,.39,.87,.4],['模组','留出 / kg','主动 RMSE / °','撤力 RMSE / °','撤力峰速 MAE / rad/s','末角 MAE / °'],body)
        fig.text(.065,.30,'峰速采用每段角速度绝对值的最大值。峰速和末角的 MAE 都先逐段求差的绝对值，再对该档四次释放平均。',size=10)
        fig.text(.065,.22,'各配重、主动与释放阶段的指标保存在 scores_by_load_phase.csv；单条试次的预测误差在各型号 segments.csv。',size=10)
        worst=max(high_detail,key=lambda r:r['rmse_deg'])
        term='主动段' if worst['phase']=='excitation' else '释放段'
        fig.text(.065,.14,f"最大单段角度 RMSE 为 {worst['rmse_deg']:.2f}°，来自 {short(worst['model'])} 最高档第 {worst['trial_id']} 条的{term}。",size=10,color=BLUE)
        add(pdf,fig)

        fig,axs=plt.subplots(2,3,figsize=(11.69,8.27))
        fig.subplots_adjust(left=.08,right=.96,top=.82,bottom=.13,hspace=.52,wspace=.28)
        fig.text(.065,.90,'最高配重释放的实测与前向预测',size=23,color=INK)
        fig.text(.065,.85,'统一选取最高档第 16 条释放，使用低、中档训练参数。所有模组采用相同选取规则。',size=11,color=BLUE)
        for ax,m in zip(axs.flat,MODELS):
            info=result[m]; mass=info['loads_kg'][-1]
            segments=load_segments(clean/m/'index.json')
            s=next(s for s in segments if s['payload_kg']==mass and s['trial_id']==16 and s['phase']=='release')
            plate={float(k):v for k,v in info['plate_centroid_inertia_per_kg_m2'].items()}
            rep=MomentReplay([s],Parameters(payload_radius_m=info['radius_m'],current_to_torque_Nm_A=1.),plate,.001)
            try:
                ax.plot(s['t'],np.degrees(s['q']),c=INK,lw=1.9,label='实测')
                for stage,label,color in [('linear','线性初值','#77959b'),('refined','非线性精调',ORANGE)]:
                    x=[info['splits']['high_load'][stage][k] for k in KEYS]
                    pred=rep.run(x)[s['key']][0]
                    ax.plot(s['t'],np.degrees(pred),c=color,lw=1.35,ls='--' if stage=='linear' else '-',label=label)
            finally:
                rep.close()
            ax.set(title=f'{short(m)} · {mass:g} kg', xlabel='释放时间 / s', ylabel='输出角度 / °')
            ax.grid(axis='y',alpha=.2)
        fig.legend(*axs.flat[0].get_legend_handles_labels(),loc='lower center',ncol=3,frameon=False)
        add(pdf,fig)

        if 'plates' in geometry:
            fig=page('配重片几何','单片按绕中心轴转动的均匀环片处理。外径 D、孔径 d 以米计时，片中心惯量 I/m = (D² + d²) / 8。')
            body=[]
            for w in geometry['plates']:
                def dim(key):
                    return '未记录' if w.get(key) is None else f"{w[key]:g}"
                body.append([f"{w['mass_kg']:g}",dim('outer_diameter_mm'),dim('bore_diameter_mm'),
                             f"{w['inertia_per_kg_m2']:.7f}",w['source']])
            table(fig,[.065,.40,.87,.34],['单片 / kg','外径 / mm','孔径 / mm','I/m / m²','来源'],body)
            fig.text(.065,.30,geometry['report_note'],size=10)
            fig.text(.065,.20,'6 kg 档为两片 3 kg。各片中心到输出轴中心的距离按本机安装位置计算。',size=10)
            add(pdf,fig)

        fig=page('拟合口径与台架条件','同一型号共享六个机械参数，供电状态及采样信息保留在干净数据包的逐试次索引中。')
        sections=[
            ('辨识流程','表中初值为有界线性最小二乘，δ 固定为 0，选 |v| > 0.08 rad/s 的运动样本。精调开放 δ，并加入由 0.2 s 动量平衡\n得到的候选初值以降低求导噪声影响。所有候选及有界局部优化、差分进化、Powell 搜索均只按训练组误差选优。'),
            ('几何与配重','轴心到片中心距离：RI100、RI80、RI70、RI60 为约 0.50 m，RI50 为约 0.20 m，RI40 为约 0.30 m。\n'+geometry['report_note']),
            ('同口径精度与步长', '所有初值和精调误差都来自开环 MuJoCo 回放，从各段实测位置和速度开始。搜索先用 4 ms，再用 1 ms 精调。\n'
             +f"将精调参数改用 0.5 ms 回放，十二组模型中最大的单段角度变化 RMS 为 {max(f['half_step_worst_segment_rmse_deg'] for r in result.values() for f in r['splits'].values()):.3f}°。"),
            ('测量范围','数据覆盖 288 条实机轨迹及其中的 72 个零电流释放段。绕组温度未连续记录。RI100-120 从 6 kg 第 3 条有效试次\n起使用外接母线电容，后续五台全程使用。参数及验证结论对应各自摆臂、配重和已覆盖的速度范围。')]
        for i,(title,desc) in enumerate(sections):
            y=.76-.157*i
            fig.text(.065,y,title,color=BLUE,size=14)
            fig.text(.065,y-.043,desc,size=10,linespacing=1.55,va='top')
        add(pdf,fig)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('data',type=Path)
    p.add_argument('results',type=Path)
    args=p.parse_args()
    report(args.data,args.results)
