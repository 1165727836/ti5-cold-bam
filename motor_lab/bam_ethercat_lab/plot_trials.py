import argparse
from collections import defaultdict
from pathlib import Path
import csv
import json
import math
from tempfile import TemporaryDirectory

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np

from motor_lab.bam_ethercat_lab.fit_campaign import KEYS, MomentReplay
from motor_lab.bam_ethercat_lab.report_campaign import MODELS, short
from motor_lab.bam_ethercat_lab.review import EXCITATION, load_segments
from motor_lab.bam_sim_lab.model import Parameters
from motor_lab.bam_sim_lab.replay import sha


LABELS = {'up_and_down':'往复', 'sin_sin':'复合正弦',
          'sin_time_square':'扫频', 'lift_and_drop':'抬升释放'}
COLORS = ['#1e669b','#ce671c','#0b8166']
INK = '#192e3f'
MUTED = '#485d6e'
SINGLE_COLORS = ['#263c4d','#c65223']
plt.rcParams.update({
    'font.family':['DejaVu Sans','Droid Sans Fallback'],
    'font.size':9.5, 'axes.labelcolor':MUTED, 'axes.edgecolor':'#a2b0b9',
    'axes.spines.right':False,'axes.spines.top':False,'axes.linewidth':.65,
    'xtick.color':MUTED, 'ytick.color':MUTED, 'axes.unicode_minus':False,
    'lines.solid_capstyle':'round','pdf.fonttype':42,'axes.axisbelow':True,
})


def release_offset(s):
    with (Path(s['folder'])/'samples.csv').open(newline='') as f:
        rows=csv.DictReader(f)
        active=next(r for r in rows if r['phase'] in EXCITATION)
        release=next(r for r in rows if r['phase']=='release')
    start=(int(active['rx_ns'])+int(active['tx_ns']))//2
    assert int(release['rx_ns'])==s['release_quality']['start_rx_ns']
    return (int(release['rx_ns'])-start)*1e-9


def replay_motor(model, clean, results):
    inputs=clean/model
    fitted=results/model
    result=json.loads((fitted/'result.json').read_text())
    assert sha(inputs/'index.json')==result['index_sha256']
    assert sha(inputs/'conditions.json')==result['conditions_sha256']
    p=result['splits']['repeat']['refined']
    base=Parameters(payload_radius_m=result['radius_m'],current_to_torque_Nm_A=1.)
    plates={float(k):v for k,v in result['plate_centroid_inertia_per_kg_m2'].items()}
    segments=load_segments(inputs/'index.json')
    simulator=MomentReplay(segments,base,plates,.001)
    try:
        prediction=simulator.run([p[k] for k in KEYS])
    finally:
        simulator.close()
    with (fitted/'segments.csv').open(encoding='utf-8-sig',newline='') as f:
        archived={r['key']:float(r['rmse_deg']) for r in csv.DictReader(f)
                  if (r['split'],r['stage'])==('repeat','refined')}
    assert len(segments)==len(archived)==60
    runs=defaultdict(dict)
    for s in segments:
        obs=np.degrees(s['q'])
        pred=np.degrees(prediction[s['key']][0])
        err=np.sqrt(np.mean((obs-pred)**2))
        assert math.isclose(err,archived.pop(s['key']),rel_tol=1e-9,abs_tol=1e-9)
        release=s['phase']=='release'
        offset=release_offset(s) if release else 0.
        run=(s['payload_kg'],s['trial_id'])
        runs[run][s['phase']]=(s['t']+offset,obs,pred)
        runs[run]['label']=(s['trajectory'],s['sign'])
        assert s['role']==('fit' if s['trial_id']<=8 else 'validation')
    assert not archived and len(runs)==48
    for seg in runs.values():
        if 'release' in seg:
            assert seg['release'][0][0]>seg['excitation'][0][-1]
    return runs, result['loads_kg']


def page(model,runs,loads):
    overlay=len(loads)>1
    fig,grid=plt.subplots(4,4,figsize=(15.4,10.2))
    fig.subplots_adjust(left=.062,right=.983,bottom=.095,top=.849,wspace=.255,hspace=.56)
    title=f'{short(model)}  |  输出轴角度拟合'
    if not overlay:
        title+=f'  ·  {loads[0]:g} kg'
    fig.text(.062,.939,title,fontsize=23,color=INK,weight='bold')
    fig.text(.062,.892,'01–08  拟合试次     /     09–16  第二轮留出验证',fontsize=11,color=MUTED)
    if overlay:
        handles=[Line2D([],[],lw=3,c=c,label=f'{kg:g} kg') for kg,c in zip(loads,COLORS)]
        handles+= [Line2D([],[],lw=1.6,c=INK,ls=ls,label=lab) for ls,lab in [('-','实测'),('--','精调预测')]]
    else:
        handles=[Line2D([],[],lw=1.8,c=col,ls=ls,label=lab)
                 for col,ls,lab in zip(SINGLE_COLORS,['-','--'],['实测','精调预测'])]
    fig.legend(handles=handles,loc='center right',bbox_to_anchor=(.99,.906),ncol=len(handles),
               frameon=False,handlelength=2.4,columnspacing=1.5,fontsize=11)
    for n,ax in enumerate(grid.flat,1):
        labels={runs[(m,n)]['label'] for m in loads}
        assert len(labels)==1
        trajectory,sign=labels.pop()
        ax.set_title(f'{n:02d}   {LABELS[trajectory]} · '+('正向' if sign>0 else '反向'),
                     loc='left',fontsize=10.8,color=INK,pad=4)
        for j,mass in enumerate(loads):
            phases=runs[(mass,n)]
            for key in ('excitation','release'):
                if key not in phases:
                    continue
                t,obs,pred=phases[key]
                c=COLORS[j] if overlay else SINGLE_COLORS[0]
                pc=COLORS[j] if overlay else SINGLE_COLORS[1]
                ax.plot(t,obs,color=c,linewidth=1.5 if overlay else 1.8,alpha=.82 if overlay else 1.,zorder=2)
                ax.plot(t,pred,color=pc,linewidth=1.2 if overlay else 1.5,
                        linestyle=(j*2,(4,2.3)),zorder=3)
        ax.xaxis.set_major_locator(MaxNLocator(nbins=5,steps=[1,2,2.5,5,10],min_n_ticks=3))
        ax.yaxis.set_major_locator(MaxNLocator(nbins=4,steps=[1,2,2.5,5,10],min_n_ticks=3))
        ax.grid(axis='y',color='#dce4e8',lw=.65)
        ax.tick_params(length=2.7,pad=2.5,labelsize=8.2)
        ax.margins(x=.014,y=.085)
    fig.text(.016,.49,'输出轴角度（°）',rotation=90,ha='center',va='center',fontsize=11,color=INK)
    fig.text(.520,.049,'主动段开始后的时间（s）',ha='center',fontsize=11,color=INK)
    fig.text(.062,.015,'参考几何版 · 三档联合拟合参数。抬升与释放之间的空白为未回放的保持、切换时间；释放从该段实测状态起算。',
             fontsize=9,color=MUTED)
    return fig


def main():
    parser = argparse.ArgumentParser(description="绘制各模组实测输出角度和精调预测")
    parser.add_argument("--data", type=Path, default=Path("data"))
    parser.add_argument("--results", type=Path, default=Path("results"))
    parser.add_argument("--out", type=Path, default=Path("runs/curves"))
    args = parser.parse_args()
    if args.out.exists():
        raise FileExistsError(args.out)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=args.out.parent) as temp:
        folder=Path(temp)/'拟合曲线'
        folder.mkdir()
        pdfpath=folder/'六台模组_逐配重16条拟合曲线.pdf'
        with PdfPages(pdfpath,metadata={'Title':'六台模组 · 分配重实测角度与精调预测'}) as pdf:
            for model in MODELS:
                runs,loads=replay_motor(model, args.data, args.results)
                fig=page(model,runs,loads)
                fig.savefig(folder/f'{model}.png',dpi=148,facecolor='white')
                plt.close(fig)
                for mass in loads:
                    fig=page(model,runs,[mass])
                    pdf.savefig(fig)
                    plt.close(fig)
                print(model, '48 trials / 60 segments checked', flush=True)
        folder.rename(args.out)


if __name__=='__main__':
    main()
