"""Plot signed Cartesian error at the saved 50ms control feedback times."""
from pathlib import Path
import csv, hashlib, json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator

OUT = Path(__file__).resolve().parent


def main():
    source = json.loads((OUT / 'export_verification.json').read_text())
    assert hashlib.sha256((OUT / 'xyz_errors.csv').read_bytes()).hexdigest() == source['csv_sha256']
    with (OUT / 'xyz_errors.csv').open(newline='') as f:
        rows = list(csv.DictReader(f))
    names = ['E41_upper_r3_s1', 'reuse_E40_supplement1_AB1_near_recede_0011',
             'reuse_E40_targeted_AB12_recede_0016', 'E40_high_r0_z15']
    labels = ['E41 upper r3', 'E40 near-recede', 'E40 recede', 'E40 high r0 (15 µm)']
    colors = ['#0072B2', '#D55E00', '#009E73', '#7A5195']
    plt.rcParams.update({'font.family': 'Times New Roman', 'font.size': 12,
        'axes.labelsize': 14, 'axes.labelweight': 'bold', 'axes.titleweight': 'bold',
        'axes.spines.top': False, 'axes.spines.right': False,
        'pdf.fonttype': 42, 'svg.fonttype': 'none'})
    fig, axes = plt.subplots(3, 1, figsize=(10.5, 8.8), sharex=True)
    fig.subplots_adjust(top=.835, bottom=.115, left=.105, right=.975, hspace=.26)
    final = []
    for name, label, color in zip(names, labels, colors):
        selected = [r for r in rows if r['case'] == name]
        values = np.array([[float(r[k]) for k in ('time_s', 'error_x_um', 'error_y_um', 'error_z_um', 'error_3d_um')] for r in selected])
        assert len(values) >= 2 and np.isfinite(values).all()
        assert np.allclose(np.diff(values[:, 0]), .05, atol=1e-10, rtol=0)
        np.testing.assert_allclose(np.linalg.norm(values[:, 1:4], axis=1), values[:, 4], atol=1e-10, rtol=0)
        final.append(dict(case=name, xyz_error_um=values[-1, 1:4].tolist(), error_3d_um=values[-1, 4]))
        for axis, ax in enumerate(axes):
            ax.plot(values[:, 0], values[:, axis+1], label=label, color=color,
                    linewidth=2, marker='o', markersize=3.0, markeredgewidth=0, alpha=.93)
    for axis, ax in zip('XYZ', axes):
        ax.axhline(0, color='#333333', linestyle='--', linewidth=.9, zorder=0)
        ax.set_ylabel(axis + ' error (µm)')
        ax.grid(axis='both', color='#DCE1E5', linewidth=.6, alpha=.8)
        ax.set_axisbelow(True)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=5))
        ax.tick_params(labelsize=11)
        for label in ax.get_xticklabels() + ax.get_yticklabels(): label.set_fontweight('bold')
    axes[-1].set_xlabel('Time since teacher takeover (s)')
    axes[-1].set_xlim(0, max(float(r['time_s']) for r in rows) + .01)
    fig.suptitle('XYZ error relative to the original surface target', y=.975, fontsize=18, fontweight='bold')
    fig.text(.5, .933, 'Offline teacher · 4 existing states · world coordinates · 50 ms feedback',
             ha='center', color='#555555', fontsize=12)
    handles, legend_labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, legend_labels, ncol=2, loc='upper center', bbox_to_anchor=(.54, .907),
               frameon=False, prop={'weight': 'bold', 'size': 11}, columnspacing=2.6, handlelength=2.2)
    fig.text(.105, .037, 'Signed error = actual position − original target. No policy training or 14-start model validation.',
             fontsize=10.5, color='#555555')
    for suffix in ('png', 'pdf', 'svg'):
        fig.savefig(OUT / ('xyz_errors.' + suffix), dpi=210, facecolor='white')
    plt.close(fig)
    result = dict(status='passed', samples=len(rows), cases=4, axis_units='µm', frame='MuJoCo world XYZ',
                  final_errors=final, csv_sha256=source['csv_sha256'],
                  source_norm_parity_max_um=max(c['norm_parity_max_um'] for c in source['cases']),
                  outputs=['xyz_errors.png', 'xyz_errors.pdf', 'xyz_errors.svg'])
    (OUT / 'plot_verification.json').write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding='utf-8')
    with (OUT / 'TEST_LOG.md').open('a', encoding='utf-8') as f:
        f.write('\n- Local plot verification: ' + json.dumps(result, ensure_ascii=False) + '\n')
    assert 'Local plot verification' in (OUT / 'TEST_LOG.md').read_text(encoding='utf-8')
    print(json.dumps(result, ensure_ascii=False))


if __name__ == '__main__':
    main()
