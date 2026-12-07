from common import *
from summarize import plot
r=read(OUT/'result_summary.json')
plot(r['results'],r)
log('OCT20_full14_plot_qualified',dict(status='rendered',precision_gates_passed=r['all_precision_gates_passes'],raw_margin_failures=r['raw_margin_failures'],all_measurements_unchanged=True))
