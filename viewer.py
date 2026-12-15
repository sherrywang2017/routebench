"""Generate a self-contained, offline study viewer. No local server required."""
import json
from showcase import samples, runs, MEDIA, plans
from pathlib import Path

def build():
    rows = [r for r in runs if r['id'] in samples]
    values = dict(samples=samples, rows=rows, timings=[
        [p['id'],p['policy'],float(p['applied_s']),int(p['elapsed_ns'])/1e6]
        for p in plans if p['id'] in samples and p['applied_s']])
    template = Path(__file__).with_name('viewer.template.html').read_text(encoding='utf-8')
    (MEDIA/'RouteBench.html').write_text(template.replace('/*DATA*/',json.dumps(values,separators=(',',':'))),
                                         encoding='utf-8')

if __name__=='__main__':
    build()
