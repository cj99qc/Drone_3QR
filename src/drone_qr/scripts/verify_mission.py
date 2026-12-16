#!/usr/bin/env python3
import csv
import json
import sys
from pathlib import Path
from drone_qr.mission_logger import GROUND_TRUTH

root = Path(sys.argv[1])
summary = json.loads((root/'mission_summary.json').read_text())
with (root/'detections.csv').open() as f:
    rows = list(csv.DictReader(f))
ok = (summary['mission_complete'] and summary['duplicate_reports']==0
      and 0 < summary['simulation_duration_s'] < 180
      and 0 < summary['wall_clock_duration_s'] < 180
      and len(rows)==3 and {r['box_id'] for r in rows}==set(GROUND_TRUTH))
for r in rows:
    truth = GROUND_TRUTH[r['box_id']]
    errors = [abs(float(r['estimated_'+k])-v) for k,v in zip('xyz',truth)]
    print(r['box_id'],errors)
    ok &= all(e<=.300000001 for e in errors[:2]) and errors[2]<1e-6
    ok &= float(r['confirmation_time'])-float(r['detection_time'])>=1
print(summary)
sys.exit(0 if ok else 1)
