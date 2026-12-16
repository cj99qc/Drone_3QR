#!/usr/bin/env python3
"""Generate 512px nearest-neighbour QR textures (requires python3-qrcode and Pillow)."""
from pathlib import Path
import sys
try:
 import qrcode
 from qrcode.constants import ERROR_CORRECT_M
except ImportError:
 raise SystemExit('Missing python3-qrcode; install with: sudo apt install python3-qrcode python3-pil')
ROOT=Path(__file__).resolve().parents[1]
for model,payload in [('qr_box_a1','BOX_A1'),('qr_box_b2','BOX_B2'),('qr_box_c3','BOX_C3')]:
 out=ROOT/'models'/model/'materials'/'textures'; out.mkdir(parents=True,exist_ok=True)
 qr=qrcode.QRCode(version=2,error_correction=ERROR_CORRECT_M,box_size=16,border=4); qr.add_data(payload); qr.make(fit=True)
 qr.make_image(fill_color='black',back_color='white').resize((512,512),resample=0).save(out/f'{model}.png')
 print(out/f'{model}.png')
