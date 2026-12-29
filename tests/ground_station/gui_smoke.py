"""Optional GUI smoke test with tkinter, numpy, matplotlib and pyserial installed."""
from pathlib import Path
import sys, os, warnings
import tempfile
cache = tempfile.TemporaryDirectory()
os.environ['MPLCONFIGDIR'] = cache.name
sys.dont_write_bytecode=True
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools'))
import tkinter as tk
import matplotlib
matplotlib.use('Agg')
warnings.filterwarnings('ignore',category=UserWarning)
class Hidden(tk.Tk):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.withdraw()
tk.Tk=Hidden
import drone_ground_station as g
x=g.DroneGroundStation()
try:
    x.root.update_idletasks()
    assert not x.is_connected and x.serial_port is None
    x.is_connected=True
    x.gps_data.update(fix_sta=3,lat=123456789,alt_gps=12340)
    x.update_display()
    assert x.gps_fix_label.cget('text')=='3D定位'
    assert x.gps_lat_label.cget('text')=='12.345679 °'
    assert x.gps_alt_label.cget('text')=='12.3 m'
    x.gps_data['fix_sta']=2
    x.update_display()
    assert x.gps_fix_label.cget('text')=='2D定位' and x.gps_alt_label.cget('text')=='—'
    x.gps_data['fix_sta']=0
    x.sensor_data['bar_sta']=1
    x.update_display()
    assert x.gps_lat_label.cget('text')=='—' and x.alt_label.cget('text')=='无效'
    x.is_connected=False
    x.show_tune_view()
    x.root.update_idletasks()
    print("PASS Tk startup, GPS 3D/2D/no fix, invalid pressure, tuning view (serial disconnected)")
finally:
    x.root.destroy()
