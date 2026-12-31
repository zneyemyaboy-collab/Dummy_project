"""Offline regression for recorded facts and simplifying model assumptions."""
import json
from pathlib import Path
import numpy as np
from audit import audit, HERE,ROOT, read, digest
from motor_model import evidence,source_check
from review import timing, compare_gate
from mesh_distance import narrow, minimum_under


def test_saved_results_and_inputs():
    audit()
    assert source_check()==read(HERE/'baseline.json')['source_hashes']
    assert timing()==read(HERE/'review.json')['real_log']
    assert compare_gate()==read(HERE/'review.json')['gate']
    assert list(evidence())==read(HERE/'review.json')['actual_start']
    assert read(HERE/'review.json')['actual_start']!=read(HERE/'last_read.json')['rows'][-1]['q']


def test_two_start_values_do_not_change_physical_guard():
    for p in (HERE.parent/'awake_check_011236/feedback.json', HERE/'last_read.json'):
        data=read(p)
        q=(data if isinstance(data,list) else data['rows'])[-1]['q']
        outside=[j+1 for j,(v,t,d) in enumerate(zip(q,[0,-75,180,0,0,0],[.1,3.2,3.1,.15,.15,.5])) if abs(v-t)>d]
        assert outside==[1,4,5,6]


def test_projection_and_triangle_features():
    a=np.array([[[0.,0,0],[1,0,0],[0,1,0]]])
    b=np.array([[[.2,.2,2],[.9,.8,4],[.9,.3,3]]])
    assert abs(narrow(a,b)[0]-2)<1e-8
    # Two edges cross in XY but remain separated on Z.
    c=np.array([[[-2.,0,0],[2,0,0],[-1,-3,-2]]])
    d=np.array([[[0.,-2,1],[0,2,1],[1.,3.,4]]])
    assert abs(narrow(c,d)[0]-1)<1e-8
    assert abs(narrow(d,c)[0]-1)<1e-8
    assert minimum_under(c,d,2,np.array([0.,0,1.]))[0]==1
    assert minimum_under(c,c,2,np.array([0.,0,1.]))[0] is None


def test_no_device_control_in_report():
    html=(HERE/'回位复核.html').read_text('utf8')
    assert all(bad not in html for bad in ('navigator.usb','navigator.serial','WebSocket','fetch(','http://','https://','%%DATA%%'))
    assert '实机保持失能' in html and '0.935' in html and '10.988' in html
