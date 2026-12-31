"""Offline regression: neither a hung Windows camera driver nor a failed dependency may claim REF."""
import io
import json
from pathlib import Path
import sys
from unittest import mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import live_feed
from idle_300 import cdc_health


@pytest.mark.parametrize('mode', ['timeout', 'access_denied', 'broken_probe'])
def test_usb_driver_error_stops_before_ref(monkeypatch, mode):
    monkeypatch.setattr(live_feed.sys, 'platform', 'win32')
    report=cdc_health.CdcHealthReport(ok=False,failed_port='COM15',error_category=mode)
    probe=mock.Mock(return_value=report)
    if mode=='broken_probe':
        probe.side_effect=OSError('private user data')
    monkeypatch.setattr(cdc_health,'probe_cdc_ports',probe)
    opener=mock.Mock(side_effect=AssertionError('driver should not be opened'))
    monkeypatch.setattr(live_feed,'_load_real_deps',opener)
    err=io.StringIO()
    out=io.StringIO()
    result=live_feed.run_live_feed(seconds=5,wrist_transport='usb',stdout=out,stderr=err)
    assert result.error=='cdc_check_failed'
    assert not out.getvalue() and 'private user data' not in err.getvalue()
    probe.assert_called_once()
    opener.assert_not_called()
    data=json.loads(err.getvalue())
    if mode!='broken_probe':
        assert data['diagnostics']['cdc_error']['port']=='COM15'
        assert data['diagnostics']['cdc_error']['category']==mode
    assert data['joint_samples']==0 and data['cam_top_frames']==data['cam_wrist_frames']==0

def test_cli_dry_run_does_not_probe(monkeypatch):
    monkeypatch.setattr(live_feed.sys,'platform','win32')
    probe=mock.Mock(side_effect=AssertionError('no COM ports on dry run'))
    monkeypatch.setattr(cdc_health,'probe_cdc_ports',probe)
    assert live_feed.main(['--wrist-transport','usb'],stdout=io.StringIO(),stderr=io.StringIO())==0
    probe.assert_not_called()
