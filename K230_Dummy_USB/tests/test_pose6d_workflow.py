"""The live wrapper must keep CLI ownership and its motion gate closed."""
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.grasp import pose6d_board_preview, pose6d_workflow
from cli.main import DummyCli


class BorrowedPort:
    def close(self):
        raise AssertionError('The CLI owns and closes this port')


def test_borrowed_port_is_preserved_and_preview_cannot_authorize_motion(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(pose6d_workflow, 'capture', lambda *args, **kwargs: calls.append('capture'))
    monkeypatch.setattr(pose6d_board_preview, 'build_board_preview', lambda *args: {
        'preview_valid': True, 'eligible_for_live_preview': True,
        'execution_allowed': True, 'actuation_enabled': True,
        'block_reasons': [], 'execution_block_reasons': ['physical gate'],
        'geometry': {'top_height_mm': 25., 'bottom_center_height_mm': 0., 'tilt_deg': 0.}})
    monkeypatch.setattr(pose6d_workflow, '_health', lambda port: {
        'process_restored': True, 'temporary_globals': [], 'vision': 'RUNNING',
        'cube_state': 'FOUND', 'dummy': 'READY',
        'error': None, 'pose_error': None})
    port = BorrowedPort()
    report = pose6d_workflow.run_preview(port=port, directory=tmp_path, emit=lambda *args: None)
    assert calls == ['capture']
    assert report['preview_valid']
    assert not report['execution_allowed'] and not report['actuation_enabled']
    saved = json.loads((tmp_path/'board_preview.json').read_text(encoding='utf-8'))
    assert not saved['execution_allowed'] and not saved['actuation_enabled']


def test_failed_cleanup_invalidates_preview(tmp_path, monkeypatch):
    monkeypatch.setattr(pose6d_workflow, 'capture', lambda *args, **kwargs: None)
    monkeypatch.setattr(pose6d_board_preview, 'build_board_preview', lambda *args: {
        'preview_valid': True, 'eligible_for_live_preview': True,
        'block_reasons': [], 'execution_block_reasons': [],
        'geometry': {'top_height_mm': 25., 'bottom_center_height_mm': 0., 'tilt_deg': 0.}})
    monkeypatch.setattr(pose6d_workflow, '_health', lambda port: {
        'process_restored': False, 'temporary_globals': ['_hr_process'], 'vision': 'RUNNING',
        'error': None, 'pose_error': None})
    report = pose6d_workflow.run_preview(port=BorrowedPort(), directory=tmp_path,
                                         emit=lambda *args: None)
    assert not report['preview_valid'] and not report['execution_allowed']
    assert report['block_reasons']
    assert report['health_after']['temporary_globals'] == ['_hr_process']


def test_cli_hands_port_to_read_only_preview_and_releases_it(monkeypatch):
    calls = []
    port = BorrowedPort()

    class Link:
        def take_exclusive(self):
            calls.append('take')
            return port

        def release_exclusive(self):
            calls.append('release')

    class Session:
        def has_active(self):
            return False

    class Cli:
        link = Link()
        session = Session()
        port = 'COM_TEST'

        def _event(self, kind, message):
            calls.append('event')

    def fake_run(name, *, port, emit):
        assert name == 'COM_TEST'
        assert port is borrowed
        calls.append('preview')
        return {'preview_valid': True}

    borrowed = port
    monkeypatch.setattr(pose6d_workflow, 'run_preview', fake_run)
    DummyCli._run_grasp6d(Cli(), 'preview')
    assert calls == ['take', 'preview', 'release']
