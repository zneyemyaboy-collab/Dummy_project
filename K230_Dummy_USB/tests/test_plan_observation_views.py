"""Front observation proposals stay read-only and improve modeled coverage."""
from pathlib import Path
import sys

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from tools.grasp.plan_observation_views import CORE, OBSERVED, WIDE, plan


def test_yellow_front_proposal_covers_core_and_reduces_view_changes():
    report = plan('YELLOW')
    first, second = report['primary'], report['secondary']
    assert report['execution_allowed'] is False
    assert report['active_observation_route_changed'] is False
    assert first['core']['visible_count'] == len(CORE)
    assert first['observed']['visible_count'] == len(OBSERVED)
    assert first['core']['minimum_margin_px'] >= 12
    assert first['core']['minimum_tag_edge_px'] >= 20
    assert first['modeled_resting_path_clearance_mm'] >= 50
    assert second['modeled_primary_path_clearance_mm'] >= 50
    assert report['two_view_wide_coverage'] >= 34
    assert report['two_view_wide_total'] == len(WIDE)
    old_first = report['existing_first_view']
    old_second = report['existing_second_view']
    old_union = int(np.sum(np.asarray(old_first['wide']['visible']) |
                           np.asarray(old_second['wide']['visible'])))
    assert report['two_view_wide_coverage'] > old_union
    assert first['core']['visible_count'] > old_first['core']['visible_count']


def test_skin_is_reported_as_limited_by_its_separate_roi():
    report = plan('SKIN')
    assert report['execution_allowed'] is False
    assert report['primary']['core']['visible_count'] < len(CORE)
    assert report['two_view_wide_coverage'] < len(WIDE)


def test_unplanned_color_is_rejected():
    with pytest.raises(ValueError):
        plan('GREEN')
