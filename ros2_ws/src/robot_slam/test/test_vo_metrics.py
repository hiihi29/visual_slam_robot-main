"""Known 2% scale drift must survive initial-frame alignment unchanged."""
import importlib.util
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


def test_distance_rpe_and_initial_alignment_preserve_known_scale_drift(tmp_path):
    path=Path(__file__).resolve().parents[3]/'tools/evaluate_vo_motion.py'
    spec=importlib.util.spec_from_file_location('vo_metrics',path)
    metrics=importlib.util.module_from_spec(spec);spec.loader.exec_module(metrics)
    theta=.4
    def vo_pose(t):
        return [2+1.02*t*math.cos(theta),-3+1.02*t*math.sin(theta),1,
                0,0,math.sin(theta/2),math.cos(theta/2)]
    stamps=[i/10 for i in range(401)]
    node=SimpleNamespace(profile='long',
        ground=[{'stamp':i/50,'pose':[i/50,0,0,0,0,0,1],
                 'frame_id':'world','child_frame_id':'base_footprint'} for i in range(2001)],
        vo=[{'stamp':t,'pose':vo_pose(t),'valid':True,'receipt_sim':t+.05,
             'frame_id':'odom','child_frame_id':'base_footprint'} for t in stamps],
        images=stamps,
        info=[{'stamp':t,'lost':False,'processing_wall_ms':10.,'inliers':100,'features':200} for t in stamps],
        phases=[{'name':'synthetic','start':0.,'end':40.}])
    metrics.evaluate(node,tmp_path)
    report=json.loads((tmp_path/'summary.json').read_text())
    assert report['ground_path_planar_m']==pytest.approx(40.)
    assert report['endpoint_error_percent_of_ground_path']==pytest.approx(2.,abs=1e-8)
    assert report['relative_pose_error_by_ground_distance']['5m']['mean_translation_percent']==pytest.approx(2.,abs=1e-8)
    assert report['translation_rmse_m']>.4  # A global fit or scale correction would hide this.
    initial=np.asarray(report['initial_alignment_matrix'])@metrics.matrix(vo_pose(0))
    assert initial==pytest.approx(np.eye(4),abs=1e-10)
